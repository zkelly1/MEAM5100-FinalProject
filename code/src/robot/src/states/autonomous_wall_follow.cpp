#include "autonomous_wall_follow.h"
#include "../../robot.h"
#include "../sensors/web_and_wifi/webserver.h"

const char *const WALL_FOLLOW_STATUS_STRS[WALL_FOLLOW_STATUS_COUNT] = {
    "FOLLOWING",
    "FINDING_WALL",
    "PATH_BLOCKED",
    "STUCK"
};

static WallFollowStatus wallFollowStatus = WallFollowStatus::FINDING_WALL;
static uint32_t blockedTurnElapsedMs = 0;
static uint32_t frontClearElapsedMs = 0;
static uint32_t blockedLastUpdateMs = 0;
static bool blockedWasTurning = false;

static MotorInput previousMotorInput{0.0f, 0.0f, true};
static uint32_t lastValidMotorUpdateMs = 0;

void resetWallFollow() {
    wallFollowStatus = WallFollowStatus::FINDING_WALL;
    previousMotorInput = {0.0f, 0.0f, true};
    lastValidMotorUpdateMs = 0;
    blockedTurnElapsedMs = 0;
    frontClearElapsedMs = 0;
    blockedLastUpdateMs = millis();
    blockedWasTurning = false;
}

// Helper function to not repeat checking these with if statements
static bool wallDetected(const TimeOfFlightReading& distance, uint16_t threshold) {
    return distance.status == TimeOfFlightStatus::WALL_DETECTED &&
           distance.distanceMm < threshold;
}


WallFollowStatus autonomous_wall_follow(const WebReading &webInput,
                     const PositionReading &position,
                     const StaminaReading &stamina,
                     const BeaconReading &beacon,
                     const MotorReading &motor,
                     const ArmsReading &arms,
                     const DistanceReading &distance,
                     const bool calledAsSubstate)
{
    // Initialize the motor as stopped for safety.
    MotorInput motorInput{};
    motorInput.valid = true;

    const uint32_t nowMs = millis();
    
    // Only run the behavior when its required sensor readings are ready.
    if (distance.front.valid && distance.right.valid &&
        position.front.valid && stamina.valid) {

        // Count only uninterrupted time when we are allowed to keep turning.
        if (blockedWasTurning && stamina.points > 0) {
            blockedTurnElapsedMs += nowMs - blockedLastUpdateMs;
        }

        // A brief gap between rail posts must not end a blocked turn.
        if (blockedWasTurning && stamina.points > 0 &&
            !wallDetected(distance.front, WALL_FOLLOWING_FRONT_CLEAR_DISTANCE_MM)) {
            frontClearElapsedMs += nowMs - blockedLastUpdateMs;
        } else {
            frontClearElapsedMs = 0;
        }

        // Handle the substate accordingly.
        switch (wallFollowStatus) {
            // If we are just following the wall, let's make sure
            // there are no obstacles in front of us and that we
            // still have the wall. If both of this is true,
            // we can simply move forward
            case WallFollowStatus::FOLLOWING: {

                // First, let's check the front.
                // If it's blocked, let's switch to the path
                // blocked state. Only a detected wall within the threshold blocks us.
                if(wallDetected(distance.front, WALL_FOLLOWING_FRONT_DISTANCE_MM)) {
                    wallFollowStatus = WallFollowStatus::PATH_BLOCKED;
                    blockedTurnElapsedMs = 0;
                    frontClearElapsedMs = 0;
                    motorInput.leftRpm = WALL_FOLLOWING_PATH_BLOCKED_SPEED.first;
                    motorInput.rightRpm = WALL_FOLLOWING_PATH_BLOCKED_SPEED.second;
                    break;
                }

                // If we are not close enough to the wall, let's go back into
                // the finding wall state
                if(!wallDetected(distance.right, WALL_FOLLOWING_SIDE_MAX_DISTANCE_MM)) {
                    wallFollowStatus = WallFollowStatus::FINDING_WALL;
                    motorInput.leftRpm = WALL_FOLLOWING_FINDING_WALL_SPEED.first;
                    motorInput.rightRpm = WALL_FOLLOWING_FINDING_WALL_SPEED.second;
                    break;
                }

                // If we are TOO close to the wall, let's turn slightly to the left
                if(wallDetected(distance.right, WALL_FOLLOWING_SIDE_MIN_DISTANCE_MM)) {
                    motorInput.leftRpm = WALL_FOLLOWING_TOO_CLOSE_SPEED.first;
                    motorInput.rightRpm = WALL_FOLLOWING_TOO_CLOSE_SPEED.second;
                }

                // Otherwise, just keep going straight
                else
                {
                    motorInput.leftRpm = WALL_FOLLOWING_FOLLOWING_SPEED.first;
                    motorInput.rightRpm = WALL_FOLLOWING_FOLLOWING_SPEED.second;
                }

                break;
            }

            // If our path is blocked in the forward direction,
            // we need to rotate to the left (our sensor is on the right)
            // until we are not blocked.
            case WallFollowStatus::PATH_BLOCKED: {

                // Keep turning left unless we are ready to leave this status.
                motorInput.leftRpm = WALL_FOLLOWING_PATH_BLOCKED_SPEED.first;
                motorInput.rightRpm = WALL_FOLLOWING_PATH_BLOCKED_SPEED.second;

                // First, give the robot enough time to turn.
                if (blockedTurnElapsedMs < WALL_FOLLOWING_BLOCKED_TURN_TIME_MS ||
                    frontClearElapsedMs < WALL_FOLLOWING_FRONT_CLEAR_TIME_MS) {
                    break;
                }

                // If the front is still blocked, keep turning.
                if (wallDetected(distance.front, WALL_FOLLOWING_FRONT_CLEAR_DISTANCE_MM)) {
                    break;
                }

                // The front is clear, so apply the next state's speeds immediately.

                // If the right wall is still there, we can follow it again.
                if (wallDetected(distance.right, WALL_FOLLOWING_SIDE_MAX_DISTANCE_MM)) {
                    wallFollowStatus = WallFollowStatus::FOLLOWING;
                    if (wallDetected(distance.right, WALL_FOLLOWING_SIDE_MIN_DISTANCE_MM)) {
                        motorInput.leftRpm = WALL_FOLLOWING_TOO_CLOSE_SPEED.first;
                        motorInput.rightRpm = WALL_FOLLOWING_TOO_CLOSE_SPEED.second;
                    } else {
                        motorInput.leftRpm = WALL_FOLLOWING_FOLLOWING_SPEED.first;
                        motorInput.rightRpm = WALL_FOLLOWING_FOLLOWING_SPEED.second;
                    }

                // Otherwise, go find the wall again.
                } 
                else 
                {
                    wallFollowStatus = WallFollowStatus::FINDING_WALL;
                    motorInput.leftRpm = WALL_FOLLOWING_FINDING_WALL_SPEED.first;
                    motorInput.rightRpm = WALL_FOLLOWING_FINDING_WALL_SPEED.second;
                }
                break;
            }

            // Reserved for future stuck handling.
            case WallFollowStatus::STUCK: {
                break;
            }

            // If we do not have a wall on our right,
            // let's search for one
            case WallFollowStatus::FINDING_WALL: {
                // Define a delta here so we give a little wiggle room after we acquire the wall
                // so we don't go back and forth between states
                constexpr uint16_t SIDE_DISTANCE_DELTA_MM = 30;

                // If our path becomes blocked, we need to go into the path blocked state
                if(wallDetected(distance.front, WALL_FOLLOWING_FRONT_DISTANCE_MM)) {
                    wallFollowStatus = WallFollowStatus::PATH_BLOCKED;
                    blockedTurnElapsedMs = 0;
                    frontClearElapsedMs = 0;
                    motorInput.leftRpm = WALL_FOLLOWING_PATH_BLOCKED_SPEED.first;
                    motorInput.rightRpm = WALL_FOLLOWING_PATH_BLOCKED_SPEED.second;
                    break;
                }

                // Otherwise, if we have the wall again, we can just go into the
                // wall following state
                if(wallDetected(distance.right, WALL_FOLLOWING_SIDE_MAX_DISTANCE_MM - SIDE_DISTANCE_DELTA_MM)) {
                    wallFollowStatus = WallFollowStatus::FOLLOWING;
                    if (wallDetected(distance.right, WALL_FOLLOWING_SIDE_MIN_DISTANCE_MM)) {
                        motorInput.leftRpm = WALL_FOLLOWING_TOO_CLOSE_SPEED.first;
                        motorInput.rightRpm = WALL_FOLLOWING_TOO_CLOSE_SPEED.second;
                    } else {
                        motorInput.leftRpm = WALL_FOLLOWING_FOLLOWING_SPEED.first;
                        motorInput.rightRpm = WALL_FOLLOWING_FOLLOWING_SPEED.second;
                    }
                    break;
                }


                // Otherwise, let's go forward and a bit to the right
                motorInput.leftRpm = WALL_FOLLOWING_FINDING_WALL_SPEED.first;
                motorInput.rightRpm = WALL_FOLLOWING_FINDING_WALL_SPEED.second;

                break;
            }

        }

        // Cache the sensor-based decision so that if we lose readings 
        // for a brief time we don't abruptly stop. 
        previousMotorInput = motorInput;
        lastValidMotorUpdateMs = nowMs;

    } else {
        // If we've elapsed the timeout period of just using the cached reading, 
        // let's just stop everything and wait until we have sensors again 
        if (nowMs - lastValidMotorUpdateMs > MOTOR_COMMAND_TIMEOUT_MS) {
            previousMotorInput = {0.0f, 0.0f, true};
        }
        motorInput = previousMotorInput;
        
        frontClearElapsedMs = 0;
    }

    // If we have no stamina, stop even if there is no new web input.
    if (stamina.valid && stamina.points == 0) {
        motorInput.leftRpm = WALL_FOLLOWING_STOP_SPEED.first;
        motorInput.rightRpm = WALL_FOLLOWING_STOP_SPEED.second;
    }

    blockedLastUpdateMs = nowMs;
    blockedWasTurning = distance.front.valid && distance.right.valid &&
                        position.front.valid && stamina.valid &&
                        wallFollowStatus == WallFollowStatus::PATH_BLOCKED &&
                        motorInput.leftRpm < 0 && motorInput.rightRpm > 0;

    // Send the new decision, a bounded hold, or the stamina/timeout stop.
    updateMotorRPM(motorInput);

    return wallFollowStatus;
}
