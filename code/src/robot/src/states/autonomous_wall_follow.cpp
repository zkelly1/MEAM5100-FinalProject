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
static uint32_t blockedTurnElapsed_MS = 0;
static uint32_t blockedLastUpdate_MS = 0;
static bool blockedWasTurning = false;

static WallFollowPoll lastPoll{};

void resetWallFollow() {
    wallFollowStatus = WallFollowStatus::FINDING_WALL;
    lastPoll = WallFollowPoll{};
    blockedTurnElapsed_MS = 0;
    blockedLastUpdate_MS = millis();
    blockedWasTurning = false;
}

// Check how far we moved since the last measurement.
static MovementStatus measureMovement(const ViveReading &position) {
    const uint32_t now_MS = millis();

    // Save the first sample after startup, a reset, or a status change.
    if (!lastPoll.position.valid || lastPoll.status != wallFollowStatus) {
        lastPoll = {position, now_MS, wallFollowStatus};
        return MovementStatus::WAITING;
    }

    // Wait until the full polling period has passed.
    if (now_MS - lastPoll.time_MS < WALL_FOLLOWING_POLL_INTERVAL_MS) {
        return MovementStatus::WAITING;
    }

    // Add the movement in each direction, then save this position for next time.
    const int changeX = abs(int(position.x) - lastPoll.position.x);
    const int changeY = abs(int(position.y) - lastPoll.position.y);
    lastPoll = {position, now_MS, wallFollowStatus};

    if (changeX + changeY < WALL_FOLLOWING_MIN_MOVEMENT) {
        return MovementStatus::STOPPED;
    }
    return MovementStatus::MOVING;
}

// Helper function to not repeat checking these with if statements
static bool wallDetected(const TimeOfFlightReading& distance, uint16_t threshold) {
    return distance.status == TimeOfFlightStatus::WallDetected &&
           distance.distance_mm < threshold;
}


WallFollowStatus autonomous_wall_follow(const WebReading &webInput,
                     const PositionReading &position,
                     const StaminaReading &stamina,
                     const BeaconReading &beacon,
                     const MotorReading &motor,
                     const ArmsReading &arms,
                     const DistanceReading &distance,
                     const bool called_as_substate)
{
    // State transitions leave the motors stopped for this iteration.
    MotorInput motorInput{};
    motorInput.valid = true;

    const uint32_t now_MS = millis();
    
    // Only run the behavior when its required sensor readings are ready.
    if (distance.front.valid && distance.right.valid &&
        position.front.valid && stamina.valid) {

        // Count only uninterrupted time when we are allowed to keep turning.
        if (blockedWasTurning && stamina.points > 0) {
            blockedTurnElapsed_MS += now_MS - blockedLastUpdate_MS;
        }

        const MovementStatus movement = measureMovement(position.front);
        const bool expectsMovement = wallFollowStatus == WallFollowStatus::FOLLOWING ||
                                     wallFollowStatus == WallFollowStatus::FINDING_WALL ||
                                     wallFollowStatus == WallFollowStatus::PATH_BLOCKED;
        if (expectsMovement && movement == MovementStatus::STOPPED) {
            wallFollowStatus = WallFollowStatus::STUCK;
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
                    blockedTurnElapsed_MS = 0;
                    break;
                }

                // If we are not close enough to the wall, let's go back into
                // the finding wall state
                if(!wallDetected(distance.right, WALL_FOLLOWING_SIDE_MAX_DISTANCE_MM)) {
                    wallFollowStatus = WallFollowStatus::FINDING_WALL;
                    break;
                }

                // If we are TOO close to the wall, let's turn slightly to the left
                if(wallDetected(distance.right, WALL_FOLLOWING_SIDE_MIN_DISTANCE_MM)) {
                    motorInput.leftRPM = 21.0f;
                    motorInput.rightRPM = 30.0f;
                }

                // Otherwise, just keep going straight
                else
                {
                    motorInput.leftRPM = 30.0f;
                    motorInput.rightRPM = 30.0f;
                }

                break;
            }

            // If our path is blocked in the forward direction,
            // we need to rotate to the left (our sensor is on the right)
            // until we are not blocked.
            case WallFollowStatus::PATH_BLOCKED: {

                // Keep turning left unless we are ready to leave this status.
                motorInput.leftRPM = -30.0f;
                motorInput.rightRPM = 30.0f;

                // First, give the robot enough time to turn.
                if (blockedTurnElapsed_MS < WALL_FOLLOWING_BLOCKED_TURN_TIME_MS) {
                    break;
                }

                // If the front is still blocked, keep turning.
                if (wallDetected(distance.front, WALL_FOLLOWING_FRONT_CLEAR_DISTANCE_MM)) {
                    break;
                }

                // The front is clear, so stop turning while we change status.
                motorInput.leftRPM = 0.0f;
                motorInput.rightRPM = 0.0f;

                // If the right wall is still there, we can follow it again.
                if (wallDetected(distance.right, WALL_FOLLOWING_SIDE_MAX_DISTANCE_MM)) {
                    wallFollowStatus = WallFollowStatus::FOLLOWING;

                // Otherwise, go find the wall again.
                } 
                else 
                {
                    wallFollowStatus = WallFollowStatus::FINDING_WALL;
                }
                break;
            }

            // Keep backing up until a new position poll confirms movement.
            case WallFollowStatus::STUCK: {
                if (movement == MovementStatus::MOVING) {
                    wallFollowStatus = WallFollowStatus::FINDING_WALL;
                    break;
                }

                motorInput.leftRPM = -21.0f;
                motorInput.rightRPM = -21.0f;
                break;
            }

            // If we do not have a wall on our right,
            // let's search for one
            case WallFollowStatus::FINDING_WALL: {

                // If our path becomes blocked, we need to go into the path blocked state
                if(wallDetected(distance.front, WALL_FOLLOWING_FRONT_DISTANCE_MM)) {
                    wallFollowStatus = WallFollowStatus::PATH_BLOCKED;
                    blockedTurnElapsed_MS = 0;
                    break;
                }

                // Otherwise, if we have the wall again, we can just go into the
                // wall following state
                if(wallDetected(distance.right, WALL_FOLLOWING_SIDE_MAX_DISTANCE_MM)) {
                    wallFollowStatus = WallFollowStatus::FOLLOWING;
                    break;
                }


                // Otherwise, let's go forward and a bit to the right
                motorInput.leftRPM = 30.0f;
                motorInput.rightRPM = 21.0f;

                break;
            }

        }

    } else {
        // Don't count time waiting for sensors as a movement failure.
        lastPoll = WallFollowPoll{};
    }

    // If we have no stamina, stop even if there is no new web input.
    if (stamina.valid && stamina.points == 0) {
        motorInput.leftRPM = 0.0f;
        motorInput.rightRPM = 0.0f;
    }

    blockedLastUpdate_MS = now_MS;
    blockedWasTurning = wallFollowStatus == WallFollowStatus::PATH_BLOCKED &&
                        motorInput.leftRPM < 0 && motorInput.rightRPM > 0;

    // Always send a command, including the default stop when sensors aren't ready.
    updateMotorRPM(motorInput);

    return wallFollowStatus;
}
