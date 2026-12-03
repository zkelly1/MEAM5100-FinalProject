#include "autonomous_wall_follow.h"
#include <cmath>
#include "../../robot.h"
#include "../sensors/web_and_wifi/webserver.h"

const char *const WALL_FOLLOW_STATUS_STRS[WALL_FOLLOW_STATUS_COUNT] = {
    "FOLLOWING",
    "FINDING_WALL",
    "PATH_BLOCKED",
    "STUCK"
};

// General info about the state operation 
static WallFollowStatus wallFollowStatus = WallFollowStatus::FINDING_WALL;
static uint32_t lastUpdateMs = 0;

// Keep track of motor commands calculated and sent, 
// as well as the last time a valid motor update was applied
static MotorInputHistory previousMotorInput{};
static uint32_t lastValidMotorUpdateMs = 0;

// Variables used for recovery out of the stuck state
static uint32_t recoveryElapsedMs = 0;
static uint32_t stuckCheckStartMs = 0;
static std::pair<float, float> stuckCheckStartPosition{};
static float stuckCheckStartHeading = 0.0f;
static MotorInput recoveryMotorInput{};

// Remember the movement being measured across calls. NONE means no active stuck check.
enum class CurrentMovementType { NONE, FORWARD, TURN_LEFT, TURN_RIGHT };
static CurrentMovementType movementBeingChecked = CurrentMovementType::NONE;

void resetWallFollow() {
    wallFollowStatus = WallFollowStatus::FINDING_WALL;
    previousMotorInput = {};
    lastValidMotorUpdateMs = 0;
    lastUpdateMs = millis();
    recoveryElapsedMs = 0;
    movementBeingChecked = CurrentMovementType::NONE;
    recoveryMotorInput = {};
}

// Helper function to not repeat checking these with if statements
static bool wallDetected(const TimeOfFlightReading& distance, uint16_t threshold) {
    return distance.status == TimeOfFlightStatus::WALL_DETECTED &&
           distance.distanceMm < threshold;
}


// Check progress and select a recovery command if the current movement has stalled.
static void checkBecameStuck(const PositionReading& position,
                         const StaminaReading& stamina,
                         uint32_t nowMs) {
    // Start fresh after a gap in position readings.
    if (!position.front.valid) {
        movementBeingChecked = CurrentMovementType::NONE;
        return;
    }

    // Require stamina only when the Top Hat is enabled in the hardware config.
    if (ROBOT_TOPHAT_IS_CONNECTED && (!stamina.valid || stamina.points <= 0)) {
        movementBeingChecked = CurrentMovementType::NONE;
        return;
    }

    // Classify the last command sent to the motors. This describes intended movement
    // not measured movement. The position and heading below tell us whether it happened.
    const MotorInput& sent = previousMotorInput.sent;
    CurrentMovementType commandedMovement = CurrentMovementType::NONE;
    if (sent.leftRpm > 0 && sent.rightRpm > 0) {
        commandedMovement = CurrentMovementType::FORWARD;
    } else if (sent.leftRpm < 0 && sent.rightRpm > 0) {
        commandedMovement = CurrentMovementType::TURN_LEFT;
    } else if (sent.leftRpm > 0 && sent.rightRpm < 0) {
        commandedMovement = CurrentMovementType::TURN_RIGHT;
    }

    // Stops, reverse driving, and one-wheel pivots are not checked here.
    // Discard the interval so it cannot include movement we are not measuring.
    if (commandedMovement == CurrentMovementType::NONE) {
        movementBeingChecked = CurrentMovementType::NONE;
        return;
    }

    // Forward driving uses position. Either turn direction also needs valid heading.
    if (commandedMovement == CurrentMovementType::TURN_LEFT ||
        commandedMovement == CurrentMovementType::TURN_RIGHT) {
        if (!position.allReadingsValid || !std::isfinite(position.heading)) {
            movementBeingChecked = CurrentMovementType::NONE;
            return;
        }
    }

    // A different movement needs its own interval: do not mix driving with turning,
    // or a left turn with a right turn. Forward speed/curve changes stay in one interval.
    if (commandedMovement != movementBeingChecked) {
        movementBeingChecked = CurrentMovementType::NONE;
    }

    // No active check: save the movement, position, heading, and time to compare later.
    if (movementBeingChecked == CurrentMovementType::NONE) {
        movementBeingChecked = commandedMovement;
        stuckCheckStartPosition = {position.front.x, position.front.y};
        stuckCheckStartHeading = position.heading;
        stuckCheckStartMs = nowMs;
        return;
    }

    // Wait for a full observation window before checking progress.
    if (nowMs - stuckCheckStartMs < WALL_FOLLOWING_BECOME_STUCK_CHECK_INTERVAL_MS) {
        return;
    }
    // This interval is complete. The next check will start with fresh measurements.
    movementBeingChecked = CurrentMovementType::NONE;


    // If we are driving (any forward direction) we will check displacement 
    // of the vive coords
    bool stalled = false;
    if (commandedMovement == CurrentMovementType::FORWARD) {
        const float dx = position.front.x - stuckCheckStartPosition.first;
        const float dy = position.front.y - stuckCheckStartPosition.second;
        stalled = dx * dx + dy * dy <
            WALL_FOLLOWING_STUCK_CHECK_MIN_DISPLACEMENT * WALL_FOLLOWING_STUCK_CHECK_MIN_DISPLACEMENT;

        // If we were curving left, back out while turning right.
        if (sent.leftRpm < sent.rightRpm) {
            recoveryMotorInput = {WALL_FOLLOWING_RECOVERY_SPEED.second,
                                  WALL_FOLLOWING_RECOVERY_SPEED.first, true};
        } else {
            // Backward/left is the recovery for a right curve or straight driving.
            recoveryMotorInput = {WALL_FOLLOWING_RECOVERY_SPEED.first,
                                  WALL_FOLLOWING_RECOVERY_SPEED.second, true};
        }

    // Otherwise, for turning, we will check heading changes
    } else {
        // Heading wraps at +/-180 degrees: 179 to -179 is only 2 degrees.
        const float headingChange = std::remainder(position.heading - stuckCheckStartHeading, 360.0f);
        stalled = std::fabs(headingChange) < WALL_FOLLOWING_STUCK_CHECK_MIN_HEADING_CHANGE_DEGREES;

        // If a turn jams, try the same wheel speeds in the opposite direction.
        recoveryMotorInput = {-sent.leftRpm, -sent.rightRpm, true};
    }

    // Enter the stuck state if we are determined to be stuck
    if (stalled) {
        wallFollowStatus = WallFollowStatus::STUCK;
        recoveryElapsedMs = 0;
    }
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
    const auto &frontRange = WALL_FOLLOWING_USE_UPPER_FRONT ? distance.frontTop : distance.frontBottom;
    // Initialize the motor as stopped for safety.
    MotorInput motorInput{};
    motorInput.valid = true;
    const uint32_t nowMs = millis();

    // If we are stuck, let's keep track of how long we've been trying to recover 
    if (wallFollowStatus == WallFollowStatus::STUCK) {
        // Count the last interval only if we sent a movement command.
        // A stamina stop or sensor-timeout stop therefore pauses this timer.
        if (previousMotorInput.sent.leftRpm != 0 || previousMotorInput.sent.rightRpm != 0) {
            recoveryElapsedMs += nowMs - lastUpdateMs;
        }

    // Otherwise, let's see if we should BECOME stuck
    } else {
        checkBecameStuck(position, stamina, nowMs);
    }

    // Only run the behavior when its required sensor readings are ready.
    // The lower beam intersects the ramp; the upper beam measures wall clearance.
    if (frontRange.valid && distance.frontRight.valid &&
        position.front.valid && (!ROBOT_TOPHAT_IS_CONNECTED || stamina.valid)) {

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
                if(wallDetected(frontRange, WALL_FOLLOWING_FRONT_DISTANCE_MM)) {
                    wallFollowStatus = WallFollowStatus::PATH_BLOCKED;
                    motorInput.leftRpm = WALL_FOLLOWING_PATH_BLOCKED_SPEED.first;
                    motorInput.rightRpm = WALL_FOLLOWING_PATH_BLOCKED_SPEED.second;
                    break;
                }

                // If we are not close enough to the wall, let's go back into
                // the finding wall state
                if(!wallDetected(distance.frontRight, WALL_FOLLOWING_SIDE_MAX_DISTANCE_MM)) {
                    wallFollowStatus = WallFollowStatus::FINDING_WALL;
                    motorInput.leftRpm = WALL_FOLLOWING_FINDING_WALL_SPEED.first;
                    motorInput.rightRpm = WALL_FOLLOWING_FINDING_WALL_SPEED.second;
                    break;
                }

                // If we are TOO close to the wall, let's turn slightly to the left
                if(wallDetected(distance.frontRight, WALL_FOLLOWING_SIDE_MIN_DISTANCE_MM)) {
                    motorInput.leftRpm = WALL_FOLLOWING_TOO_CLOSE_SPEED.first;
                    motorInput.rightRpm = WALL_FOLLOWING_TOO_CLOSE_SPEED.second;

                // Otherwise, just keep going straight
                } else {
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

                // If the front is still blocked, keep turning.
                if (wallDetected(frontRange, WALL_FOLLOWING_FRONT_CLEAR_DISTANCE_MM)) {
                    break;
                }

                // If the right wall is still there, we can follow it again.
                if (wallDetected(distance.frontRight, WALL_FOLLOWING_SIDE_MAX_DISTANCE_MM)) {
                    // We will go back into the following state
                    wallFollowStatus = WallFollowStatus::FOLLOWING;

                    // If the wall is too close, let's just adjust to the left slightly
                    if (wallDetected(distance.frontRight, WALL_FOLLOWING_SIDE_MIN_DISTANCE_MM)) {
                        motorInput.leftRpm = WALL_FOLLOWING_TOO_CLOSE_SPEED.first;
                        motorInput.rightRpm = WALL_FOLLOWING_TOO_CLOSE_SPEED.second;

                    // Otherwise, go straight
                    } else {
                        motorInput.leftRpm = WALL_FOLLOWING_FOLLOWING_SPEED.first;
                        motorInput.rightRpm = WALL_FOLLOWING_FOLLOWING_SPEED.second;
                    }

                // Otherwise, go find the wall again.
                } else {
                    wallFollowStatus = WallFollowStatus::FINDING_WALL;
                    motorInput.leftRpm = WALL_FOLLOWING_FINDING_WALL_SPEED.first;
                    motorInput.rightRpm = WALL_FOLLOWING_FINDING_WALL_SPEED.second;
                }
                break;
            }

            // Run the recovery selected for the movement that stalled.
            case WallFollowStatus::STUCK: {
                // Hold the selected recovery command for its allotted movement time.
                if (recoveryElapsedMs < WALL_FOLLOWING_RECOVERY_TIME_MS) {
                    motorInput = recoveryMotorInput;

                // Recovery is finished; resume searching with the normal search speeds.
                } else {
                    wallFollowStatus = WallFollowStatus::FINDING_WALL;
                    motorInput.leftRpm = WALL_FOLLOWING_FINDING_WALL_SPEED.first;
                    motorInput.rightRpm = WALL_FOLLOWING_FINDING_WALL_SPEED.second;
                }
                break;
            }

            // If we do not have a wall on our right,
            // let's search for one
            case WallFollowStatus::FINDING_WALL: {
                // Define a delta here so we give a little wiggle room after we acquire the wall
                // so we don't go back and forth between states
                constexpr uint16_t SIDE_DISTANCE_DELTA_MM = 30;

                // If our path becomes blocked, we need to go into the path blocked state
                if(wallDetected(frontRange, WALL_FOLLOWING_FRONT_DISTANCE_MM)) {
                    wallFollowStatus = WallFollowStatus::PATH_BLOCKED;
                    motorInput.leftRpm = WALL_FOLLOWING_PATH_BLOCKED_SPEED.first;
                    motorInput.rightRpm = WALL_FOLLOWING_PATH_BLOCKED_SPEED.second;
                    break;
                }

                // Otherwise, if we have the wall again, we can just go into the
                // wall following state
                if(wallDetected(distance.frontRight, WALL_FOLLOWING_SIDE_MAX_DISTANCE_MM - SIDE_DISTANCE_DELTA_MM)) {
                    wallFollowStatus = WallFollowStatus::FOLLOWING;
                    if (wallDetected(distance.frontRight, WALL_FOLLOWING_SIDE_MIN_DISTANCE_MM)) {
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
        previousMotorInput.calculated = motorInput;
        lastValidMotorUpdateMs = nowMs;

    } else {
        // If we've elapsed the timeout period of just using the cached reading,
        // let's just stop everything and wait until we have sensors again
        if (nowMs - lastValidMotorUpdateMs > MOTOR_COMMAND_TIMEOUT_MS) {
            motorInput = {0.0f, 0.0f, true};
        } else {
            motorInput = previousMotorInput.calculated;
        }
    }

    // Do not extend recovery by holding a stale command after its time is up.
    if (wallFollowStatus == WallFollowStatus::STUCK &&
        recoveryElapsedMs >= WALL_FOLLOWING_RECOVERY_TIME_MS) {
        motorInput = {0.0f, 0.0f, true};
    }

    // If we have no stamina, stop even if there is no new web input.
    if (ROBOT_TOPHAT_IS_CONNECTED && stamina.valid && stamina.points == 0) {
        motorInput.leftRpm = WALL_FOLLOWING_STOP_SPEED.first;
        motorInput.rightRpm = WALL_FOLLOWING_STOP_SPEED.second;
    }

    // Send the new decision, a bounded hold, or the stamina/timeout stop.
    updateMotorRPM(motorInput);
    previousMotorInput.sent = motorInput;
    // Save the timestamp used to measure the next commanded-motion interval.
    lastUpdateMs = nowMs;

    return wallFollowStatus;
}
