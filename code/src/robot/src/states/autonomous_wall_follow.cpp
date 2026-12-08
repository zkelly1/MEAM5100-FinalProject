#include "autonomous_wall_follow.h"
#include "stuck.h"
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

// Stuck detection compares the last commanded motion with the current pose.
static MotorInput lastSentCommand{};

void resetWallFollow() {
    wallFollowStatus = WallFollowStatus::FINDING_WALL;
    lastSentCommand = {};
    resetStuck();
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

    // TEMPORARY ToF-only wall-follow test. Restore the original gate below afterwards.
    // const bool requiredSensorsValid = distance.frontTop.valid && distance.right.valid &&
    //     position.front.valid && (!ROBOT_TOPHAT_IS_CONNECTED || stamina.valid);
    const bool requiredSensorsValid = distance.frontTop.valid && distance.right.valid;

    switch (wallFollowStatus) {
        // If we are just following the wall, let's make sure
        // there are no obstacles in front of us and that we
        // still have the wall. If both of this is true,
        // we can simply move forward
        case WallFollowStatus::FOLLOWING: {
            // TEMPORARY: disable Vive-based stuck detection for the ToF-only test.
            // if (checkBecameStuck(lastSentCommand, position, stamina, millis())) {
            //     wallFollowStatus = WallFollowStatus::STUCK;
            //     break;
            // }

            // We need all required sensors valid to continue measuring.
            // Send a stop command until we get valid readings again.
            if (!requiredSensorsValid) {
                break;
            }


            // First, let's check the front.
            // If it's blocked, let's switch to the path
            // blocked state. Only a detected wall within the threshold blocks us.
            if(wallDetected(distance.frontTop, WALL_FOLLOWING_FRONT_DISTANCE_MM)) {
                wallFollowStatus = WallFollowStatus::PATH_BLOCKED;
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
            // TEMPORARY: disable Vive-based stuck detection for the ToF-only test.
            // if (checkBecameStuck(lastSentCommand, position, stamina, millis())) {
            //     wallFollowStatus = WallFollowStatus::STUCK;
            //     break;
            // }

            // We need all required sensors valid to continue measuring.
            // Send a stop command until we get valid readings again.
            if (!requiredSensorsValid) {
                break;
            }


            // Keep turning left unless we are ready to leave this status.
            motorInput.leftRpm = WALL_FOLLOWING_PATH_BLOCKED_SPEED.first;
            motorInput.rightRpm = WALL_FOLLOWING_PATH_BLOCKED_SPEED.second;

            // If the front is still blocked, keep turning.
            if (wallDetected(distance.frontTop, WALL_FOLLOWING_FRONT_CLEAR_DISTANCE_MM)) {
                break;
            }

            // If the right wall is still there, we can follow it again.
            if (wallDetected(distance.right, WALL_FOLLOWING_SIDE_MAX_DISTANCE_MM)) {
                // We will go back into the following state
                wallFollowStatus = WallFollowStatus::FOLLOWING;

                // If the wall is too close, let's just adjust to the left slightly
                if (wallDetected(distance.right, WALL_FOLLOWING_SIDE_MIN_DISTANCE_MM)) {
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

        // If we do not have a wall on our right,
        // let's search for one
        case WallFollowStatus::FINDING_WALL: {
            // TEMPORARY: disable Vive-based stuck detection for the ToF-only test.
            // if (checkBecameStuck(lastSentCommand, position, stamina, millis())) {
            //     wallFollowStatus = WallFollowStatus::STUCK;
            //     break;
            // }

            // We need all required sensors valid to continue measuring.
            // Send a stop command until we get valid readings again.
            if (!requiredSensorsValid) {
                break;
            }

            // If our path becomes blocked, we need to go into the path blocked state
            if(wallDetected(distance.frontTop, WALL_FOLLOWING_FRONT_DISTANCE_MM)) {
                wallFollowStatus = WallFollowStatus::PATH_BLOCKED;
                motorInput.leftRpm = WALL_FOLLOWING_PATH_BLOCKED_SPEED.first;
                motorInput.rightRpm = WALL_FOLLOWING_PATH_BLOCKED_SPEED.second;
                break;
            }

            // Otherwise, if we have the wall again, we can just go into the
            // wall following state
            if(wallDetected(distance.right, WALL_FOLLOWING_SIDE_ACQUIRE_DISTANCE_MM)) {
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

        // TEMPORARY: recovery is disabled with stuck detection. Keep the enum
        // entry for telemetry compatibility; this state cannot be entered above.
        /*
        case WallFollowStatus::STUCK: {
            // Recovery sends its own motor command while it is active.
            const StuckStatus status = stuck(webInput, position, stamina, beacon, motor, arms, distance, true);
            if (status != StuckStatus::FREED) {
                return wallFollowStatus;
            }
            
            // If we have become FREED, let's go back to wall following
            resetWallFollow();
            
            // Wait for the wall sensors before driving forward again.
            if (!requiredSensorsValid) {
                break;
            }
            motorInput = {WALL_FOLLOWING_FINDING_WALL_SPEED.first,
                          WALL_FOLLOWING_FINDING_WALL_SPEED.second, true};
            break;
        }
        */
        case WallFollowStatus::STUCK:
            break;

    }

    // TEMPORARY ToF-only test: retain the original Top Hat stop for restoration.
    /*
    // Stop following the wall if the connected Top Hat reports zero stamina.
    if (ROBOT_TOPHAT_IS_CONNECTED && stamina.valid && stamina.points == 0) {
        motorInput.leftRpm = WALL_FOLLOWING_STOP_SPEED.first;
        motorInput.rightRpm = WALL_FOLLOWING_STOP_SPEED.second;
    }
    */

    updateMotorRPM(motorInput);
    lastSentCommand = motorInput;

    return wallFollowStatus;
}
