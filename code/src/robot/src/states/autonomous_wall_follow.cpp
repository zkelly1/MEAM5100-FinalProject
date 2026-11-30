#include "autonomous_wall_follow.h"
#include "../../robot.h"
#include "../sensors/web_and_wifi/webserver.h"

const char *const WALL_FOLLOW_STATUS_STRS[WALL_FOLLOW_STATUS_COUNT] = {
    "FOLLOWING",
    "FINDING_WALL",
    "PATH_BLOCKED"
};

static WallFollowStatus wallFollowStatus = WallFollowStatus::FINDING_WALL;

WallFollowStatus autonomous_wall_follow(const WebReading &webInput,
                     const PositionReading &position,
                     const StaminaReading &stamina,
                     const BeaconReading &beacon,
                     const MotorReading &motor,
                     const ArmsReading &arms,
                     const DistanceReading &distance,
                     const bool called_as_substate)
{
    // TODO: Complete a wall-following circuit.
    // Keep the motors stopped until this behavior is implemented.
    MotorInput motorInput{};
    motorInput.valid = true;

    // We need distance readings to be valid to do this
    if(distance.all_readings_valid) {

        // Handle the substate accordingly.
        switch (wallFollowStatus) {
            // If we are just following the wall, let's make sure
            // there are no obstacles in front of us and that we
            // still have the wall. If both of this is true,
            // we can simply move forward
            case WallFollowStatus::FOLLOWING: {

                // First, let's check the front.
                // If it's blocked, let's switch to the path
                // blocked state


                break;
            }


            // If our path is blocked in the forward direction,
            // we need to rotate to the left (our sensor is on the right)
            // until we are not blocked.
            case WallFollowStatus::PATH_BLOCKED: {
                break;
            }

            // If we do not have a wall on our right,
            // let's search for one
            case WallFollowStatus::FINDING_WALL: {
                break;
            }

        }
    }

    // If we have no stamina, stop even if there is no new web input.
    if (stamina.valid && stamina.points == 0) {
        motorInput.leftRPM = 0.0f;
        motorInput.rightRPM = 0.0f;
        motorInput.valid = true;
    }

    updateMotorRPM(motorInput);

    return wallFollowStatus;
}
