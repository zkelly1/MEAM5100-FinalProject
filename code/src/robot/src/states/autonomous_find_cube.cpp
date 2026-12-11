#include "autonomous_find_cube.h"
#include "../../robot.h"
#include "../sensors/web_and_wifi/webserver.h"

const char *const CUBE_SEARCH_STATUS_STRS[CUBE_SEARCH_STATUS_COUNT] = {
    "SEARCHING",
    "FOUND",
    "CAPTURED"
};

static CubeSearchStatus cubeSearchStatus = CubeSearchStatus::SEARCHING;

void resetCubeSearch() {
    cubeSearchStatus = CubeSearchStatus::SEARCHING;
}

CubeSearchStatus autonomous_find_cube(const WebReading &webInput,
                     const PositionReading &position,
                     const StaminaReading &stamina,
                     const BeaconReading &beacon,
                     const MotorReading &motor,
                     const ArmsReading &arms,
                     const DistanceReading &distance,
                     const bool calledAsSubstate)
{
    // Keep the motors stopped until cube finding is implemented.
    MotorInput motorInput{};
    motorInput.valid = true;

    // Autonomous goal starts with the cube already in the bay.
    if (calledAsSubstate) {
        updateMotorRPM(motorInput);
        return CubeSearchStatus::FOUND;
    }

    switch (cubeSearchStatus) {
        case CubeSearchStatus::SEARCHING: {
            // TODO: Search for a cube.
            break;
        }

        case CubeSearchStatus::FOUND: {
            // TODO: Handle finding a cube.
            break;
        }

        case CubeSearchStatus::CAPTURED: {
            // The parent state can now navigate to the goal.
            break;
        }
    }

    updateMotorRPM(motorInput);
    return cubeSearchStatus;
}
