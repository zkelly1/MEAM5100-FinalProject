#include "../data/vive_calibration.h"
#include "autonomous_goal.h"
#include <cstring>
#include "autonomous_find_cube.h"
#include "autonomous_navigate.h"
#include "../../robot.h"
#include "../data/mapInfo.h"
#include "../sensors/web_and_wifi/webserver.h"

const char *const GOAL_STATUS_STRS[GOAL_STATUS_COUNT] = {
    "FINDING_CUBE",
    "NAVIGATING_TO_GOAL",
    "SCORING",
    "SCORED"
};

static GoalStatus goalStatus = GoalStatus::FINDING_CUBE;
static std::pair<int, int> activeGoal{};

void resetGoal() {
    goalStatus = GoalStatus::FINDING_CUBE;
    activeGoal = {};
    resetCubeSearch();
    resetNav();
}

GoalStatus autonomous_goal(const WebReading &webInput,
                     const PositionReading &position,
                     const StaminaReading &stamina,
                     const BeaconReading &beacon,
                     const MotorReading &motor,
                     const ArmsReading &arms,
                     const DistanceReading &distance,
                     const bool calledAsSubstate)
{
    // If the website sent an update with a new goal
    if (webInput.valid) {
        // Interpret the goal as a string
        const JsonVariantConst goal = webInput.args["goal"];
        const char *name = goal.as<const char *>();

        // Clear the existing active goal
        activeGoal = {};

        // If we passed in coordinates, then we can just use those
        if (goal.is<JsonArrayConst>()) {
            activeGoal = {goal[0].as<int>(), goal[1].as<int>()};
        } else if (name) {
            if (std::strcmp(name, "auto") == 0) {
                // TODO: Find and read the beacon here to choose the goal.
                name = "red high";
            }

            // Resolve both automatic and manual selections using the shared map.
            for (const MapGoals &mapGoal : MAP_GOALS) {
                if (std::strcmp(name, mapGoal.name) == 0) {
                    activeGoal = mapToVive(mapGoal.coordinates.first, mapGoal.coordinates.second);
                    break;
                }
            }
        }
    }

    // A zero-speed command holds position while waiting for a goal or scoring.
    MotorInput motorInput{};
    motorInput.valid = true;

    switch (goalStatus) {
        // If we want to find a cube autonomously, let's use the autonomous find cube 
        // state
        case GoalStatus::FINDING_CUBE: {

            // Get the status of the cube search
            const CubeSearchStatus cubeStatus = autonomous_find_cube(
                webInput, position, stamina, beacon, motor, arms, distance, true);

            // If we have the cube, then we can navigate to the goal
            if (cubeStatus == CubeSearchStatus::CAPTURED) {
                goalStatus = GoalStatus::NAVIGATING_TO_GOAL;
            }

            break;
        }

        case GoalStatus::NAVIGATING_TO_GOAL: {
            // TODO: if no active goal, just stop, will fill this in later
            if (activeGoal.first == 0) {
                updateMotorRPM(motorInput);
                break;
            }
            // Build a local WebReading so Navigate receives the selected goal in
            // args["goal"], just as it would for a command from the website.
            WebReading navigationInput;
            navigationInput.args["goal"][0] = activeGoal.first;
            navigationInput.args["goal"][1] = activeGoal.second;
            navigationInput.valid = !navigationInput.args.overflowed();
            const NavigationStatus navigationStatus = autonomous_navigate(
                navigationInput, position, stamina, beacon, motor, arms, distance, true);

            if (navigationStatus == NavigationStatus::ARRIVED_AT_DESTINATION) {
                goalStatus = GoalStatus::SCORING;
            }
            break;
        }

        case GoalStatus::SCORING: {
            updateMotorRPM(motorInput);
            // TODO: Score the cube in the selected goal.
            goalStatus = GoalStatus::SCORED;
            break;
        }

        case GoalStatus::SCORED: {
            updateMotorRPM(motorInput);
            break;
        }
    }

    // Stop the motors if the connected Top Hat reports zero stamina.
    if (ROBOT_TOPHAT_IS_CONNECTED && stamina.valid && stamina.points == 0) {
        motorInput.leftRpm = 0.0f;
        motorInput.rightRpm = 0.0f;
        updateMotorRPM(motorInput);
    }

    // Preserve the result before resetting this state for its next use.
    const GoalStatus status = goalStatus;
    if (status == GoalStatus::SCORED) {
        resetGoal();

        // A parent state handles completion when this is called as a substate.
        if (!calledAsSubstate) {
            previousState = currentState;
            currentState = RobotState::MANUAL_CONTROL;
        }
    }

    return status;
}
