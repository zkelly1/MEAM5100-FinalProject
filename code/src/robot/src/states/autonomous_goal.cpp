#include "autonomous_goal.h"
#include "autonomous_find_cube.h"
#include "autonomous_navigate.h"
#include "../../robot.h"
#include "../sensors/web_and_wifi/webserver.h"

const char *const GOAL_STATUS_STRS[GOAL_STATUS_COUNT] = {
    "FINDING_CUBE",
    "NAVIGATING_TO_GOAL",
    "SCORING",
    "SCORED"
};

static GoalStatus goalStatus = GoalStatus::FINDING_CUBE;
static std::pair<int, int> currentGoal{};

void resetGoal() {
    goalStatus = GoalStatus::FINDING_CUBE;
    currentGoal = {};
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
    // The browser will supply whether this is a high goal or a low goal through goalPosXy.
    // TODO: I will clean this up more.
    if (webInput.valid && currentGoal != webInput.goalPosXy) {
        currentGoal = webInput.goalPosXy;
        // TODO: We might have to reset nav and things here. Need to do experimentation.
    }

    // Stay stopped while planning or waiting for valid position readings.
    MotorInput motorInput{};
    motorInput.valid = true;

    // Handle the different substates
    switch (goalStatus) {

        // If our goal is to find the cube, call the specific state for this
        case GoalStatus::FINDING_CUBE: {

            // Call the cube finding state 
            const CubeSearchStatus cubeStatus = autonomous_find_cube(
                webInput, position, stamina, beacon, motor, arms, distance, true);
            
            // If we captured the cube, let's begin navigating to the goal
            if (cubeStatus == CubeSearchStatus::CAPTURED) {
                goalStatus = GoalStatus::NAVIGATING_TO_GOAL;
            }

            break;
        }

        // If we are navigating to the GOAL (either high or low)
        // let's rely on the navigation substate to help us with this
        case GoalStatus::NAVIGATING_TO_GOAL: {
            // TODO: need to clean this up
            const NavigationStatus navigationStatus = autonomous_navigate(
                webInput, position, stamina, beacon, motor, arms, distance, true);
            
            // If we arrived at the destination, then we will attempt to score
            if (navigationStatus == NavigationStatus::ARRIVED_AT_DESTINATION) {
                goalStatus = GoalStatus::SCORING;
            }
            break;
        }

        // If we are scoring, we will get our angle right, then 
        // activate the servo kicker. Maybe handle this differently 
        // for high and low goals
        case GoalStatus::SCORING: {
            updateMotorRPM(motorInput);
            // TODO: Score the cube in the selected goal.
            goalStatus = GoalStatus::SCORED;
            break;
        }

        // If we scored, then just send a stop command
        case GoalStatus::SCORED: {
            updateMotorRPM(motorInput);
            break;
        }
    }

    // Override the substate's motor command if we have no stamina.
    if (stamina.valid && stamina.points == 0) {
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
