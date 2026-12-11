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
    "SCORED",
    "LINED_UP",
    "NO_ROUTE_TO_GOAL",
    "ENTERING_RAMP",
    "CLIMBING_RAMP",
    "CROSSING_PLATFORM",
    "ALIGNING_WITH_GOAL",
    "FINAL_APPROACH"
};

enum class AUTONOMOUS_GOAL_METHOD : uint8_t { NAIVE, A_STAR };

static AUTONOMOUS_GOAL_METHOD goalMethod = AUTONOMOUS_GOAL_METHOD::A_STAR;
static GoalStatus goalStatus = GoalStatus::FINDING_CUBE;
static std::pair<int, int> activeGoal{};

static const TimedGoalRoute *naiveActiveRoute = nullptr;
static unsigned naiveCommandIndex = 0;
static uint32_t naiveLastUpdateMs = 0;
static uint32_t naiveCommandElapsedMs = 0;
static bool naiveCommandRunning = false;

void resetGoal() {
    naiveActiveRoute = nullptr;
    naiveCommandIndex = 0;
    naiveCommandRunning = false;
    naiveCommandElapsedMs = 0;
    goalMethod = AUTONOMOUS_GOAL_METHOD::A_STAR;
    goalStatus = GoalStatus::FINDING_CUBE;
    activeGoal = {};
    resetCubeSearch();
    resetNav();
}

static GoalStatus autonomous_goal_a_star(const WebReading &webInput,
                     const PositionReading &position,
                     const StaminaReading &stamina,
                     const BeaconReading &beacon,
                     const MotorReading &motor,
                     const ArmsReading &arms,
                     const DistanceReading &distance)
{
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

        case GoalStatus::ENTERING_RAMP:
        case GoalStatus::CLIMBING_RAMP:
        case GoalStatus::CROSSING_PLATFORM:
        case GoalStatus::ALIGNING_WITH_GOAL:
        case GoalStatus::FINAL_APPROACH:
        case GoalStatus::NO_ROUTE_TO_GOAL:
        case GoalStatus::LINED_UP:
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

    return goalStatus;
}

static GoalStatus autonomous_goal_naive(const char *newGoalName,
                                        const StaminaReading &stamina)
{
    // If we receive a new goal name,
    // we need to update the route for this goal name
    if (newGoalName) {

        // Go through the saved routes and find it
        for (const TimedGoalRoute &route : TIMED_GOAL_ROUTES) {
            if (std::strcmp(newGoalName, route.goal) == 0) {
                naiveActiveRoute = &route;
                break;
            }
        }
    }

    // Count the time we actually spent on the current command.
    const uint32_t now = millis();
    if (naiveCommandRunning) {
        naiveCommandElapsedMs += now - naiveLastUpdateMs;

        // Once we've driven for the full duration, start the next command at zero.
        const GoalMotorCommand &command = naiveActiveRoute->commands[naiveCommandIndex];
        if (naiveCommandElapsedMs >= command.durationMs) {
            ++naiveCommandIndex;
            naiveCommandElapsedMs = 0;
        }
    }

    naiveLastUpdateMs = now;
    naiveCommandRunning = false;

    // Start with the wheels stopped and the scoop tucked around the cube.
    MotorInput motorInput{};
    motorInput.valid = true;

    ArmsInput armsInput{};
    armsInput.scoop = {SCOOP_TUCKED, true};

    // If we somehow have no route to the goal, let's report that here
    if (!naiveActiveRoute) {
        goalStatus = GoalStatus::NO_ROUTE_TO_GOAL;

    // Otherwise, let's get the route to the goal
    } else {
        const auto &commands = naiveActiveRoute->commands;

        // A short route ends at the first empty row. A full route ends after the last row.
        if (naiveCommandIndex < AUTONOMOUS_GOAL_NAIVE_MAX_GOAL_COMMANDS && commands[naiveCommandIndex].durationMs > 0) {
            const GoalMotorCommand &command = commands[naiveCommandIndex];

            // Drive the wheels at the speeds saved for this part of the route.
            motorInput.leftRpm = command.leftRpm;
            motorInput.rightRpm = command.rightRpm;

            if (command.extendScoop) {
                armsInput.scoop.angleDegrees = SCOOP_MAX_ANGLE_DEGREES;
            }

            // Report which part we're driving and let its timer run.
            goalStatus = command.status;
            naiveCommandRunning = true;
        } else {
            // We're lined up. Keep the wheels stopped and kick the cube toward the goal.
            goalStatus = GoalStatus::LINED_UP;
            armsInput.scoop.angleDegrees = SCOOP_MAX_ANGLE_DEGREES;
        }
    }

    // If we're out of stamina, pause the drive timer and hold the current arm position.
    if (ROBOT_TOPHAT_IS_CONNECTED && stamina.valid && stamina.points == 0) {
        motorInput.leftRpm = 0.0f;
        motorInput.rightRpm = 0.0f;
        naiveCommandRunning = false;
        armsInput.scoop.valid = false;
    }

    updateMotorRPM(motorInput);
    updateArms(armsInput);
    return goalStatus;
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
    // Leave this null to keep the naive route running between commands. A new goal or
    // scoring method gives it a name so it can start the corresponding route.
    const char *newGoalName = nullptr;

    // If the website sent an update with a new goal
    if (webInput.valid) {
        const JsonVariantConst goal = webInput.args["goal"];
        const char *goalName = goal.as<const char *>();
        std::pair<int, int> requestedGoal{};

        // Get the requested scoring method and goal from the website.
        const auto method = webInput.args["method"] == "naive"
            ? AUTONOMOUS_GOAL_METHOD::NAIVE : AUTONOMOUS_GOAL_METHOD::A_STAR;

        // If we passed in coordinates, then we can just use those
        if (goal.is<JsonArrayConst>()) {
            requestedGoal = {goal[0].as<int>(), goal[1].as<int>()};

            // Find which goal these coordinates map to
            for (const MapGoals &mapGoal : MAP_GOALS) {
                if (requestedGoal == mapToVive(mapGoal.coordinates.first, mapGoal.coordinates.second)) {
                    goalName = mapGoal.name;
                    break;
                }
            }

        // Otherwise, if we passed in a named goal (red high red low)
        } else if (goalName) {

            // If we want to autonomously detect which goal to go to
            // we will need to read the beacon
            if (std::strcmp(goalName, "auto") == 0) {
                // TODO: Find and read the beacon here to choose the goal.
                goalName = "red high";
            }

            // Find the coordinates of this named goal
            for (const MapGoals &mapGoal : MAP_GOALS) {

                if (std::strcmp(goalName, mapGoal.name) == 0) {
                    requestedGoal = mapToVive(mapGoal.coordinates.first, mapGoal.coordinates.second);
                    break;
                }
            }
        }

        // A goal name and its Vive coordinates can refer to the same destination.
        // Only start over if the destination or the scoring method changed.
        if (requestedGoal != activeGoal || method != goalMethod) {
            resetGoal();
            activeGoal = requestedGoal;
            goalMethod = method;
            newGoalName = goalName;
        }
    }

    // Let the chosen method work on the goal and return its status.
    GoalStatus status = goalStatus;
    switch (goalMethod) {
        case AUTONOMOUS_GOAL_METHOD::A_STAR:
            status = autonomous_goal_a_star(webInput, position, stamina, beacon, motor, arms, distance);
            break;

        case AUTONOMOUS_GOAL_METHOD::NAIVE:
            status = autonomous_goal_naive(newGoalName, stamina);
            break;
    }

    // Save the result before clearing the goal state for its next use.
    if (status == GoalStatus::SCORED) {
        resetGoal();

        // If a parent state called us, let it handle completion.
        // Otherwise, return to manual control now that we have scored.
        if (!calledAsSubstate) {
            previousState = currentState;
            currentState = RobotState::MANUAL_CONTROL;
        }
    }

    return status;
}
