#include "../data/vive_calibration.h"
#include "autonomous_goal.h"
#include <cstring>
#include "autonomous_find_cube.h"
#include "autonomous_find_beacon.h"
#include "autonomous_navigate.h"
#include "../../robot.h"
#include "../data/mapInfo.h"
#include "../sensors/web_and_wifi/webserver.h"

static constexpr double PI_VALUE = 3.14159265358979323846;
static constexpr double RADIANS_TO_DEGREES = 180.0 / PI_VALUE;
static constexpr double MS_PER_MINUTE = 60000.0;

const char *const GOAL_STATUS_STRS[GOAL_STATUS_COUNT] = {
    "FINDING_CUBE",
    "NAVIGATING_TO_GOAL",
    "SCORING",
    "SCORED",
    "FINDING_BEACON"
};

enum class AUTONOMOUS_GOAL_METHOD : uint8_t { NAIVE, A_STAR };

static AUTONOMOUS_GOAL_METHOD goalMethod = AUTONOMOUS_GOAL_METHOD::A_STAR;
static GoalStatus goalStatus = GoalStatus::FINDING_CUBE;
static std::pair<int, int> activeGoal{};

static bool findActiveGoal = false;
static const char *beaconColor = nullptr;
static const GoalApproach *activeApproach = nullptr;
static VivePoseSamples scoringSamples{};
static bool scoringMoveReady = false;
static float scoringTurnRpm = 0;
static uint32_t scoringTurnMs = 0;
static uint32_t scoringDriveMs = 0;
static uint32_t scoringElapsedMs = 0;
static uint32_t scoringLastMs = 0;
static bool scoringRunning = false;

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
    findActiveGoal = false;
    beaconColor = nullptr;
    activeApproach = nullptr;
    scoringSamples = {};
    scoringMoveReady = false;
    scoringRunning = false;
    scoringElapsedMs = 0;
    resetCubeSearch();
    resetBeaconSearch(); // Also clears navigation from the previous goal.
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
        // Start navigation once the bay sensor confirms we have the cube.
        case GoalStatus::FINDING_CUBE: {

            // Hold still until a destination is selected.
            if (!activeApproach) {
                updateMotorRPM(motorInput);
                break;
            }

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
            // Build a local WebReading so Navigate receives the selected goal in
            // args["goal"], just as it would for a command from the website.
            WebReading navigationInput;
            navigationInput.args["method"] = "a*";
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

        // Once we reach the approach point, turn toward the goal, drive up to it, and lift the cube in.
        case GoalStatus::SCORING: {
            // If the wheels were running on the last loop, count that time toward the move.
            // This lets us pause for stamina and pick up where we stopped.
            const uint32_t nowMs = millis();
            if (scoringRunning) {
                scoringElapsedMs += nowMs - scoringLastMs;
            }
            scoringLastMs = nowMs;
            scoringRunning = false;

            if (ROBOT_TOPHAT_IS_CONNECTED && (!stamina.valid || stamina.points == 0)) {
                updateMotorRPM(motorInput);
                break;
            }

            // Once we have a usable pose, plan the turn and drive up to the goal.
            // We save that plan once per scoring attempt and use it on the following loops.
            if (!scoringMoveReady) {
                // First, let's measure where we actually stopped. allReadingsValid only
                // becomes true once we have enough Vive samples for an averaged pose.
                const PositionReading average = collectAveragePoseSample(
                    position, scoringSamples, AUTONOMOUS_GOAL_N_SAMPLES);
                if (!average.allReadingsValid) {
                    updateMotorRPM(motorInput);
                    break;
                }

                // (0, 0) means we couldn't locate the axle on the field. Stay stopped and try again.
                const auto axle = poseToAxlePosition(average);
                if (axle == std::pair<int, int>{0, 0}) {
                    updateMotorRPM(motorInput);
                    break;
                }

                // From the saved approach point, follow the goal heading to the point
                // where we want to start extending the arms.
                const auto approachMm = viveToFieldMm(activeGoal.first, activeGoal.second);
                const double approachRadians = activeApproach->headingDegrees / RADIANS_TO_DEGREES;
                const double releaseX = approachMm.first + activeApproach->driveMm * std::cos(approachRadians);
                const double releaseY = approachMm.second + activeApproach->driveMm * std::sin(approachRadians);

                // A* can stop anywhere within its arrival tolerance, so aim from the measured axle.
                const auto axleMm = viveToFieldMm(axle.first, axle.second);
                const double dx = releaseX - axleMm.first;
                const double dy = releaseY - axleMm.second;
                const double driveMm = std::hypot(dx, dy);

                // Compare the two headings in the field frame. Wrapping the difference
                // gives us the shorter turn, even when the headings are on either side of 180 degrees.
                const double chassisHeading = viveRobotFieldHeading(average.back.x, average.back.y,
                                                                   average.front.x, average.front.y);
                const double targetHeading = std::atan2(dy, dx) * RADIANS_TO_DEGREES;
                const double headingError = std::remainder(targetHeading - chassisHeading, 360.0);
                if (!std::isfinite(headingError) || !std::isfinite(driveMm)) {
                    updateMotorRPM(motorInput);
                    break;
                }

                // As in naive navigation, use the wheel travel and the commanded RPM
                // to time the turn and the straight drive. Save both times before we move.
                const double turnRevs = std::fabs(headingError) / 360.0
                                      * NAV_TRACK_WIDTH_MM / NAV_WHEEL_DIAMETER_MM;
                scoringTurnRpm = headingError > 0 ? NAV_NAIVE_TURN_SPEED_RPM : -NAV_NAIVE_TURN_SPEED_RPM;
                scoringTurnMs = std::lround(turnRevs * MS_PER_MINUTE / NAV_NAIVE_TURN_SPEED_RPM);
                scoringDriveMs = std::lround(driveMm * MS_PER_MINUTE /
                                             (PI_VALUE * NAV_WHEEL_DIAMETER_MM * AUTONOMOUS_GOAL_DRIVE_RPM));
                scoringMoveReady = true;
            }

            // The release point is where we expect the axle to be after the timed turn and drive.
            const uint32_t releaseMs = scoringTurnMs + scoringDriveMs;

            // While shouldExtendArms is false, keep the cube tucked in the bay. Once we've spent
            // the planned time moving, command both arms to extend and hold them there.
            const bool shouldExtendArms = scoringElapsedMs >= releaseMs;
            ArmsInput armsInput{};
            armsInput.scoop = {shouldExtendArms ? SCOOP_MAX_ANGLE_DEGREES : SCOOP_TUCKED, true};
            armsInput.swing = {shouldExtendArms ? SWING_MAX_ANGLE_DEGREES : SWING_TUCKED, true};

            if (scoringElapsedMs < scoringTurnMs) {
                // First, run the wheels in opposite directions to turn in place.
                // The sign of scoringTurnRpm was picked from the heading error.
                motorInput.leftRpm = -scoringTurnRpm;
                motorInput.rightRpm = scoringTurnRpm;
                scoringRunning = true;

            } else if (scoringElapsedMs < releaseMs + AUTONOMOUS_GOAL_EXTEND_MS) {
                // Once the turn is done, drive straight toward the opening with the cube tucked.
                // At releaseMs the arms start opening, but we keep driving for the extension
                // time so the scoop can lift the cube over the lip while we're pushing forward.
                motorInput.leftRpm = AUTONOMOUS_GOAL_DRIVE_RPM;
                motorInput.rightRpm = AUTONOMOUS_GOAL_DRIVE_RPM;
                scoringRunning = true;

            } else {
                // We've finished pushing. The wheel commands default to zero on this loop,
                // and shouldExtendArms is still true, so we stop with both arms extended.
                goalStatus = GoalStatus::SCORED;
            }

            updateArms(armsInput);
            updateMotorRPM(motorInput);
            break;
        }

        case GoalStatus::FINDING_BEACON: // Handled before selecting a scoring method.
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

static GoalStatus autonomous_goal_naive(const StaminaReading &stamina)
{
    // Once the goal is selected, start its timed route and keep it between loops.
    if (!naiveActiveRoute && activeApproach) {
        for (const TimedGoalRoute &route : TIMED_GOAL_ROUTES) {
            if (std::strcmp(activeApproach->name, route.goal) == 0) {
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

    // Hold still until we receive a goal with a timed route.
    if (!naiveActiveRoute) {
        goalStatus = GoalStatus::FINDING_CUBE;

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
            goalStatus = command.extendScoop ? GoalStatus::SCORING : GoalStatus::NAVIGATING_TO_GOAL;
            naiveCommandRunning = true;
        } else if (!ROBOT_TOPHAT_IS_CONNECTED || (stamina.valid && stamina.points > 0)) {
            // We're lined up. Keep the wheels stopped and kick the cube toward the goal.
            goalStatus = GoalStatus::SCORED;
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

// Find the closer goal of the detected color using the robot's axle as the starting point.
static const char *findNearestGoal(const PositionReading &position, const char *color)
{
    // Wait for a fresh pair of Vive readings before deciding which goal is closer.
    if (!position.readingsSynced || !position.allReadingsValid) {
        return nullptr;
    }

    // (0, 0) means we couldn't place the axle on the field. Try again on the next loop.
    const auto axle = poseToAxlePosition(position);
    if (axle == std::pair<int, int>{0, 0}) {
        return nullptr;
    }

    const auto axleMm = viveToFieldMm(axle.first, axle.second);
    const char *nearestName = nullptr;
    double closestMm = INFINITY;

    for (const MapGoals &goal : MAP_GOALS) {
        // Each goal name starts with its color, so skip the other team's goals.
        if (std::strncmp(goal.name, color, std::strlen(color)) != 0) {
            continue;
        }

        // The saved goal centers are in map coordinates. Put the center and the axle
        // in field millimeters so the X and Y distances have the same scale.
        const auto centerVive = mapToVive(goal.coordinates.first, goal.coordinates.second);
        const auto centerMm = viveToFieldMm(centerVive.first, centerVive.second);
        const double distanceMm = std::hypot(centerMm.first - axleMm.first,
                                             centerMm.second - axleMm.second);

        // Keep the name of whichever goal is closer to the axle.
        if (distanceMm < closestMm) {
            closestMm = distanceMm;
            nearestName = goal.name;
        }
    }

    return nearestName;
}

static void updateActiveGoal(const WebReading &webInput)
{
    const JsonVariantConst goal = webInput.args["goal"];
    const char *goalName = goal.as<const char *>();
    std::pair<int, int> requestedGoal{};

    // Get the requested scoring method and goal from the website.
    const auto method = webInput.args["method"] == "naive"
        ? AUTONOMOUS_GOAL_METHOD::NAIVE : AUTONOMOUS_GOAL_METHOD::A_STAR;

    // Coordinates select a scoring goal only if they match a saved goal center.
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
        if (std::strcmp(goalName, "auto") == 0) {
            // A repeated auto request should keep the current search or selected goal.
            if (!findActiveGoal || method != goalMethod) {
                resetGoal();
                findActiveGoal = true;
                goalMethod = method;
                goalStatus = GoalStatus::FINDING_BEACON;
            }
            return;
        }

        // Find the coordinates of this named goal
        for (const MapGoals &mapGoal : MAP_GOALS) {

            if (std::strcmp(goalName, mapGoal.name) == 0) {
                requestedGoal = mapToVive(mapGoal.coordinates.first, mapGoal.coordinates.second);
                break;
            }
        }
    }

    // If we recognized the goal by name or by its map coordinates, use its saved approach.
    const GoalApproach *approach = nullptr;
    if (goalName) {
        for (const GoalApproach &candidate : GOAL_APPROACHES) {
            if (std::strcmp(goalName, candidate.name) == 0) {
                approach = &candidate;

                // A* drives to the approach point before turning to score.
                if (method == AUTONOMOUS_GOAL_METHOD::A_STAR) {
                    requestedGoal = mapToVive(candidate.point.first, candidate.point.second);
                }
                break;
            }
        }
    }

    // We're handling a manual goal selection here. If the beacon was choosing the goal,
    // switch to the user's selection even when the coordinates happen to match.
    // For repeated manual requests, restart only if the method or destination changed.
    if (findActiveGoal || method != goalMethod || requestedGoal != activeGoal) {
        resetGoal();
        activeGoal = requestedGoal;
        activeApproach = approach;
        goalMethod = method;
    }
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
    if (webInput.valid) {
        updateActiveGoal(webInput);
    }

    switch (goalStatus) {
        // If we want to automatically find the beacon to know which goal to go to
        case GoalStatus::FINDING_BEACON: {

            // If we haven't detected it yet, use autonomous find beacon to do so
            if (!beaconColor) {

                const BeaconSearchStatus status = autonomous_find_beacon(
                    webInput, position, stamina, beacon, motor, arms, distance, true);

                // If the beacon is not found, keep searching
                if (status != BeaconSearchStatus::BEACON_FOUND) {
                    break;
                }

                // Figure out what color it is, ignoring weird feedback like it being both at once
                const bool red = beacon.valid && beacon.clamped25Hz == BEACON_25_FREQUENCY_HZ;
                const bool blue = beacon.valid && beacon.clamped662Hz == BEACON_662_FREQUENCY_HZ;
                if (red == blue) {
                    break;
                }

                // Finialize the color
                beaconColor = red ? "red" : "blue";
            }

            // Wait for a usable pose, then load the scoring approach for the closer goal.
            const char *goalName = findNearestGoal(position, beaconColor);

            // If no goal, just break forn ow
            if (!goalName) {
                break;
            }

            // Find the approach path for this goal
            for (const GoalApproach &approach : GOAL_APPROACHES) {
                if (std::strcmp(approach.name, goalName) == 0) {
                    activeApproach = &approach;
                    activeGoal = mapToVive(approach.point.first, approach.point.second);
                    goalStatus = GoalStatus::FINDING_CUBE;
                    break;
                }
            }

            break;
        }


        // Otherwise, we don't have to find the beacon, just navigate to the goal and score it
        default: {
            switch (goalMethod) {
                case AUTONOMOUS_GOAL_METHOD::A_STAR:
                    autonomous_goal_a_star(webInput, position, stamina, beacon, motor, arms, distance);
                    break;

                case AUTONOMOUS_GOAL_METHOD::NAIVE:
                    autonomous_goal_naive(stamina);
                    break;
            }
            break;
        }
    }

    // Save the result before clearing the goal state for its next use.
    const GoalStatus status = goalStatus;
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