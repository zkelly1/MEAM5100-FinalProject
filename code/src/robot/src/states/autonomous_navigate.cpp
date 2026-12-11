#include "../data/vive_calibration.h"
#include "autonomous_navigate.h"
#include <Arduino.h>
#include "../../robot.h"
#include "../sensors/web_and_wifi/webserver.h"
#include "../sensors/motor/motor.h"
#include "../sensors/tophat/tophat.h"
#include "../sensors/vive_detection/vive_detection.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <iterator>
#include <queue>
#include <utility>

static constexpr double MS_PER_MINUTE = 60000.0;

const char *const NAVIGATION_STATUS_STRS[NAVIGATION_STATUS_COUNT] = {
    "AutoNAV_OFF",
    "Planning",
    "FollowingPath",
    "ArrivedAtDestination",
    "NoPathFound",
    "CollectingLocationSamples"
};

// Load the saved obstacle points into our shared vector once at startup.
// The data is compiled into the firmware, so we don't need an SD card or filesystem.
const std::vector<std::pair<int, int>> BLOCKED_CELLS(
    std::begin(MAP_OBSTACLE_POINTS), std::end(MAP_OBSTACLE_POINTS)
);

// Fixed grids indexed by cell ID avoid per-entry heap allocations.
constexpr uint16_t NAV_UNVISITED = UINT16_MAX;

// Let's also mark the blocked cells in a fixed lookup table. This way, each
// A* neighbor check doesn't have to search through the whole vector of points.
static const std::array<bool, MAP_CELL_COUNT> BLOCKED_CELL_LOOKUP = [] {
    std::array<bool, MAP_CELL_COUNT> blocked{};

    for (const std::pair<int, int> &cell : BLOCKED_CELLS) {
        blocked[cell.second * MAP_GRID_WIDTH + cell.first] = true;
    }

    return blocked;
}();

static_assert(MAP_CELL_COUNT < UINT16_MAX, "Number of Cell IDs and path costs must fit in uint16_t");
static uint16_t ancestors[MAP_CELL_COUNT];
static uint16_t gScore[MAP_CELL_COUNT];

// Each entry stores {-fScore, cellId}. std::pair compares priority first,
// so the default max-heap pops the lowest f-score without a custom class.
static std::priority_queue<std::pair<float, int>> frontier;

enum class AUTONOMOUS_NAVIGATE_METHOD : uint8_t { NAIVE, A_STAR };
static AUTONOMOUS_NAVIGATE_METHOD navigateMethod = AUTONOMOUS_NAVIGATE_METHOD::A_STAR;
// Keep the plan for one turn and one straight drive between Vive measurements.
static VivePoseSamples naiveSamples{};
static uint32_t moveStartMs = 0;
static uint32_t turnTimeMs = 0;
static uint32_t driveTimeMs = 0;
static double steeringHeading = NAN;
static double steeringTargetHeading = NAN;
static double steeringHeadingError = NAN;

// Navigation stays off until a goal starts a search.
static NavigationStatus navigationStatus = NavigationStatus::AUTO_NAV_OFF;

// Save the raw Vive coordinates for the current search.
static std::pair<int, int> searchStartXy;
static std::pair<int, int> searchStartCell;

// (0, 0) is outside the accepted Vive bounds, so the first valid goal differs.
static std::pair<int, int> searchGoalXy{0, 0};
static std::pair<int, int> searchGoalCell;

// Store the finished path as integer cell IDs, from start to goal.
static std::vector<int> path;

// The path includes our starting cell at index 0.
// Once we start following it, we can move on to the next cell.
static int currentPathIndex = 0;
static NavigationStatus waypointStatus = NavigationStatus::AUTO_NAV_OFF;
static bool searchInitialized = false;

// Helper declarations
void resetNav();
static void A_star();
static void construct_path(const std::pair<int, int> &start, const std::pair<int, int> &goal);
static int cellId(const std::pair<int, int> &cell);
static std::pair<int, int> flatCellTo2d(int flattenedCellId);
static bool isTraversable(const std::pair<int, int> &cell);
static float heuristic(const std::pair<int, int> &cell, const std::pair<int, int> &goal);
static std::pair<int, int> cellToVive(const std::pair<int, int> &cell);
static NavigationStatus autonomous_navigate_naive(const PositionReading &position, const StaminaReading &stamina,
                                                 const std::pair<int, int> &goal);

static NavigationStatus autonomous_navigate_a_star(const PositionReading &position,
                                                  const StaminaReading &stamina,
                                                  const std::pair<int, int> &goal)
{
    // Stay stopped while planning or waiting for valid position readings.
    MotorInput motorInput{};
    motorInput.valid = true;

    switch (navigationStatus) {
        case NavigationStatus::COLLECTING_LOCATION_SAMPLES: {
            // First, let's get a starting position while the wheels are stopped.
            // allReadingsValid becomes true once we have enough samples for a pose.
            const PositionReading average = collectAveragePoseSample(
                position, naiveSamples, NAV_A_STAR_N_SAMPLES_PER_POINT);
            if (!average.allReadingsValid) {
                break;
            }

            // Start the frontier in the cell containing the measured axle midpoint.
            searchStartXy = poseToAxlePosition(average);
            searchStartCell = viveToCell(searchStartXy);
            searchInitialized = true;

            // Only put the start on the frontier if both ends of the route are open.
            // An empty frontier will report NoPathFound when we start planning.
            if (isTraversable(searchStartCell) && isTraversable(searchGoalCell)) {
                gScore[cellId(searchStartCell)] = 0;
                frontier.push({-heuristic(searchStartCell, searchGoalCell), cellId(searchStartCell)});
            }
            navigationStatus = NavigationStatus::PLANNING;
            break;
        }

        case NavigationStatus::PLANNING: {
            // resetNav can run before the website sends a destination.
            if (!searchInitialized) {
                break;
            }

            // Expand cells until this loop's planning time runs out. The frontier
            // keeps the remaining cells for the next time through the loop.
            const uint32_t startedUs = micros();
            while (navigationStatus == NavigationStatus::PLANNING &&
                   static_cast<uint32_t>(micros() - startedUs) < PER_ITERATION_PLANNING_TIME_US) {
                A_star();
            }
            break;
        }

        case NavigationStatus::FOLLOWING_PATH: {
            const int lastPathIndex = static_cast<int>(path.size()) - 1;

            // The path starts in our current cell. Skip ahead to the first waypoint.
            if (waypointStatus == NavigationStatus::AUTO_NAV_OFF) {
                currentPathIndex = std::min(currentPathIndex + AUTO_NAV_A_STAR_SMOOTHING_FACTOR, lastPathIndex);
                waypointStatus = NavigationStatus::COLLECTING_LOCATION_SAMPLES;
            }

            // For an intermediate waypoint, aim for the center of its cell. For
            // the last one, use the actual Vive coordinates the user requested.
            const bool isFinalWaypoint = currentPathIndex == lastPathIndex;
            const auto waypoint = isFinalWaypoint ? goal : cellToVive(flatCellTo2d(path[currentPathIndex]));

            // Let naive navigation handle the samples, turn, and drive for this leg.
            // It updates waypointStatus while A* stays in FOLLOWING_PATH.
            autonomous_navigate_naive(position, stamina, waypoint);

            // If we arrived at this local destination
            if (waypointStatus == NavigationStatus::ARRIVED_AT_DESTINATION) {

                // If it's the global destination, both navigation measures turn off
                if (isFinalWaypoint) {
                    waypointStatus = NavigationStatus::AUTO_NAV_OFF;
                    navigationStatus = NavigationStatus::ARRIVED_AT_DESTINATION;

                // Otherwise, we need to search for the next waypoint along the path
                } else {
                    // Collect a fresh pose before calculating the turn to the next waypoint.
                    currentPathIndex = std::min(currentPathIndex + AUTO_NAV_A_STAR_SMOOTHING_FACTOR, lastPathIndex);
                    waypointStatus = NavigationStatus::COLLECTING_LOCATION_SAMPLES;
                }
            }

            // Naive navigation already sent the motor command, so return before
            // the stopped command below can overwrite it.
            return navigationStatus;
        }

        default:
            break;
    }

    // Keep planning, but stop the wheels if the connected Top Hat reports zero stamina or has no valid reading.
    if (ROBOT_TOPHAT_IS_CONNECTED && (!stamina.valid || stamina.points == 0)) {
        motorInput.leftRpm = 0.0f;
        motorInput.rightRpm = 0.0f;
    }
    updateMotorRPM(motorInput);

    return navigationStatus;
}

static NavigationStatus autonomous_navigate_naive(const PositionReading &position,
                                                 const StaminaReading &stamina,
                                                 const std::pair<int, int> &goal)
{
    // Start each loop stopped. Once we know which move to make, we'll set the wheel speeds below.
    MotorInput motorInput{};
    motorInput.valid = true;

    // Save the state we started in so we can tell when we just finished moving.
    const uint32_t nowMs = millis();
    const NavigationStatus previousStatus = waypointStatus;

    switch (waypointStatus) {
        case NavigationStatus::COLLECTING_LOCATION_SAMPLES: {
            // Stay at this point until we have enough distinct samples for a pose.
            const PositionReading average = collectAveragePoseSample(
                position, naiveSamples, NAV_NAIVE_N_SAMPLES_PER_POINT);

            // allReadingsValid only becomes true once we have enough samples and a usable heading.
            if (!average.allReadingsValid) {
                break;
            }

            // Use the axle for both the distance and the bearing. Turning in place
            // moves the front receiver, but the axle stays at the same point.
            const auto origin = poseToAxlePosition(average);

            // (0, 0) means the axle could not be located on the field.
            // Stay stopped and collect another pose before planning a move.
            if (origin == std::pair<int, int>{0, 0}) {
                break;
            }

            // If we haven't started searching, let's begin having saved
            // our start position
            if (!searchInitialized) {
                searchStartXy = origin;
                searchStartCell = viveToCell(origin);
                searchInitialized = true;
            }

            const auto originMm = viveToFieldMm(origin.first, origin.second);
            const auto goalMm = viveToFieldMm(goal.first, goal.second);
            const double distanceMm = std::hypot(goalMm.first - originMm.first,
                                                 goalMm.second - originMm.second);

            if (distanceMm <= NAV_NAIVE_POSITION_TOLERANCE_MM) {
                waypointStatus = NavigationStatus::ARRIVED_AT_DESTINATION;
                break;
            }

            // Compare both headings in the calibrated field frame, including the
            // receiver mounting angle, so we know which way to turn the chassis.
            steeringHeading = viveRobotFieldHeading(average.back.x, average.back.y,
                                                   average.front.x, average.front.y);
            steeringTargetHeading = viveFieldHeading(origin.first, origin.second,
                                                   goal.first, goal.second);

            // Wrap the error so we take the shorter turn across +/-180 degrees.
            steeringHeadingError = std::remainder(steeringTargetHeading - steeringHeading, 360.0);
            if (!std::isfinite(distanceMm) || !std::isfinite(steeringHeadingError)) {
                break;
            }

            // During an in-place turn each wheel traces a circle with diameter
            // equal to the track width. The turn angle gives the fraction to travel.
            const double turnRevs = std::fabs(steeringHeadingError) / 360.0
                                  * NAV_TRACK_WIDTH_MM / NAV_WHEEL_DIAMETER_MM;
            turnTimeMs = std::lround(turnRevs * MS_PER_MINUTE / NAV_NAIVE_TURN_SPEED_RPM);

            // Only drive part of the way if the goal is far away. At the next stop
            // we'll use the Vive to see how far we actually moved.
            const double driveMm = std::min(distanceMm, static_cast<double>(NAV_NAIVE_MAX_DRIVE_MM));
            const double driveRevs = driveMm / (3.14159265358979323846 * NAV_WHEEL_DIAMETER_MM);
            driveTimeMs = std::lround(driveRevs * MS_PER_MINUTE / NAV_NAIVE_FORWARD_SPEED_RPM);

            // If we're already facing the goal, we can start driving straight away.
            moveStartMs = nowMs;
            if (std::fabs(steeringHeadingError) > NAV_NAIVE_HEADING_TOLERANCE_DEGREES) {
                waypointStatus = NavigationStatus::PLANNING;
            } else {
                waypointStatus = NavigationStatus::FOLLOWING_PATH;
            }

            break;
        }

        case NavigationStatus::PLANNING: {
            // The turn is timed, so we can finish it even if Vive drops out.
            if (nowMs - moveStartMs >= turnTimeMs) {
                moveStartMs = nowMs;
                waypointStatus = NavigationStatus::FOLLOWING_PATH;
            }
            break;
        }

        case NavigationStatus::FOLLOWING_PATH: {
            // When the drive time runs out, stop and collect a fresh pose.
            if (nowMs - moveStartMs >= driveTimeMs) {
                waypointStatus = NavigationStatus::COLLECTING_LOCATION_SAMPLES;
            }
            break;
        }

        default:
            break;
    }

    // Use the state we just selected so the new motor command starts on this loop.
    if (waypointStatus == NavigationStatus::PLANNING) {
        // Turn at the same wheel speed for the whole pivot. The saved heading
        // error tells us which wheel to run forward.
        motorInput.rightRpm = steeringHeadingError > 0 ? NAV_NAIVE_TURN_SPEED_RPM : -NAV_NAIVE_TURN_SPEED_RPM;
        motorInput.leftRpm = -motorInput.rightRpm;

    } else if (waypointStatus == NavigationStatus::FOLLOWING_PATH) {
        motorInput.leftRpm = NAV_NAIVE_FORWARD_SPEED_RPM;
        motorInput.rightRpm = NAV_NAIVE_FORWARD_SPEED_RPM;
    }

    // If stamina interrupts a move, measure where we stopped before trying again.
    if (ROBOT_TOPHAT_IS_CONNECTED && (!stamina.valid || stamina.points == 0)) {
        if (waypointStatus == NavigationStatus::PLANNING || waypointStatus == NavigationStatus::FOLLOWING_PATH) {
            waypointStatus = NavigationStatus::COLLECTING_LOCATION_SAMPLES;
        }

        motorInput.leftRpm = 0.0f;
        motorInput.rightRpm = 0.0f;
    }

    // The position read on the last moving loop cannot start a stationary batch.
    if (waypointStatus == NavigationStatus::COLLECTING_LOCATION_SAMPLES &&
        previousStatus != NavigationStatus::COLLECTING_LOCATION_SAMPLES) {
        naiveSamples.haveTimestamps = true;
        naiveSamples.lastFrontUpdateMs = position.front.lastUpdateMs;
        naiveSamples.lastBackUpdateMs = position.back.lastUpdateMs;
    }

    updateMotorRPM(motorInput);

    return waypointStatus;
}

NavigationStatus autonomous_navigate(const WebReading &webInput,
                     const PositionReading &position,
                     const StaminaReading &stamina,
                     const BeaconReading &beacon,
                     const MotorReading &motor,
                     const ArmsReading &arms,
                     const DistanceReading &distance,
                     const bool calledAsSubstate)
{
    // If the website or a parent state sent a new navigation request,
    // get the goal coordinates and the method we should use.
    if (webInput.valid) {
        const JsonArrayConst coordinates = webInput.args["goal"].as<JsonArrayConst>();
        const std::pair<int, int> requestedGoal{coordinates[0].as<int>(), coordinates[1].as<int>()};

        // Use A* unless the request specifically asks for naive navigation.
        const auto method = webInput.args["method"] == "naive"
            ? AUTONOMOUS_NAVIGATE_METHOD::NAIVE : AUTONOMOUS_NAVIGATE_METHOD::A_STAR;

        // Only start over if the goal or method changed. Repeating the same
        // request should not reset our saved start or interrupt the turn.
        if (requestedGoal != searchGoalXy || method != navigateMethod) {
            resetNav();

            // Save the new destination and method after clearing the old route.
            searchGoalXy = requestedGoal;
            searchGoalCell = viveToCell(requestedGoal);
            navigateMethod = method;
            if (method == AUTONOMOUS_NAVIGATE_METHOD::NAIVE) {
                waypointStatus = NavigationStatus::COLLECTING_LOCATION_SAMPLES;
            }
            navigationStatus = NavigationStatus::COLLECTING_LOCATION_SAMPLES;
        }
    }

    // Let the chosen method do its work and report where it finished.
    switch (navigateMethod) {
        case AUTONOMOUS_NAVIGATE_METHOD::A_STAR:
            autonomous_navigate_a_star(position, stamina, searchGoalXy);
            break;

        case AUTONOMOUS_NAVIGATE_METHOD::NAIVE:
            navigationStatus = autonomous_navigate_naive(position, stamina, searchGoalXy);
            break;
    }

    // Once navigation has finished, we no longer need the planned path.
    // Keep the goal and status until a new request arrives.
    if (navigationStatus == NavigationStatus::ARRIVED_AT_DESTINATION ||
        navigationStatus == NavigationStatus::NO_PATH_FOUND) {
        frontier = std::priority_queue<std::pair<float, int>>{};
        path.clear();
        currentPathIndex = 0;
    }

    // A parent state handles arrival when navigation is called as a substate.
    // Otherwise, we are done navigating and can return to manual control.
    if (navigationStatus == NavigationStatus::ARRIVED_AT_DESTINATION && !calledAsSubstate) {
        previousState = currentState;
        currentState = RobotState::MANUAL_CONTROL;
    }

    return navigationStatus;
}

// Clear the previous search before initialization or after navigation ends.
void resetNav()
{
    // Clear the naive start and turn progress for the next request.
    navigateMethod = AUTONOMOUS_NAVIGATE_METHOD::A_STAR;
    naiveSamples = {};
    searchStartXy = {};
    searchStartCell = {};
    steeringHeading = NAN;
    steeringTargetHeading = NAN;
    steeringHeadingError = NAN;

    // Clear the A* search and path as well.
    searchGoalXy = {0, 0};
    std::fill_n(ancestors, MAP_CELL_COUNT, NAV_UNVISITED);
    std::fill_n(gScore, MAP_CELL_COUNT, NAV_UNVISITED);
    frontier = std::priority_queue<std::pair<float, int>>{};
    path.clear();
    currentPathIndex = 0;
    waypointStatus = NavigationStatus::AUTO_NAV_OFF;
    searchInitialized = false;
    navigationStatus = NavigationStatus::PLANNING;
}

// Convert a grid cell to the Vive point we want to drive toward.
static std::pair<int, int> cellToVive(const std::pair<int, int> &cell)
{
    // First, move from the grid origin to this cell, then add half a cell
    // so we target its center instead of its lower corner.
    const int centerX = MAP_VIVE_ORIGIN_X + cell.first * MAP_VIVE_UNITS_PER_CELL
                        + MAP_VIVE_UNITS_PER_CELL / 2;
    const int centerY = MAP_VIVE_ORIGIN_Y + cell.second * MAP_VIVE_UNITS_PER_CELL
                        + MAP_VIVE_UNITS_PER_CELL / 2;

    // The last row and column may only contain part of a full cell.
    // Keep their targets inside the range that the Vive accepts.
    return mapToVive(std::min(MAP_VIVE_MAX_COORD, centerX),
                     std::min(MAP_VIVE_MAX_COORD, centerY));
}

// Expand at most one frontier entry per call.
static void A_star()
{
    // No cells remain to explore, so report failure instead of a usable path.
    if (frontier.empty()) {
        path.assign(1, NAV_NO_PATH);
        navigationStatus = NavigationStatus::NO_PATH_FOUND;
        return;
    }

    // Process at most one entry per call to keep the main loop responsive.
    const std::pair<float, int> entry = frontier.top();
    frontier.pop();
    const int currentId = entry.second;
    const std::pair<int, int> current = flatCellTo2d(currentId);
    const uint16_t currentG = gScore[currentId];

    // A cheaper route may have replaced this entry since it was queued.
    if (entry.first != -(currentG + heuristic(current, searchGoalCell))) {
        return;
    }

    // Reconstruct the path only after the goal is popped from the frontier.
    if (current == searchGoalCell) {
        construct_path(searchStartCell, searchGoalCell);
        navigationStatus = NavigationStatus::FOLLOWING_PATH;
        return;
    }

    // Check the cells directly to the right, left, above, and below us.
    static const std::pair<int, int> DIRECTIONS[] = {{1, 0}, {-1, 0}, {0, 1}, {0, -1}};
    for (const std::pair<int, int> &direction : DIRECTIONS) {

        // Construct the neighbor from the DY, DX
        const std::pair<int, int> neighbor{
            current.first + direction.first,
            current.second + direction.second
        };

        // Skip cells outside the grid or occupied by an obstacle.
        if (!isTraversable(neighbor)) {
            continue;
        }

        // Moving to an adjacent cell adds one to the cost of reaching it.
        const uint16_t tentativeG = currentG + 1;
        const int neighborId = cellId(neighbor);
        const uint16_t previous = gScore[neighborId];

        // If we already know an equally good or cheaper route, keep that route.
        if (tentativeG >= previous) {
            continue;
        }

        // Save this better route and queue the neighbor for exploration.
        ancestors[neighborId] = currentId;
        gScore[neighborId] = tentativeG;
        frontier.push({-(tentativeG + heuristic(neighbor, searchGoalCell)), neighborId});
    }
}

// Build the finished path using the parents saved during the search.
static void construct_path(const std::pair<int, int> &start, const std::pair<int, int> &goal)
{
    // Start at the goal and work backward until we reach the starting cell.
    const int startId = cellId(start);
    int currId = cellId(goal);

    // Include the goal itself, even if the start and goal are the same cell.
    path.clear();
    path.push_back(currId);

    // Each parent tells us which cell we came from along the best route.
    while (currId != startId) {
        currId = ancestors[currId];
        path.push_back(currId);
    }

    // We collected goal-to-start, so reverse it to get the order we will follow.
    std::reverse(path.begin(), path.end());
}

// Return the current planner state without advancing the search.
NavigatorReading readNavigator()
{
    NavigatorReading reading;
    reading.mode = navigationStatus;
    reading.modeName = NAVIGATION_STATUS_STRS[static_cast<uint8_t>(navigationStatus)];
    reading.path = path;
    reading.startPosXy = searchStartXy;
    reading.startCellXy = searchStartCell;
    reading.goalPosXy = searchGoalXy;
    reading.goalCellXy = searchGoalCell;
    reading.chassisHeadingDegrees = steeringHeading;
    reading.targetHeadingDegrees = steeringTargetHeading;
    reading.headingErrorDegrees = steeringHeadingError;
    return reading;
}

// Convert raw Vive coordinates to grid cells.
std::pair<int, int> viveToCell(const std::pair<int, int> &coordinates)
{
    const auto p = viveToMap(coordinates.first, coordinates.second);
    // Reject singular/outside points before converting to integer grid indices.
    if (!std::isfinite(p.first) || !std::isfinite(p.second) ||
        p.first < 1000-1e-7 || p.second < 1000-1e-7 ||
        p.first > 8000+1e-7 || p.second > 8000+1e-7) return {-1, -1};
    return {
        static_cast<int>(std::floor((p.first - MAP_VIVE_ORIGIN_X + 1e-7) / MAP_VIVE_UNITS_PER_CELL)),
        static_cast<int>(std::floor((p.second - MAP_VIVE_ORIGIN_Y + 1e-7) / MAP_VIVE_UNITS_PER_CELL))
    };
}

// Get a flattened ID for a 2D cell
static int cellId(const std::pair<int, int> &cell)
{
    return cell.second * MAP_GRID_WIDTH + cell.first;
}

// Get the X and Y coordinates back from a flattened cell ID.
static std::pair<int, int> flatCellTo2d(int flattenedCellId)
{
    // Each row contains MAP_GRID_WIDTH cells. The remainder gives the column,
    // and integer division gives the number of complete rows before this cell.
    return {
        flattenedCellId % MAP_GRID_WIDTH,
        flattenedCellId / MAP_GRID_WIDTH
    };
}

static bool isTraversable(const std::pair<int, int> &cell)
{
    // First, make sure this cell is inside the planning grid.
    if (cell.first < 0 || cell.first >= MAP_GRID_WIDTH ||
        cell.second < 0 || cell.second >= MAP_GRID_HEIGHT) {
        return false;
    }

    // The cell is inside the grid, so let's check whether the saved map blocks it.
    return !BLOCKED_CELL_LOOKUP[cellId(cell)];
}

// Euclidean grid distance; movement costs must be at least the distance traveled.
static float heuristic(const std::pair<int, int> &cell, const std::pair<int, int> &goal)
{
    const float dx = static_cast<float>(goal.first) - static_cast<float>(cell.first);
    const float dy = static_cast<float>(goal.second) - static_cast<float>(cell.second);
    return std::sqrt(dx * dx + dy * dy);
}
