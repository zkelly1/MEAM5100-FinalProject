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

const char *const NAVIGATION_STATUS_STRS[NAVIGATION_STATUS_COUNT] = {
    "AutoNAV_OFF",
    "Planning",
    "FollowingPath",
    "ArrivedAtDestination",
    "NoPathFound",
    "TurningToGoal"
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
// Save where naive navigation started and whether we have finished turning.
static std::pair<int, int> naiveStart{};
static bool naiveInitialized = false;
static bool naiveAligned = false;
static double naiveTargetHeading = 0;
static int naiveTurnDirection = 0;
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
static std::pair<int, int> nextCell{-1, -1};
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
static void setNavigationMotorSpeeds(const PositionReading &position,
                                    const std::pair<int, int> &target,
                                    MotorInput &motorInput);

// State function
static NavigationStatus autonomous_navigate_a_star(const WebReading &webInput,
                     const PositionReading &position,
                     const StaminaReading &stamina,
                     const BeaconReading &beacon,
                     const MotorReading &motor,
                     const ArmsReading &arms,
                     const DistanceReading &distance)
{
    // Stay stopped while planning or waiting for valid position readings.
    MotorInput motorInput{};
    motorInput.valid = true;

    // If we are planning the path, we need to continue
    // expanding A* while not moving, otherwise, just follow it
    switch (navigationStatus) {
        case NavigationStatus::TURNING_TO_GOAL:
        case NavigationStatus::AUTO_NAV_OFF: {
            break; 
        }

        case NavigationStatus::ARRIVED_AT_DESTINATION: {
            break; 
        }
        
        case NavigationStatus::NO_PATH_FOUND: {
            break;
        }

        // In the planning state, let's explore a bunch on the frontier in the
        // meantime
        case NavigationStatus::PLANNING: {
            if (!searchInitialized) {
                // A command may arrive before the Vive receivers are ready.
                if (searchGoalXy == std::pair<int, int>{0, 0} || !position.front.valid) {
                    break;
                }

                // Use the front sensor as the start, just as we do when following.
                searchStartXy = {position.front.x, position.front.y};
                searchStartCell = viveToCell(searchStartXy);
                if (isTraversable(searchStartCell) && isTraversable(searchGoalCell)) {
                    gScore[cellId(searchStartCell)] = 0;
                    frontier.push({-heuristic(searchStartCell, searchGoalCell), cellId(searchStartCell)});
                }
                searchInitialized = true;
            }

            const uint32_t startedUs = micros();
            while (navigationStatus == NavigationStatus::PLANNING && static_cast<uint32_t>(micros() - startedUs) < PER_ITERATION_PLANNING_TIME_US) {
                A_star();
            }
            break;
        }

        // The path is ready, we have to follow it
        case NavigationStatus::FOLLOWING_PATH: {

            // If no path was found, there is nothing to follow, that means we're done
            if (path.empty() || path.front() == NAV_NO_PATH) {
                // Update the navigation path finding state
                navigationStatus = NavigationStatus::NO_PATH_FOUND;

                // If no path is found, we want to stay in this 
                // state and let the user know about this via the 
                // status. Otherwise, it will be returned to the 
                // calling state

                break;
            }

            // Use the front sensor, just as we did when choosing the start.
            // Wait for a valid reading before getting the current position
            // and figuring out how to move to the next position
            if (!position.front.valid) {
                break;
            }
            const std::pair<int, int> currentCell = viveToCell({position.front.x, position.front.y});

            // If the front sensor has reached the goal cell, we are done.
            if (currentCell == searchGoalCell) {
                // Update the navigation path finding state
                navigationStatus = NavigationStatus::ARRIVED_AT_DESTINATION;

                break;
            }

            // We also need the back receiver to know which way we are facing.
            if (!position.readingsSynced || !position.allReadingsValid || !std::isfinite(position.heading)) {
                break;
            }

            // First, let's skip the starting cell since we were already there
            // when we planned the path. If the path only has one cell, keep it.
            if (currentPathIndex == 0 && path.size() > 1) {
                ++currentPathIndex;
            }

            // The path stores flattened cell IDs, so let's get the X and Y
            // of the cell we are currently trying to move to.
            nextCell = flatCellTo2d(path[currentPathIndex]);

            // Then, convert that cell to a point we can compare with the Vive.
            // Aim for the center while we are approaching the cell.
            std::pair<int, int> target = cellToVive(nextCell);

            // Get how far we are from the target in each direction.
            // Convert to floats first so these differences can be negative.
            const auto targetMm = viveToFieldMm(target.first, target.second);
            const auto frontMm = viveToFieldMm(position.front.x, position.front.y);

            // Combine the X and Y differences to get the straight-line distance.
            const float distanceToTarget = std::hypot(targetMm.first-frontMm.first, targetMm.second-frontMm.second);

            // If our front receiver has entered this cell, we've reached it.
            // We can also accept a point within the small distance tolerance.
            // Don't keep turning back toward the center of a cell we're already
            // in, since rotating also moves the front receiver around the axle.
            if ((currentCell == nextCell || distanceToTarget <= NAV_WAYPOINT_TOLERANCE_MM) &&
                currentPathIndex + 1 < static_cast<int>(path.size())) {

                ++currentPathIndex;
                nextCell = flatCellTo2d(path[currentPathIndex]);
                target = cellToVive(nextCell);
            }

            // Now, set the speeds to move toward whichever target we ended up
            // with. This also lets us keep moving when we advance to a new cell.
            setNavigationMotorSpeeds(position, target, motorInput);

            break;
        }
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
                                                 const StaminaReading &stamina)
{
    // Start with the motors stopped. We only move once the readings are valid.
    MotorInput motorInput{};
    motorInput.valid = true;


    // If we do not have a goal or valid Vive readings yet, let's wait here.
    // Keep our saved start so we can continue when the readings come back.
    if (searchGoalXy == std::pair<int, int>{0, 0} || !position.allReadingsValid ||
        !position.readingsSynced || !std::isfinite(position.heading)) {
        updateMotorRPM(motorInput);
        return navigationStatus;
    }


    // When we first start navigating, save the front Vive position.
    // We only save this once, since we want to turn toward the goal from here
    // and then drive straight along that direction.
    if (!naiveInitialized) {
        naiveStart = {position.front.x, position.front.y};

        // Also save the start for the navigation readout on the website.
        searchStartXy = naiveStart;
        searchStartCell = viveToCell(naiveStart);

        // Find the direction from our starting position to the goal.
        // Use the same calibrated axes as the minimap for both headings.
        // Raw Vive axes are distorted, so their angles are not physical turn angles.
        naiveTargetHeading = viveFieldHeading(naiveStart.first, naiveStart.second,
                                              searchGoalXy.first, searchGoalXy.second);
        naiveInitialized = true;
    }


    // Compare the current Vive reading directly with the requested coordinate.
    const double distanceToGoal = std::hypot(
        static_cast<double>(searchGoalXy.first) - position.front.x,
        static_cast<double>(searchGoalXy.second) - position.front.y);

    // The receivers are mounted diagonally, not along the robot's forward axis.
    // Remove that mounting angle just like the minimap does.
    const double heading = viveRobotFieldHeading(position.back.x, position.back.y,
                                                position.front.x, position.front.y);

    // If we have reached the goal, leave the motors stopped.
    // Allow the small position tolerance because Vive readings may skip
    // over the exact coordinate between measurements.
    if (navigationStatus == NavigationStatus::ARRIVED_AT_DESTINATION ||
        distanceToGoal <= NAV_NAIVE_POSITION_TOLERANCE) {
        navigationStatus = NavigationStatus::ARRIVED_AT_DESTINATION;

    // Otherwise, if our position and headings are usable, let's keep moving
    // through the turn and straight-drive steps.
    } else if (std::isfinite(distanceToGoal) && std::isfinite(heading) &&
               std::isfinite(naiveTargetHeading)) {

        // Find how far we still need to turn. Wrap the difference so we take
        // the shorter turn, including when we cross -180 and 180 degrees.
        const double headingError = std::remainder(naiveTargetHeading - heading, 360.0);

        steeringHeading = heading;
        steeringTargetHeading = naiveTargetHeading;
        steeringHeadingError = headingError;

        // Choose our turn direction once. A noisy reading near +/-180 should
        // not keep reversing the wheels while we are trying to line up.
        if (naiveTurnDirection == 0) {
            naiveTurnDirection = headingError > 0 ? 1 : -1;
        }

        // Once we have reached the target heading, keep the straight-drive phase.
        if (std::fabs(headingError) <= NAV_NAIVE_HEADING_TOLERANCE_DEGREES) {
            naiveAligned = true;
        }

        // If we have finished turning, drive both wheels at the same speed.
        if (naiveAligned) {
            navigationStatus = NavigationStatus::FOLLOWING_PATH;
            motorInput.leftRpm = NAV_NAIVE_FORWARD_SPEED_RPM;
            motorInput.rightRpm = NAV_NAIVE_FORWARD_SPEED_RPM;

        // Otherwise, keep turning in the chosen direction at our fixed speed.
        } else {
            navigationStatus = NavigationStatus::TURNING_TO_GOAL;
            const float turnRpm = naiveTurnDirection * NAV_NAIVE_TURN_SPEED_RPM;
            motorInput.leftRpm = -turnRpm;
            motorInput.rightRpm = turnRpm;
        }
    }

    // If the connected Top Hat has no stamina or valid reading, stop the wheels.
    // Keep our navigation progress so we can continue when stamina comes back.
    if (ROBOT_TOPHAT_IS_CONNECTED && (!stamina.valid || stamina.points == 0)) {
        motorInput.leftRpm = 0.0f;
        motorInput.rightRpm = 0.0f;
    }

    // Send whichever motor command we chose above.
    updateMotorRPM(motorInput);

    return navigationStatus;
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
        }
    }

    // Let the chosen method do its work and report where it finished.
    NavigationStatus status = navigationStatus;
    switch (navigateMethod) {
        case AUTONOMOUS_NAVIGATE_METHOD::A_STAR:
            status = autonomous_navigate_a_star(webInput, position, stamina, beacon, motor, arms, distance);
            break;

        case AUTONOMOUS_NAVIGATE_METHOD::NAIVE:
            status = autonomous_navigate_naive(position, stamina);
            break;
    }

    // Once navigation has finished, we no longer need the planned path.
    // Keep the goal and status until a new request arrives.
    if (status == NavigationStatus::ARRIVED_AT_DESTINATION ||
        status == NavigationStatus::NO_PATH_FOUND) {
        frontier = std::priority_queue<std::pair<float, int>>{};
        path.clear();
        currentPathIndex = 0;
        nextCell = {-1, -1};
    }

    // A parent state handles arrival when navigation is called as a substate.
    // Otherwise, we are done navigating and can return to manual control.
    if (status == NavigationStatus::ARRIVED_AT_DESTINATION && !calledAsSubstate) {
        previousState = currentState;
        currentState = RobotState::MANUAL_CONTROL;
    }

    return status;
}

// Clear the previous search before initialization or after navigation ends.
void resetNav()
{
    // Clear the naive start and turn progress for the next request.
    navigateMethod = AUTONOMOUS_NAVIGATE_METHOD::A_STAR;
    naiveStart = {};
    naiveInitialized = false;
    naiveAligned = false;
    naiveTargetHeading = 0;
    naiveTurnDirection = 0;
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
    nextCell = {-1, -1};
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

// Compute steering in physical field space, using the transformed receiver baseline.
static void setNavigationMotorSpeeds(const PositionReading &position,
                                    const std::pair<int, int> &target,
                                    MotorInput &motorInput)
{

    const float targetHeading = viveFieldHeading(position.front.x, position.front.y,
                                                 target.first, target.second);
    const float fieldHeading = viveRobotFieldHeading(position.back.x, position.back.y,
                                                position.front.x, position.front.y);
    // Coincident receivers or a singular projection cannot supply a steering angle.
    if (!std::isfinite(targetHeading) || !std::isfinite(fieldHeading)) return;
    const float headingError = std::remainder(targetHeading - fieldHeading, 360.0f);
    steeringHeading = fieldHeading;
    steeringTargetHeading = targetHeading;
    steeringHeadingError = headingError;

    // The further we are from facing the target, the more we should turn.
    // Limit the correction for large heading errors.
    const float turnRpm = std::clamp(
        NAV_HEADING_KP_RPM_PER_DEGREE * headingError,
        -NAV_MAX_TURN_SPEED_RPM,
        NAV_MAX_TURN_SPEED_RPM
    );

    // If we are facing the target, use our cruise forward speed.
    // As the heading error grows, reduce that speed until we are only
    // turning in place. This keeps us from driving away from the path.
    const float forwardRpm = NAV_FORWARD_SPEED_RPM * std::max(0.0f,
        1.0f - std::fabs(headingError) / NAV_TURN_IN_PLACE_ANGLE_DEGREES);

    // Finally, combine forward motion with the turn correction.
    // A positive correction makes the left wheel slower and the right wheel
    // faster to turn left. A negative correction does the opposite.
    motorInput.leftRpm = forwardRpm - turnRpm;
    motorInput.rightRpm = forwardRpm + turnRpm;
}

// Expand at most one frontier entry per call.
static void A_star()
{
    // No cells remain to explore, so report failure instead of a usable path.
    if (frontier.empty()) {
        path.assign(1, NAV_NO_PATH);
        navigationStatus = NavigationStatus::FOLLOWING_PATH;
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
