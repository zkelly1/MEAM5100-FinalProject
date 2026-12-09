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
    "NoPathFound"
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
NavigationStatus autonomous_navigate(const WebReading &webInput,
                     const PositionReading &position,
                     const StaminaReading &stamina,
                     const BeaconReading &beacon,
                     const MotorReading &motor,
                     const ArmsReading &arms,
                     const DistanceReading &distance,
                     const bool calledAsSubstate)
{
    // Stay stopped while planning or waiting for valid position readings.
    MotorInput motorInput{};
    motorInput.valid = true;

    // The website and parent states both supply a Vive coordinate pair in args["goal"].
    if (webInput.valid) {
        const JsonArrayConst coordinates = webInput.args["goal"].as<JsonArrayConst>();
        const std::pair<int, int> goal{coordinates[0].as<int>(), coordinates[1].as<int>()};

        // If we have a new goal, update the target goal we are searching for
        if (goal != searchGoalXy) {
            resetNav();
            searchGoalXy = goal;
            searchGoalCell = viveToCell(goal);
        }
    }

    // If we are planning the path, we need to continue
    // expanding A* while not moving, otherwise, just follow it
    switch (navigationStatus) {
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
                // Clear out all the memory we used for path finding
                resetNav();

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
                // Clean up the memory we used for path finding
                resetNav();

                // Update the navigation path finding state
                navigationStatus = NavigationStatus::ARRIVED_AT_DESTINATION;

                // Swap states back to manual control
                if(!calledAsSubstate) {
                    previousState = currentState;
                    currentState = RobotState::MANUAL_CONTROL;
                }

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

// Clear the previous search before initialization or after navigation ends.
void resetNav()
{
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
    const float fieldHeading = viveFieldHeading(position.back.x, position.back.y,
                                                position.front.x, position.front.y);
    // Coincident receivers or a singular projection cannot supply a steering angle.
    if (!std::isfinite(targetHeading) || !std::isfinite(fieldHeading)) return;
    const float headingError = std::remainder(targetHeading - fieldHeading, 360.0f);

    // The further we are from facing the target, the more we should turn.
    // Limit that correction so we still turn slowly even for a large error.
    const float turnRpm = std::clamp(
        NAV_HEADING_KP_RPM_PER_DEGREE * headingError,
        -NAV_MAX_TURN_SPEED_RPM,
        NAV_MAX_TURN_SPEED_RPM
    );

    // If we are facing the target, use our normal slow forward speed.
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
