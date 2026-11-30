#include "autonomous_navigate.h"
#include <Arduino.h>
#include "../../robot.h"
#include "../sensors/web_and_wifi/webserver.h"
#include "../sensors/motor/motor.h"
#include "../sensors/tophat/tophat.h"
#include "../sensors/vive_detection/vive_detection.h"

#include <algorithm>
#include <cmath>
#include <queue>
#include <unordered_map>
#include <utility>

const char *const NAVIGATION_STATUS_STRS[NAVIGATION_STATUS_COUNT] = {
    "AutoNAV_OFF",
    "Planning",
    "FollowingPath",
    "ArrivedAtDestination",
    "NoPathFound"
};

// Placeholder obstacles at (30, 30), (30, 31), and (30, 32).
// Replace these with the field map and allow room for the robot.
const std::unordered_map<int, bool> blockedCells = {
    {30 * NAV_GRID_WIDTH + 30, true},
    {31 * NAV_GRID_WIDTH + 30, true},
    {32 * NAV_GRID_WIDTH + 30, true}
};

// Fixed grids indexed by cell ID avoid per-entry heap allocations.
constexpr int NAV_CELL_COUNT = NAV_GRID_WIDTH * NAV_GRID_HEIGHT;
constexpr uint16_t NAV_UNVISITED = UINT16_MAX;

static_assert(NAV_CELL_COUNT < UINT16_MAX, "Number of Cell IDs and path costs must fit in uint16_t");
static uint16_t ancestors[NAV_CELL_COUNT];
static uint16_t gScore[NAV_CELL_COUNT];

// Each entry stores {-fScore, cellId}. std::pair compares priority first,
// so the default max-heap pops the lowest f-score without a custom class.
static std::priority_queue<std::pair<float, int>> frontier;

// Navigation stays off until a goal starts a search.
static NavigationStatus navigationStatus = NavigationStatus::AutoNAV_OFF;

// Save the raw Vive coordinates for the current search.
static std::pair<int, int> searchStartXY;
static std::pair<int, int> searchStartCell;

// (0, 0) is outside the accepted Vive bounds, so the first valid goal differs.
static std::pair<int, int> searchGoalXY{0, 0};
static std::pair<int, int> searchGoalCell;

// Store the finished path as integer cell IDs, from start to goal.
static std::vector<int> path;

// Helper declarations
void resetNav();
static void A_star();
static void construct_path(const std::pair<int, int> &start, const std::pair<int, int> &goal);
static int cellId(const std::pair<int, int> &cell);
static bool isTraversable(const std::pair<int, int> &cell);
static float heuristic(const std::pair<int, int> &cell, const std::pair<int, int> &goal);

// State function
NavigationStatus autonomous_navigate(const WebReading &webInput,
                     const PositionReading &position,
                     const StaminaReading &stamina,
                     const BeaconReading &beacon,
                     const MotorReading &motor,
                     const ArmsReading &arms,
                     const DistanceReading &distance,
                     const bool called_as_substate)
{
    // Keep the motors stopped while we work on planning only.
    MotorInput motorInput{};
    motorInput.valid = true;

    // Start a new search by ensuring all previous search related
    // functionality is cleared and start / goal are established
    if (webInput.valid && searchGoalXY != webInput.goalPosXY) {
        // Clear out any searching we have so far.
        resetNav();

        // Use the front sensor as the start so we can drive it toward the target.
        // TODO: Decide what to do if the front sensor is not valid.
        searchStartXY = {position.front.x, position.front.y};
        searchGoalXY = webInput.goalPosXY;

        // Append the first items to the queue for searching
        searchStartCell = viveToCell(searchStartXY);
        searchGoalCell = viveToCell(searchGoalXY);
        if (isTraversable(searchStartCell) && isTraversable(searchGoalCell)) {
            gScore[cellId(searchStartCell)] = 0;
            frontier.push({-heuristic(searchStartCell, searchGoalCell), cellId(searchStartCell)});
        }
    }


    // If we are planning the path, we need to continue
    // expanding A* while not moving, otherwise, just follow it
    switch (navigationStatus) {
        case NavigationStatus::AutoNAV_OFF: {
            break; 
        }

        case NavigationStatus::ArrivedAtDestination: {
            break; 
        }
        
        case NavigationStatus::NoPathFound: {
            break;
        }

        // In the planning state, let's explore a bunch on the frontier in the
        // meantime
        case NavigationStatus::Planning: {
            const uint32_t started = micros();
            while (navigationStatus == NavigationStatus::Planning && static_cast<uint32_t>(micros() - started) < perIterationPlanningTimeUS) {
                A_star();
            }
            break;
        }

        // The path is ready, we have to follow it
        case NavigationStatus::FollowingPath: {

            // If no path was found, there is nothing to follow, that means we're done
            if (path.empty() || path.front() == NAV_NO_PATH) {
                // Clear out all the memory we used for path finding
                resetNav();

                // Update the navigation path finding state
                navigationStatus = NavigationStatus::NoPathFound;

                // Swap states (back to manual control for now)
                if(!called_as_substate) {
                    PREVIOUS_STATE = CURRENT_STATE;
                    CURRENT_STATE = RobotState::ManualControl;
                }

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
                navigationStatus = NavigationStatus::ArrivedAtDestination;

                // Swap states back to manual control
                if(!called_as_substate) {
                    PREVIOUS_STATE = CURRENT_STATE;
                    CURRENT_STATE = RobotState::ManualControl;
                }

                break;
            }

            // TODO, actually follow the path

            break;
        }
    }

    // Stamina affects motor output, not planning.
    if (stamina.valid && stamina.points == 0) {
        motorInput.leftRPM = 0.0f;
        motorInput.rightRPM = 0.0f;
    }
    updateMotorRPM(motorInput);

    return navigationStatus;
}

// Clear the previous search before initialization or after navigation ends.
void resetNav()
{
    searchGoalXY = {0, 0};
    std::fill_n(ancestors, NAV_CELL_COUNT, NAV_UNVISITED);
    std::fill_n(gScore, NAV_CELL_COUNT, NAV_UNVISITED);
    frontier = std::priority_queue<std::pair<float, int>>{};
    path.clear();
    navigationStatus = NavigationStatus::Planning;
}

// Expand at most one frontier entry per call.
static void A_star()
{
    // No cells remain to explore, so report failure instead of a usable path.
    if (frontier.empty()) {
        path.assign(1, NAV_NO_PATH);
        navigationStatus = NavigationStatus::FollowingPath;
        return;
    }

    // Process at most one entry per call to keep the main loop responsive.
    const std::pair<float, int> entry = frontier.top();
    frontier.pop();
    const int currentId = entry.second;
    const std::pair<int, int> current{currentId % NAV_GRID_WIDTH, currentId / NAV_GRID_WIDTH};
    const uint16_t currentG = gScore[currentId];

    // A cheaper route may have replaced this entry since it was queued.
    if (entry.first != -(currentG + heuristic(current, searchGoalCell))) {
        return;
    }

    // Reconstruct the path only after the goal is popped from the frontier.
    if (current == searchGoalCell) {
        construct_path(searchStartCell, searchGoalCell);
        navigationStatus = NavigationStatus::FollowingPath;
        return;
    }

    // Check the cells directly to the right, left, above, and below us.
    static const std::pair<int, int> directions[] = {{1, 0}, {-1, 0}, {0, 1}, {0, -1}};
    for (const std::pair<int, int> &direction : directions) {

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
    const int startID = cellId(start);
    int currID = cellId(goal);

    // Include the goal itself, even if the start and goal are the same cell.
    path.clear();
    path.push_back(currID);

    // Each parent tells us which cell we came from along the best route.
    while (currID != startID) {
        currID = ancestors[currID];
        path.push_back(currID);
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
    reading.startPosXY = searchStartXY;
    reading.startCellXY = searchStartCell;
    reading.goalPosXY = searchGoalXY;
    reading.goalCellXY = searchGoalCell;
    return reading;
}

// Convert raw Vive coordinates to grid cells.
std::pair<int, int> viveToCell(const std::pair<int, int> &coordinates)
{
    return {
        static_cast<int>(std::floor(float(coordinates.first - NAV_VIVE_ORIGIN_X) / NAV_VIVE_UNITS_PER_CELL)),
        static_cast<int>(std::floor(float(coordinates.second - NAV_VIVE_ORIGIN_Y) / NAV_VIVE_UNITS_PER_CELL))
    };
}

// Get a flattened ID for a 2D cell
static int cellId(const std::pair<int, int> &cell)
{
    return cell.second * NAV_GRID_WIDTH + cell.first;
}

static bool isTraversable(const std::pair<int, int> &cell)
{
    // First, make sure this cell is inside the planning grid.
    if (cell.first < 0 || cell.first >= NAV_GRID_WIDTH ||
        cell.second < 0 || cell.second >= NAV_GRID_HEIGHT) {
        return false;
    }

    // Look up the cell ID directly instead of checking every obstacle.
    // find() does not insert an entry when the cell is clear.
    bool isObstacle = blockedCells.find(cellId(cell)) != blockedCells.end();

    return !isObstacle;
}

// Euclidean grid distance; movement costs must be at least the distance traveled.
static float heuristic(const std::pair<int, int> &cell, const std::pair<int, int> &goal)
{
    const float dx = static_cast<float>(goal.first) - static_cast<float>(cell.first);
    const float dy = static_cast<float>(goal.second) - static_cast<float>(cell.second);
    return std::sqrt(dx * dx + dy * dy);
}
