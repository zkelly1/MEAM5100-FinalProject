#pragma once

#include <climits>
#include <cstdint>
#include <utility>
#include <vector>
#include "../sensors/vive_detection/vive_detection.h"

// Shared map geometry and obstacle data.
#include "../data/mapInfo.h"

// Planning budget per main-loop iteration, in microseconds.
constexpr uint32_t PER_ITERATION_PLANNING_TIME_US = 1000;

// Move slowly, reducing forward speed as the heading error grows.
constexpr float NAV_FORWARD_SPEED_RPM = 30.0f;
constexpr float NAV_MAX_TURN_SPEED_RPM = 24.0f;
constexpr float NAV_HEADING_KP_RPM_PER_DEGREE = 0.45f;
constexpr float NAV_TURN_IN_PLACE_ANGLE_DEGREES = 45.0f;
constexpr float NAV_WAYPOINT_TOLERANCE_VIVE_UNITS = 20.0f;

// A failed search returns this as the only path entry. Valid cell IDs are nonnegative.
constexpr int NAV_NO_PATH = -INT_MAX;

// Blocked {x, y} grid cells, loaded from data/mapInfo.h in the source file.
// Keep one shared vector so including this header does not copy the map.
extern const std::vector<std::pair<int, int>> BLOCKED_CELLS;

enum class NavigationStatus : uint8_t {
    AUTO_NAV_OFF,
    PLANNING,
    FOLLOWING_PATH,
    ARRIVED_AT_DESTINATION,
    NO_PATH_FOUND
};

// Keep these names in the same order as NavigationStatus, like the robot states.
constexpr uint8_t NAVIGATION_STATUS_COUNT = 5;
extern const char *const NAVIGATION_STATUS_STRS[NAVIGATION_STATUS_COUNT];

struct NavigatorReading {
    NavigationStatus mode = NavigationStatus::AUTO_NAV_OFF;
    const char *modeName = "AutoNAV_OFF";
    // Cell IDs in travel order, or {NAV_NO_PATH} if the search failed.
    std::vector<int> path;
    std::pair<int, int> startPosXy{};
    std::pair<int, int> startCellXy{};
    std::pair<int, int> goalPosXy{};
    std::pair<int, int> goalCellXy{};
};

struct WebReading;
struct PositionReading;
struct StaminaReading;
struct BeaconReading;
struct MotorReading;
struct ArmsReading;
struct DistanceReading;

// State function
NavigationStatus autonomous_navigate(const WebReading &webInput,
                     const PositionReading &position,
                     const StaminaReading &stamina,
                     const BeaconReading &beacon,
                     const MotorReading &motor,
                     const ArmsReading &arms,
                     const DistanceReading &distance,
                     bool calledAsSubstate = false);

// Navigation helpers
void resetNav();
NavigatorReading readNavigator();
std::pair<int, int> viveToCell(const std::pair<int, int> &coordinates);
