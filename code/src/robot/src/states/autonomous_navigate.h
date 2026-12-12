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

// Average the starting point, then send every Nth planned point to the waypoint follower.
constexpr uint32_t NAV_A_STAR_N_SAMPLES_PER_POINT = 10;
constexpr int AUTO_NAV_A_STAR_SMOOTHING_FACTOR = 5;
static_assert(AUTO_NAV_A_STAR_SMOOTHING_FACTOR >= 1, "A waypoint must advance at least one cell");

// Stop and measure again after each drive leg. Distances refer to the axle midpoint.
constexpr uint32_t NAV_NAIVE_N_SAMPLES_PER_POINT = 10;
constexpr float NAV_NAIVE_POSITION_TOLERANCE_MM = 50.0f;
constexpr float NAV_NAIVE_MAX_DRIVE_MM = 300.0f;

// Use the wheel diameter and the distance between the wheels to calculate wheel travel.
constexpr float NAV_WHEEL_DIAMETER_MM = 70.0f;
constexpr float NAV_TRACK_WIDTH_MM = 145.5f;

constexpr float NAV_NAIVE_HEADING_TOLERANCE_DEGREES = 3.0f;
constexpr float NAV_NAIVE_FORWARD_SPEED_RPM = 60.0f;
constexpr float NAV_NAIVE_TURN_SPEED_RPM = 20.0f;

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
    NO_PATH_FOUND,
    COLLECTING_LOCATION_SAMPLES
};

// Keep these names in the same order as NavigationStatus, like the robot states.
constexpr uint8_t NAVIGATION_STATUS_COUNT = 6;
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
    // Physical headings used by steering, distinct from the raw Vive baseline.
    double chassisHeadingDegrees = NAN;
    double targetHeadingDegrees = NAN;
    double headingErrorDegrees = NAN;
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
