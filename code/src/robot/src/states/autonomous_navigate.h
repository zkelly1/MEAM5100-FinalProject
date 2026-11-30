#pragma once

#include <climits>
#include <cstdint>
#include <utility>
#include <unordered_map>
#include <vector>
#include "../sensors/vive_detection/vive_detection.h"

// Placeholder grid dimensions and Vive conversion. Update after measuring the field.
constexpr int NAV_VIVE_ORIGIN_X = VIVE_MIN_COORD;
constexpr int NAV_VIVE_ORIGIN_Y = VIVE_MIN_COORD;
constexpr int NAV_VIVE_UNITS_PER_CELL = 100;
// Include the maximum valid Vive coordinate in the final cell.
constexpr int NAV_GRID_WIDTH = (VIVE_MAX_COORD - VIVE_MIN_COORD) / NAV_VIVE_UNITS_PER_CELL + 1;
constexpr int NAV_GRID_HEIGHT = NAV_GRID_WIDTH;

// Planning budget per main-loop iteration, in microseconds.
constexpr uint32_t perIterationPlanningTimeUS = 1000;

// A failed search returns this as the only path entry. Valid cell IDs are nonnegative.
constexpr int NAV_NO_PATH = -INT_MAX;

// Obstacle keys are cell IDs (y * NAV_GRID_WIDTH + x); each stored entry is blocked.
// Define one shared map in the source file to avoid allocating a copy per include.
extern const std::unordered_map<int, bool> blockedCells;

enum class NavigationStatus : uint8_t {
    AutoNAV_OFF,
    Planning,
    FollowingPath,
    ArrivedAtDestination,
    NoPathFound
};

// Keep these names in the same order as NavigationStatus, like the robot states.
constexpr uint8_t NAVIGATION_STATUS_COUNT = 5;
extern const char *const NAVIGATION_STATUS_STRS[NAVIGATION_STATUS_COUNT];

struct NavigatorReading {
    NavigationStatus mode = NavigationStatus::AutoNAV_OFF;
    const char *modeName = "AutoNAV_OFF";
    // Cell IDs in travel order, or {NAV_NO_PATH} if the search failed.
    std::vector<int> path;
    std::pair<int, int> startPosXY{};
    std::pair<int, int> startCellXY{};
    std::pair<int, int> goalPosXY{};
    std::pair<int, int> goalCellXY{};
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
                     bool called_as_substate = false);

// Navigation helpers
void resetNav();
NavigatorReading readNavigator();
std::pair<int, int> viveToCell(const std::pair<int, int> &coordinates);
