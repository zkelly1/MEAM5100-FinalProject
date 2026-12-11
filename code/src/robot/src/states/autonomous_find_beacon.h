#pragma once

#include <cstdint>
#include <utility>
#include <vector>

// Average the current position before using it as the first search waypoint.
constexpr uint32_t AUTONOMOUS_FIND_BEACON_N_SAMPLES_PER_POINT = 10;

// Placeholder raw Vive coordinates. Replace with measured clear search locations.
static const std::vector<std::pair<int, int>> AUTONOMOUS_FIND_BEACON_WAYPOINTS = {
    {2000, 2000}, {4000, 4000}, {6000, 6000}
};

enum class BeaconSearchStatus : uint8_t {
    NAVIGATING,
    SWEEPING,
    BEACON_FOUND,
    NO_PATH_FOUND,
    NO_BEACON_FOUND,
    COLLECTING_LOCATION_SAMPLES
};

// Keep these names in the same order as BeaconSearchStatus.
constexpr uint8_t BEACON_SEARCH_STATUS_COUNT = 6;
extern const char *const BEACON_SEARCH_STATUS_STRS[BEACON_SEARCH_STATUS_COUNT];

void resetBeaconSearch();

struct WebReading;
struct PositionReading;
struct StaminaReading;
struct BeaconReading;
struct MotorReading;
struct ArmsReading;
struct DistanceReading;

BeaconSearchStatus autonomous_find_beacon(const WebReading &webInput,
                     const PositionReading &position,
                     const StaminaReading &stamina,
                     const BeaconReading &beacon,
                     const MotorReading &motor,
                     const ArmsReading &arms,
                     const DistanceReading &distance,
                     bool calledAsSubstate = false);
