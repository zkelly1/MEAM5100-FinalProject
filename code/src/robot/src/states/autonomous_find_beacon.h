#pragma once

#include <utility>
#include <vector>

// Placeholder raw Vive coordinates. Replace with measured clear search locations.
static const std::vector<std::pair<int, int>> AUTONOMOUS_FIND_BEACON_WAYPOINTS = {
    {2000, 2000}, {4000, 4000}, {6000, 6000}
};

enum class BeaconSearchStatus {
    Navigating,
    Sweeping,
    BeaconFound,
    NoPathFound,
    NoBeaconFound
};

void resetBeaconSearch();

struct WebReading;
struct PositionReading;
struct StaminaReading;
struct BeaconReading;
struct MotorReading;
struct WhiskerReading;

BeaconSearchStatus autonomous_find_beacon(const WebReading &webInput,
                     const PositionReading &position,
                     const StaminaReading &stamina,
                     const BeaconReading &beacon,
                     const MotorReading &motor,
                     const WhiskerReading &whisker,
                     bool called_as_substate = false);
