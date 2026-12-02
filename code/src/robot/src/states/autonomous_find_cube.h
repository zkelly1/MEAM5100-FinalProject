#pragma once

#include <cstdint>

enum class CubeSearchStatus : uint8_t {
    SEARCHING,
    FOUND
};

// Keep these names in the same order as CubeSearchStatus.
constexpr uint8_t CUBE_SEARCH_STATUS_COUNT = 2;
extern const char *const CUBE_SEARCH_STATUS_STRS[CUBE_SEARCH_STATUS_COUNT];

struct WebReading;
struct PositionReading;
struct StaminaReading;
struct BeaconReading;
struct MotorReading;
struct ArmsReading;
struct DistanceReading;

void resetCubeSearch();

CubeSearchStatus autonomous_find_cube(const WebReading &webInput,
                     const PositionReading &position,
                     const StaminaReading &stamina,
                     const BeaconReading &beacon,
                     const MotorReading &motor,
                     const ArmsReading &arms,
                     const DistanceReading &distance,
                     bool calledAsSubstate = false);
