#pragma once

#include <cstdint>

// Valid headings are between -180 and 180 degrees.
#define UNDEFINED (-1000.0f)

enum BeaconDetectionStatus : uint8_t {
    FindingBeacon = 0,
    BeaconFound = 1,
    NoBeaconFound = 2
};

// Keep these names in the same order as BeaconDetectionStatus.
constexpr uint8_t BEACON_DETECTION_STATUS_COUNT = 3;
extern const char *const BEACON_DETECTION_STATUS_STRS[BEACON_DETECTION_STATUS_COUNT];


struct WebReading;
struct PositionReading;
struct StaminaReading;
struct BeaconReading;
struct MotorReading;
struct ArmsReading;
struct DistanceReading;

BeaconDetectionStatus autonomous_turn_to_beacon(const WebReading &webInput,
                     const PositionReading &position,
                     const StaminaReading &stamina,
                     const BeaconReading &beacon,
                     const MotorReading &motor,
                     const ArmsReading &arms,
                     const DistanceReading &distance,
                     bool called_as_substate = false);


// Helper functions
void resetBeaconSweep();
