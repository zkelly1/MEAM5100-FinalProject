#pragma once

// Valid headings are between -180 and 180 degrees.
#define UNDEFINED (-1000.0f)

enum BeaconDetectionStatus {
    NoBeaconFound = -1,
    FindingBeacon = 0,
    BeaconFound = 1
};


struct WebReading;
struct PositionReading;
struct StaminaReading;
struct BeaconReading;
struct MotorReading;
struct WhiskerReading;

BeaconDetectionStatus autonomous_turn_to_beacon(const WebReading &webInput,
                     const PositionReading &position,
                     const StaminaReading &stamina,
                     const BeaconReading &beacon,
                     const MotorReading &motor,
                     const WhiskerReading &whisker,
                     bool called_as_substate = false);


// Helper functions
void resetBeaconSweep();
