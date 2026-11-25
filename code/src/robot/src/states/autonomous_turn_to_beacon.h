#pragma once

// Valid headings are between -180 and 180 degrees.
#define UNDEFINED (-1000.0f)

enum BeaconDetectionStatus {
    NO_BEACON_FOUND = -1,
    FINDING_BEACON = 0,
    BEACON_FOUND = 1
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
