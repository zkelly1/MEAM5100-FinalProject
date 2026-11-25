#include "autonomous_turn_to_beacon.h"
#include "../../robot.h"
#include "../sensors/web_and_wifi/webserver.h"

void autonomous_turn_to_beacon(const WebReading &webInput,
                     const PositionReading &position,
                     const StaminaReading &stamina,
                     const BeaconReading &beacon,
                     const MotorReading &motor,
                     const WhiskerReading &whisker)
{
    const bool beaconFound = beacon.valid &&
        (beacon.clamped_25hz == BEACON_25_FREQUENCY_HZ ||
         beacon.clamped_662hz == BEACON_662_FREQUENCY_HZ);
    
    // Motor input here iniitalizes values to 0 (stop)
    MotorInput motorInput{};
    motorInput.valid = true;

    // If we found the beacon, we just stop
    if (beaconFound) {
        PREVIOUS_STATE_IDX = CURRENT_STATE_IDX;
        CURRENT_STATE_IDX = STATE_MANUAL_CONTROL;

    // Otherwise, turn left
    } else {
        motorInput.leftRPM = -10.0f;
        motorInput.rightRPM = 10.0f;
    }

    // If we have no stamina, stop even if there is no new web input.
    if (stamina.valid && stamina.points == 0) {
        motorInput.leftRPM = 0.0f;
        motorInput.rightRPM = 0.0f;
        motorInput.valid = true;
    }

    updateMotorRPM(motorInput);
}
