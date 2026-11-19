#include <Arduino.h>
#include "robot.h"

void setup()
{
    // Begin serial communication
    Serial.begin(115200);

    // Setup all of our peripherals
    setupVive();
    setupTophat();
    setupBeacon();
}

void loop()
{
    // Refresh position, stamina, and beacon frequency before handling the state.
    const PositionReading position = readPosition();
    const StaminaReading stamina = readStamina();
    const BeaconReading beacon = readBeaconFrequency();

    // TODO: Use valid, fresh readings to choose and execute the robot state.
    // Silence unused-variable warnings while the state behavior is still empty.
    (void)position;
    (void)stamina;
    (void)beacon;

    // Run the behavior for the current state.
    switch (STATE_IDX) {
        case STATE_MANUAL_CONTROL: {
            Serial.println(STATE_STRS[STATE_IDX]);
            break;
        }
        case STATE_WALL_FOLLOW: {
            Serial.println(STATE_STRS[STATE_IDX]);
            break;
        }
        case STATE_IMMOBILE: {
            Serial.println(STATE_STRS[STATE_IDX]);
            break;
        }
        default: {
            Serial.println("Error: unknown state");
            break;
        }
    }
}
