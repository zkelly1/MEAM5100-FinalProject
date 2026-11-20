#include <Arduino.h>
#include "robot.h"
#include "src/web_and_wifi/webserver.h"

void setup()
{
    // Begin serial communication
    Serial.begin(115200);

    // Begin the WiFi transmission
    // This device is the access point that things connect to
    setupWiFi();
    setupServer();

    // Setup all of our peripherals if they are connected.
    if (ROBOT_MOTOR_IS_CONNECTED) {
        setupMotor();
    }
    if (ROBOT_VIVE_IS_CONNECTED) {
        setupVive();
    }
    if (ROBOT_TOPHAT_IS_CONNECTED) {
        setupTophat();
    }
    if (ROBOT_BEACONSENSOR_IS_CONNECTED) {
        setupBeacon();
    }
}

void loop()
{
    // Let's get some critical information before we handle state information
    const PositionReading position = readPosition();
    const StaminaReading stamina = readStamina();
    const BeaconReading beacon = readBeaconFrequency();
    const MotorReading motor = readMotor();

    // If the stamina reading is valid,
    // we should denote that our robot is not mobile
    // if our points are 0, otherwise it is mobile
    if (stamina.valid) {
        ROBOT_IS_MOBILE = stamina.points != 0;
    }

    // Handle any input to the device via the webserver
    // our output to the client
    const WebReading webInput = readFromController(position, stamina, beacon, motor);

    // If the webInput has a different state than we have, 
    // we should update the state 
    if (webInput.valid && CURRENT_STATE_IDX != webInput.requestedStateIdx) {
        PREVIOUS_STATE_IDX = CURRENT_STATE_IDX; 
        CURRENT_STATE_IDX = webInput.requestedStateIdx;
    }

    // Run the behavior for the current state.
    switch (CURRENT_STATE_IDX) {

        /* We will accomplish the following with manual control:
           1. Pick up and score cube
           2. drive up the ramp.
           3. Read beacon (drive to where the beacon is and then automatically read it)
           4. Tackle the TA bot
        */
        case STATE_MANUAL_CONTROL: {
            updateMotor(webInput);
            Serial.println(STATE_STRS[CURRENT_STATE_IDX]);
            break;
        }

        /* We will accomplish the following with autonomous navigate:
            5. Visit 3 vive locations
        */
        case STATE_AUTONOMOUS_NAVIGATE: {

            break;
        }

        /* We will accomplish the following with autonomous wall follow:
            6. Complete a full wall following circuit
        */
        case STATE_AUTONOMOUS_WALL_FOLLOW: {
            Serial.println(STATE_STRS[CURRENT_STATE_IDX]);
            break;
        }

        /* We will accomplish the following with autonomous low goal
            8. Score in the low goal
            9. Score in the high goal
        */
        case STATE_AUTONOMOUS_GOAL: {
            break;
        }

        /* We will accomplish the following with autonomous low goal
            10. Find and read beacon
        */
        case STATE_AUTONOMOUS_FIND_BEACON: {
            break;
        }

        // TODO: Find cube and score cube, read beacon and score an active goal


        // Default error case
        default: {
            Serial.println("Error: unknown state");
            break;
        }
    }
    
    // Continue control and timeout handling even when no web command arrives.
    updateMotorControl();

}
