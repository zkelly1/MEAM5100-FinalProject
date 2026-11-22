#include <Arduino.h>
#include "robot.h"
#include "src/sensors/web_and_wifi/webserver.h"

#include "src/states/manual_control.h"
#include "src/states/autonomous_navigate.h"
#include "src/states/autonomous_wall_follow.h"
#include "src/states/autonomous_goal.h"
#include "src/states/autonomous_find_beacon.h"
#include "src/states/autonomous_turn_to_beacon.h"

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
    // This will be global variable for the whole robot, so
    // for instance the motors will just know
    if (stamina.valid) {
        ROBOT_IS_MOBILE = stamina.points != 0;
    }

    // Read the latest web request without changing it during state execution.
    const WebReading webInput = readFromController(position, stamina, beacon, motor);

    // Manually changed state if users desired it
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
            manual_control(webInput, position, stamina, beacon, motor);
            break;
        }

        /* We will accomplish the following with autonomous navigate:
            5. Visit 3 vive locations
        */
        case STATE_AUTONOMOUS_NAVIGATE: {

            autonomous_navigate(webInput, position, stamina, beacon, motor);
            break;
        }

        /* We will accomplish the following with autonomous wall follow:
            6. Complete a full wall following circuit
        */
        case STATE_AUTONOMOUS_WALL_FOLLOW: {
            autonomous_wall_follow(webInput, position, stamina, beacon, motor);
            break;
        }

        /* We will accomplish the following with autonomous goal:
            8. Score in the low goal
            9. Score in the high goal
        */
        case STATE_AUTONOMOUS_GOAL: {
            autonomous_goal(webInput, position, stamina, beacon, motor);
            break;
        }

        /* We will accomplish the following with autonomous find beacon:
            10. Find and read beacon
        */
        case STATE_AUTONOMOUS_FIND_BEACON: {
            autonomous_find_beacon(webInput, position, stamina, beacon, motor);
            break;
        }

        case STATE_AUTONOMOUS_TURN_TO_BEACON: {
            // Turn until we find the beacon, then stop
            // and go back to manual control
            autonomous_turn_to_beacon(webInput, position, stamina, beacon, motor);

            break;
        }

        // TODO: Find cube and score cube, read beacon and score an active goal


        // Default error case
        default: {
            Serial.println("Error: unknown state");
            break;
        }
    }

    // Update the duty cycle and such things on the motors
    // to actually achieve the requested RPM
    updateMotorControl();

}
