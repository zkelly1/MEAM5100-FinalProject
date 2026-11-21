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

// Handle state transitions,
void transitionState(WebReading &webInput,
                     const PositionReading &position,
                     const StaminaReading &stamina,
                     const BeaconReading &beacon,
                     const MotorReading &motor)
{
    // If the webInput has a different state than we have,
    // we should update the state
    if (webInput.valid && CURRENT_STATE_IDX != webInput.requestedStateIdx) {
        PREVIOUS_STATE_IDX = CURRENT_STATE_IDX;
        CURRENT_STATE_IDX = webInput.requestedStateIdx;
    }

    // If we are currently in autonomous turn to beacon to beacon state
    // this just involves rotating
    if(CURRENT_STATE_IDX == STATE_AUTONOMOUS_TURN_TO_BEACON) {
        bool beaconFound = beacon.valid && (beacon.clamped_25hz == BEACON_25_FREQUENCY_HZ || beacon.clamped_662hz == BEACON_662_FREQUENCY_HZ);


        // If we just found the beacon, we need to
        // enter the manual control state with stopped motors
        if(beaconFound) {

            // If the beacon is found, let's just add a hacky
            // thing where we force a stop regardless of
            // the user input (if it exists or doesn't exist)
            webInput.valid = true;
            webInput.requestedStateIdx = STATE_MANUAL_CONTROL;
            webInput.leftRPM = 0;
            webInput.rightRPM = 0;

            // Swap the states
            PREVIOUS_STATE_IDX = CURRENT_STATE_IDX;
            CURRENT_STATE_IDX = STATE_MANUAL_CONTROL;
        }

        // Otherwise, device executes automatic turning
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

    // Handle any input to the device via the webserver
    // our output to the client.
    // NOTE: We do NOT make this const because we may do some hacky additions
    //       do it to get the behavior that we want
    WebReading webInput = readFromController(position, stamina, beacon, motor);

    // Given the inputs, transition states if necessary
    transitionState(webInput, position, stamina, beacon, motor);

    // Run the behavior for the current state.
    switch (CURRENT_STATE_IDX) {

        /* We will accomplish the following with manual control:
           1. Pick up and score cube
           2. drive up the ramp.
           3. Read beacon (drive to where the beacon is and then automatically read it)
           4. Tackle the TA bot
        */
        case STATE_MANUAL_CONTROL: {
            // Update the motor RPM with the web input
            updateMotorRPM(webInput);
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

        case STATE_AUTONOMOUS_TURN_TO_BEACON: {
            // Let's just make a fake web turn command to force
            // the robot to turn to the left
            WebReading turnCommand{};
            turnCommand.valid = true;
            turnCommand.requestedStateIdx = STATE_AUTONOMOUS_TURN_TO_BEACON;
            turnCommand.leftRPM = 0.0f;
            turnCommand.rightRPM = 10.0f;
            updateMotorRPM(turnCommand);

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
