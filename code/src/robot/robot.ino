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
    if (ROBOT_DISTANCE_IS_CONNECTED) {
        setupDistance();
    }
    if (ROBOT_ARMS_IS_CONNECTED) {
        setupArms();
    }
}

void manuallyChangeState(const WebReading &webInput)
{
    PREVIOUS_STATE = CURRENT_STATE;
    CURRENT_STATE = webInput.requestedStateIdx;

    switch (CURRENT_STATE) {
        // If we are entering an the autonomous beacon finding state, let's clear it
        // to prepare for this search
        case RobotState::AutonomousFindBeacon: {
            resetBeaconSearch();
            break;
        }

        // If we are entering an the autonomous beacon finding state, let's clear it
        // to prepare for this search
        case RobotState::AutonomousTurnToBeacon: {
            resetBeaconSweep();
            break;
        }

        // If we are entering the navigation state, let's clear it to prepare for this
        // search
        case RobotState::AutonomousNavigate: {
            resetNav();
            break;
        }

        // Start wall following with a fresh status, position poll, and turn timer.
        case RobotState::AutonomousWallFollow: {
            resetWallFollow();
            break;
        }

        default: {
            break;
        }
    }

}

void loop()
{
    // Let's get our readings from our sensors before we handle state information
    const PositionReading position = readPosition();
    const DistanceReading distance = readDistance();
    const StaminaReading stamina = readStamina();
    const BeaconReading beacon = readBeaconFrequency();
    const MotorReading motor = readMotor();
    const ArmsReading arms = readArms();
    const NavigatorReading navigator = readNavigator();


    // Read the latest web request without changing it during state execution.
    const WebReading webInput = communicateWithController(position, stamina, beacon, motor, arms, navigator, distance);

    // Manually changed state if users desired it
    if (webInput.valid && CURRENT_STATE != webInput.requestedStateIdx) {
        manuallyChangeState(webInput);
    }

    // TODO: Instead of going back to manual control, let's make it go back
    // to previous state, so we can use other states as substates of others
    // e.g. for find the beacon, turn to face the beacon for a little bit,
    // then move to a different map position, rotate, etc

    // Reset sweep progress on entry, including after an interrupted scan.

    // Run the behavior for the current state.
    // States without a returned status use UNKNOWN instead of the previous status.
    ROBOT_STATUS = "UNKNOWN";
    switch (CURRENT_STATE) {

        /* We will accomplish the following with manual control:
           1. Pick up and score cube
           2. drive up the ramp.
           3. Read beacon (drive to where the beacon is and then automatically read it)
           4. Tackle the TA bot

           // DONE
        */
        case RobotState::ManualControl: {
            manual_control(webInput, position, stamina, beacon, motor, arms, distance);
            break;
        }

        /* We will accomplish the following with autonomous navigate:
            5. Visit 3 vive locations
            // TODO
        */
        case RobotState::AutonomousNavigate: {
            const NavigationStatus status = autonomous_navigate(webInput, position, stamina, beacon, motor, arms, distance);
            ROBOT_STATUS = NAVIGATION_STATUS_STRS[static_cast<uint8_t>(status)];
            break;
        }

        /* We will accomplish the following with autonomous wall follow:
            6. Complete a full wall following circuit
            // TODO
        */
        case RobotState::AutonomousWallFollow: {
            const WallFollowStatus status = autonomous_wall_follow(webInput, position, stamina, beacon, motor, arms, distance);
            ROBOT_STATUS = WALL_FOLLOW_STATUS_STRS[static_cast<uint8_t>(status)];
            break;
        }

        /* We will accomplish the following with autonomous goal:
            8. Score in the low goal
            9. Score in the high goal
            // TODO
        */
        case RobotState::AutonomousGoal: {
            autonomous_goal(webInput, position, stamina, beacon, motor, arms, distance);
            break;
        }

        /* We will accomplish the following with autonomous find beacon:
            10. Find and read beacon
            // TODO
        */
        case RobotState::AutonomousFindBeacon: {
            const BeaconSearchStatus status = autonomous_find_beacon(webInput, position, stamina, beacon, motor, arms, distance);
            ROBOT_STATUS = BEACON_SEARCH_STATUS_STRS[static_cast<uint8_t>(status)];
            break;
        }

        /*  We will accomplish the following with autonomous turn to beacon
            misc. rotate in place 360 degrees until we find beacon
            will do this infinitely unless a beacon is found, maybe something
            to think about / fix

        */
        case RobotState::AutonomousTurnToBeacon: {
            // Turn until we find the beacon, then stop
            // and go back to manual control
            const BeaconDetectionStatus status = autonomous_turn_to_beacon(webInput, position, stamina, beacon, motor, arms, distance);
            ROBOT_STATUS = BEACON_DETECTION_STATUS_STRS[static_cast<uint8_t>(status)];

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
