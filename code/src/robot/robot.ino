#include <Arduino.h>
#include "robot.h"
#include "src/sensors/web_and_wifi/webserver.h"

#include "src/states/manual_control.h"
#include "src/states/stuck.h"
#include "src/states/autonomous_navigate.h"
#include "src/states/autonomous_wall_follow.h"
#include "src/states/autonomous_goal.h"
#include "src/states/autonomous_find_beacon.h"
#include "src/states/autonomous_find_cube.h"
#include "src/states/autonomous_turn_to_beacon.h"
#include "src/states/autonomous_go_to_point.h"
#include "src/states/autonomous_go_to_point_avoid.h"
#include "src/states/autonomous_cube_run.h"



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
    previousState = currentState;
    currentState = webInput.requestedStateIdx;

    // Bring in the servo arms so the robot profile is as small
    // as possible to reduce the chance of hitting things.
    const ArmsInput tuckedArmsInput{
        {SWING_TUCKED, true},
        {SCOOP_TUCKED, true}
    };

    switch (currentState) {
        // If we are entering an the autonomous beacon finding state, let's clear it
        // to prepare for this search
        case RobotState::AUTONOMOUS_FIND_BEACON: {
            updateArms(tuckedArmsInput);
            resetBeaconSearch();
            break;
        }

        // If we are entering an the autonomous beacon finding state, let's clear it
        // to prepare for this search
        case RobotState::AUTONOMOUS_TURN_TO_BEACON: {
            updateArms(tuckedArmsInput);
            resetBeaconSweep();
            break;
        }

        // If we are entering the navigation state, let's clear it to prepare for this
        // search
        case RobotState::AUTONOMOUS_NAVIGATE: {
            updateArms(tuckedArmsInput);
            resetNav();
            break;
        }

        // Start wall following with a fresh status and stuck tracking.
        case RobotState::AUTONOMOUS_WALL_FOLLOW: {
            // Reset also sends the full retract commands before driving.
            updateArms(tuckedArmsInput);
            resetWallFollow();
            break;
        }

        case RobotState::AUTONOMOUS_FIND_CUBE: {
            updateArms(tuckedArmsInput);
            resetCubeSearch();
            break;
        }

        case RobotState::AUTONOMOUS_GOAL: {
            updateArms(tuckedArmsInput);
            resetGoal();
            break;
        }

        case RobotState::STUCK:
            resetStuck();
            break;

        // Start go-to-point fresh; the goal arrives in this same command's args.
        case RobotState::AUTONOMOUS_GO_TO_POINT: {
            updateArms(tuckedArmsInput);
            resetGoToPoint();
            break;
        }

        // Same start for the version that sidesteps around obstacles.
        case RobotState::AUTONOMOUS_GO_TO_POINT_AVOID: {
            updateArms(tuckedArmsInput);
            resetGoToPointAvoid();
            break;
        }

        // Start the find-and-score run from scratch: zero cubes scored.
        case RobotState::AUTONOMOUS_CUBE_RUN: {
            updateArms(tuckedArmsInput);
            resetCubeRun();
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


    // Read the latest request from the controller.
    const WebReading webInput = communicateWithController(position, stamina, beacon, motor, arms, navigator, distance);

    // Manually changed state if users desired it
    if (webInput.valid && currentState != webInput.requestedStateIdx) {
        manuallyChangeState(webInput);
    }

    // Run the behavior for the current state.
    // States without a returned status use UNKNOWN instead of the previous status.
    switch (currentState) {

        /* We will accomplish the following with manual control:
           1. Pick up and score cube
           2. drive up the ramp.
           3. Read beacon (drive to where the beacon is and then automatically read it)
           4. Tackle the TA bot

           // DONE
        */
        case RobotState::MANUAL_CONTROL: {
            const ManualControlStatus status = manual_control(webInput, position, stamina, beacon, motor, arms, distance);
            robotStatus = MANUAL_CONTROL_STATUS_STRS[static_cast<uint8_t>(status)];
            break;
        }

        /* We will accomplish the following with autonomous navigate:
            5. Visit 3 vive locations
            // TODO
        */
        case RobotState::AUTONOMOUS_NAVIGATE: {
            const NavigationStatus status = autonomous_navigate(webInput, position, stamina, beacon, motor, arms, distance);
            robotStatus = NAVIGATION_STATUS_STRS[static_cast<uint8_t>(status)];
            break;
        }

        /* We will accomplish the following with autonomous wall follow:
            6. Complete a full wall following circuit
            // TODO
        */
        case RobotState::AUTONOMOUS_WALL_FOLLOW: {
            const WallFollowStatus status = autonomous_wall_follow(webInput, position, stamina, beacon, motor, arms, distance);
            robotStatus = WALL_FOLLOW_STATUS_STRS[static_cast<uint8_t>(status)];
            break;
        }

        /* We will accomplish the following with autonomous goal:
            8. Score in the low goal
            9. Score in the high goal
            // TODO
        */
        case RobotState::AUTONOMOUS_GOAL: {
            const GoalStatus status = autonomous_goal(webInput, position, stamina, beacon, motor, arms, distance);
            robotStatus = GOAL_STATUS_STRS[static_cast<uint8_t>(status)];
            break;
        }

        /* We will accomplish the following with autonomous find beacon:
            10. Find and read beacon
            // TODO
        */
        case RobotState::AUTONOMOUS_FIND_BEACON: {
            const BeaconSearchStatus status = autonomous_find_beacon(webInput, position, stamina, beacon, motor, arms, distance);
            robotStatus = BEACON_SEARCH_STATUS_STRS[static_cast<uint8_t>(status)];
            break;
        }

        /*  We will accomplish the following with autonomous turn to beacon
            misc. rotate in place 360 degrees until we find beacon
            will do this infinitely unless a beacon is found, maybe something
            to think about / fix

        */
        case RobotState::AUTONOMOUS_TURN_TO_BEACON: {
            // Turn until we find the beacon, then stop
            // and go back to manual control
            const BeaconDetectionStatus status = autonomous_turn_to_beacon(webInput, position, stamina, beacon, motor, arms, distance);
            robotStatus = BEACON_DETECTION_STATUS_STRS[static_cast<uint8_t>(status)];

            break;
        }

        case RobotState::AUTONOMOUS_FIND_CUBE: {
            const CubeSearchStatus status = autonomous_find_cube(webInput, position, stamina, beacon, motor, arms, distance);
            robotStatus = CUBE_SEARCH_STATUS_STRS[static_cast<uint8_t>(status)];
            break;
        }

        case RobotState::STUCK: {
            const StuckStatus status = stuck(webInput, position, stamina, beacon, motor, arms, distance);
            robotStatus = STUCK_STATUS_STRS[static_cast<uint8_t>(status)];
            break;
        }

        // Turn to face a Vive goal, drive straight on the encoders, check with the Vive.
        case RobotState::AUTONOMOUS_GO_TO_POINT: {
            const GoToPointStatus status = autonomous_go_to_point(webInput, position, stamina, beacon, motor, arms, distance);
            robotStatus = GO_TO_POINT_STATUS_STRS[static_cast<uint8_t>(status)];
            break;
        }

        // Go To Point, stepping around anything the front-top distance sensor sees in the way.
        case RobotState::AUTONOMOUS_GO_TO_POINT_AVOID: {
            const GoToPointAvoidStatus status = autonomous_go_to_point_avoid(webInput, position, stamina, beacon, motor, arms, distance);
            robotStatus = GO_TO_POINT_AVOID_STATUS_STRS[static_cast<uint8_t>(status)];
            break;
        }

        /* We will accomplish the following with autonomous cube run:
            11. Find and score a cube, three times
            Mow the middle of the field for a cube, kick it into the far low goal, repeat.
        */
        case RobotState::AUTONOMOUS_CUBE_RUN: {
            autonomous_cube_run(webInput, position, stamina, beacon, motor, arms, distance);
            // The status text carries the score so far, such as "SEARCHING 1/3".
            robotStatus = cubeRunStatusText();
            break;
        }

        // TODO: Score cube, read beacon and score an active goal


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
