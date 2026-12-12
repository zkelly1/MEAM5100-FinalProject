#include "autonomous_turn_to_beacon.h"
#include "../sensors/motor/motor.h"
#include "../../robot.h"
#include "../sensors/web_and_wifi/webserver.h"
#include <cmath>

const char *const BEACON_DETECTION_STATUS_STRS[BEACON_DETECTION_STATUS_COUNT] = {
    "CollectingLocationSamples",
    "BeaconFound",
    "NoBeaconFound",
    "Rotating"
};

// Keep the last valid heading and the signed rotation accumulated during this sweep.
static float previousHeading = UNDEFINED;
static float sweptDegrees = 0.0f;
static bool useViveData = false;
static EncoderMove sweepMove{};

// Keep track of the distinct Vive samples collected while the motors are stopped.
static VivePoseSamples headingSamples{};

static BeaconDetectionStatus detectionStatus = BeaconDetectionStatus::COLLECTING_LOCATION_SAMPLES;

void resetBeaconSweep()
{
    headingSamples = {};
    previousHeading = UNDEFINED;
    sweptDegrees = 0.0f;
    useViveData = false;
    detectionStatus = BeaconDetectionStatus::COLLECTING_LOCATION_SAMPLES;
}

BeaconDetectionStatus autonomous_turn_to_beacon(
    const WebReading &webInput,
    const PositionReading &position,
    const StaminaReading &stamina,
    const BeaconReading &beacon,
    const MotorReading &motor,
    const ArmsReading &arms,
    const DistanceReading &distance,
    const bool calledAsSubstate)
{
    // Start each loop stopped. We'll set the motor speeds below if we need to turn.
    MotorInput motorInput{};
    motorInput.valid = true;

    // If we've gotten a new web input, see if the user changed how we're tracking the turn.
    if (webInput.valid) {
        const bool requestedViveData = webInput.args["useViveData"];

        // Start the sweep over if we're switching into or out of Vive tracking.
        if (requestedViveData != useViveData) {
            resetBeaconSweep();
            useViveData = requestedViveData;
        }
    }

    // Let's see if we caught the beacon, regardless of what state we are in.
    const bool beaconFound = beacon.valid &&
        (beacon.clamped25Hz == BEACON_25_FREQUENCY_HZ ||
         beacon.clamped662Hz == BEACON_662_FREQUENCY_HZ);

    switch (detectionStatus) {
        case BeaconDetectionStatus::COLLECTING_LOCATION_SAMPLES: {
            // Check for the beacon before taking another sample.
            if (beaconFound) {
                detectionStatus = BeaconDetectionStatus::BEACON_FOUND;
                break;
            }

            // If we're using the Vive, stay at this point while we collect the samples.
            if (useViveData) {
                const PositionReading average = collectAveragePoseSample(
                    position, headingSamples, AUTONOMOUS_TURN_TO_BEACON_N_SAMPLES_PER_POINT);

                // allReadingsValid only becomes true once nValidSamples reaches the requested
                // count and the averaged receiver positions give us a heading.
                if (!average.allReadingsValid) {
                    break;
                }

                if (previousHeading != UNDEFINED) {
                    sweptDegrees += std::remainder(average.heading - previousHeading, 360.0f);
                }
                previousHeading = average.heading;

                // If we've swept a full circle and still haven't found the beacon, we're done.
                if (std::fabs(sweptDegrees) >= 360.0f) {
                    detectionStatus = BeaconDetectionStatus::NO_BEACON_FOUND;
                    break;
                }
            }

            // Otherwise, let's turn a little before we check the heading again.
            sweepMove = {};
            detectionStatus = BeaconDetectionStatus::ROTATING;
            break;
        }

        case BeaconDetectionStatus::ROTATING: {
            // If we see the beacon mid-turn, stop here.
            if (beaconFound) {
                detectionStatus = BeaconDetectionStatus::BEACON_FOUND;
                break;
            }

            // Stop here and measure the new heading on the next loop.
            if (useViveData && sweepMove.moveWheels(motor, motorInput, BEACON_DETECTION_TURN_SPEED.first,
                                             BEACON_DETECTION_TURN_SPEED.second, BEACON_SWEEP_WHEEL_TURNS, BEACON_SWEEP_WHEEL_TURNS)) {
                headingSamples = {};

                // The current pair was read while turning. Wait for a new pair.
                headingSamples.lastFrontUpdateMs = position.front.lastUpdateMs;
                headingSamples.lastBackUpdateMs = position.back.lastUpdateMs;
                headingSamples.haveTimestamps = true;
                detectionStatus = BeaconDetectionStatus::COLLECTING_LOCATION_SAMPLES;
                break;
            }

            // Keep turning for as long as we're in the rotating state.
            if (useViveData) break; // The encoder segment supplied the wheel commands.
            motorInput.leftRpm = BEACON_DETECTION_TURN_SPEED.first;
            motorInput.rightRpm = BEACON_DETECTION_TURN_SPEED.second;
            break;
        }

        case BeaconDetectionStatus::BEACON_FOUND:
        case BeaconDetectionStatus::NO_BEACON_FOUND:
            break;
    }

    // Finally, if the Top Hat says we're out of stamina, stop both motors.
    if (ROBOT_TOPHAT_IS_CONNECTED && stamina.valid && stamina.points == 0) {
        sweepMove.pause();
        motorInput.leftRpm = 0.0f;
        motorInput.rightRpm = 0.0f;
    }

    updateMotorRPM(motorInput);

    // Save the result for the caller before clearing the sweep for its next use.
    const BeaconDetectionStatus status = detectionStatus;

    if (detectionStatus == BeaconDetectionStatus::BEACON_FOUND ||
        detectionStatus == BeaconDetectionStatus::NO_BEACON_FOUND) {
        resetBeaconSweep();

        // A standalone sweep returns to manual control. A parent state handles
        // the result itself when it calls this sweep as a substate.
        if (!calledAsSubstate) {
            previousState = currentState;
            currentState = RobotState::MANUAL_CONTROL;
        }
    }

    return status;
}
