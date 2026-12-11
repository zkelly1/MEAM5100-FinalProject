#include "autonomous_turn_to_beacon.h"
#include "../../robot.h"
#include "../sensors/web_and_wifi/webserver.h"
#include <cmath>

static const float RADIANS_TO_DEGREES = 180.0f / 3.14159265358979323846f;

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
static uint32_t rotationStartMs = 0;

// Keep track of the distinct Vive samples collected while the motors are stopped.
static unsigned nValidSamples = 0;
static uint32_t lastFrontUpdateMs = 0;
static uint32_t lastBackUpdateMs = 0;
static float sumHeadingX = 0.0f;
static float sumHeadingY = 0.0f;

static void resetHeadingSamples()
{
    nValidSamples = 0;
    sumHeadingX = 0.0f;
    sumHeadingY = 0.0f;
}

static void collectHeadingSample(const PositionReading &position)
{
    // On entry we can take the first pair immediately. After a sample or a turn,
    // wait until at least one receiver has a new sweep.
    if ((nValidSamples > 0 || previousHeading != UNDEFINED) &&
        lastFrontUpdateMs == position.front.lastUpdateMs &&
        lastBackUpdateMs == position.back.lastUpdateMs) {
        return;
    }

    // Let's save the sweep times so we only count this pair once.
    lastFrontUpdateMs = position.front.lastUpdateMs;
    lastBackUpdateMs = position.back.lastUpdateMs;

    // Add the direction from the back sensor to the front sensor for this sample.
    sumHeadingX += static_cast<float>(position.front.x) - position.back.x;
    sumHeadingY += static_cast<float>(position.front.y) - position.back.y;
    ++nValidSamples;

    // Keep the motors stopped until we have all the samples for this point.
    if (nValidSamples < AUTONOMOUS_TURN_TO_BEACON_N_SAMPLES_PER_POINT) {
        return;
    }

    // If the front and back positions average to the same point, try again.
    if (sumHeadingX == 0.0f && sumHeadingY == 0.0f) {
        resetHeadingSamples();
        return;
    }

    // Averaging the receiver positions first gives us a heading even when
    // the individual readings fall on opposite sides of -180 and 180 degrees.
    const float heading = std::atan2(sumHeadingY, sumHeadingX) * RADIANS_TO_DEGREES;
    if (previousHeading != UNDEFINED) {
        sweptDegrees += std::remainder(heading - previousHeading, 360.0f);
    }
    previousHeading = heading;
}

static BeaconDetectionStatus detectionStatus = BeaconDetectionStatus::COLLECTING_LOCATION_SAMPLES;

void resetBeaconSweep()
{
    resetHeadingSamples();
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
                // Skip this poll and keep the samples we already have at this point.
                if (!position.readingsSynced || !position.allReadingsValid || !std::isfinite(position.heading)) {
                    break;
                }

                collectHeadingSample(position);
                if (nValidSamples < AUTONOMOUS_TURN_TO_BEACON_N_SAMPLES_PER_POINT) {
                    break;
                }

                // If we've swept a full circle and still haven't found the beacon, we're done.
                if (std::fabs(sweptDegrees) >= 360.0f) {
                    detectionStatus = BeaconDetectionStatus::NO_BEACON_FOUND;
                    break;
                }
            }

            // Otherwise, let's turn a little before we check the heading again.
            rotationStartMs = millis();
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
            if (useViveData && millis() - rotationStartMs >= AUTONOMOUS_TURN_TO_BEACON_ROTATION_TIME_MS) {
                resetHeadingSamples();

                // The current pair was read while turning. Wait for a new pair.
                lastFrontUpdateMs = position.front.lastUpdateMs;
                lastBackUpdateMs = position.back.lastUpdateMs;
                detectionStatus = BeaconDetectionStatus::COLLECTING_LOCATION_SAMPLES;
                break;
            }

            // Keep turning for as long as we're in the rotating state.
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
