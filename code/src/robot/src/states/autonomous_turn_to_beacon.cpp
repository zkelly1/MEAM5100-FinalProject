#include "autonomous_turn_to_beacon.h"
#include "../../robot.h"
#include "../sensors/web_and_wifi/webserver.h"
#include <cmath>

const char *const BEACON_DETECTION_STATUS_STRS[BEACON_DETECTION_STATUS_COUNT] = {
    "FindingBeacon",
    "BeaconFound",
    "NoBeaconFound"
};

// Keep the last valid heading and the signed rotation accumulated during this sweep.
static float previousHeading = UNDEFINED;
static float sweptDegrees = 0.0f;

static BeaconDetectionStatus detectionStatus = BeaconDetectionStatus::FINDING_BEACON;

void resetBeaconSweep()
{
    previousHeading = UNDEFINED;
    sweptDegrees = 0.0f;
    detectionStatus = BeaconDetectionStatus::FINDING_BEACON;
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
    // Start each loop stopped. Only an active sweep with valid tracking requests a turn.
    MotorInput motorInput{};
    motorInput.valid = true;

    // We need both Vive sensors to be valid to get a heading 
    // and to measure progress in our rotation
    // if (position.readingsSynced && position.allReadingsValid && std::isfinite(position.heading)) {

        // Handle the different substates accordingly
        switch (detectionStatus) {
            // If we are finding the beacon, we need to keep sweeping 
            // via a turn and measure how far we've turned in degrees
            case BeaconDetectionStatus::FINDING_BEACON: {
                // Accumulate signed rotation so heading wrap and small reversals
                // do not count as additional sweep distance.
                if (previousHeading != UNDEFINED) {
                    sweptDegrees += std::remainder(position.heading - previousHeading, 360.0f);
                }

                // See if we have found the beacon
                const bool beaconFound = beacon.valid &&
                    (beacon.clamped25Hz == BEACON_25_FREQUENCY_HZ ||
                     beacon.clamped662Hz == BEACON_662_FREQUENCY_HZ);
                
                // If we found the beacon, we can just stop
                if (beaconFound) {
                    detectionStatus = BeaconDetectionStatus::BEACON_FOUND;
                
                // Otherwise, if we spun in a circle and didn't find it, 
                // let's enter the no beacon found status
                //} else if (std::fabs(sweptDegrees) >= 360.0f) {
                //    detectionStatus = BeaconDetectionStatus::NO_BEACON_FOUND;
                
                
                // Otherwise, keep turning until we hopefully find the beacon
                } else {
                    // Keep turning until we see a beacon or finish one revolution.
                    motorInput.leftRpm = BEACON_DETECTION_TURN_SPEED.first;
                    motorInput.rightRpm = BEACON_DETECTION_TURN_SPEED.second;
                }

                break;
            }

            case BeaconDetectionStatus::BEACON_FOUND: {
                break; 
            }

            case BeaconDetectionStatus::NO_BEACON_FOUND: {
                break;
            }
            
            default: {
                break; 
            }
        }

        // Keep the last valid heading for the next sweep measurement.
        previousHeading = position.heading;
    // } else {
        // Do not count a heading change across an interval without usable tracking.
        // previousHeading = UNDEFINED;
    // }

    // Stop the turn if the connected Top Hat reports zero stamina.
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
