#include "autonomous_turn_to_beacon.h"
#include "../../robot.h"
#include "../sensors/web_and_wifi/webserver.h"
#include <cmath>

const char *const BEACON_DETECTION_STATUS_STRS[BEACON_DETECTION_STATUS_COUNT] = {
    "FindingBeacon",
    "BeaconFound",
    "NoBeaconFound"
};

static float previousHeading = UNDEFINED;
static float sweptDegrees = 0.0f;
static BeaconDetectionStatus detectionStatus = BeaconDetectionStatus::FINDING_BEACON;
static MotorInputHistory previousMotorInput{};
static uint32_t lastValidMotorUpdateMs = 0;

void resetBeaconSweep()
{
    previousHeading = UNDEFINED;
    sweptDegrees = 0.0f;
    detectionStatus = BeaconDetectionStatus::FINDING_BEACON;
    previousMotorInput = {};
    lastValidMotorUpdateMs = 0;
}

BeaconDetectionStatus autonomous_turn_to_beacon(const WebReading &webInput,
                     const PositionReading &position,
                     const StaminaReading &stamina,
                     const BeaconReading &beacon,
                     const MotorReading &motor,
                     const ArmsReading &arms,
                     const DistanceReading &distance,
                     const bool calledAsSubstate)
{
    // Default to stopped before the first valid decision, or after a scan.
    MotorInput motorInput{};
    motorInput.valid = true;
    const uint32_t nowMs = millis();

    // A new decision needs valid heading measurements.
    if (position.allReadingsValid && std::isfinite(position.heading)) {

        // If we are finding the beacon (e.g. haven't completed a 360 degree turn / not found it yet)
        if (detectionStatus == BeaconDetectionStatus::FINDING_BEACON) {
            if (previousHeading != UNDEFINED) {
                // Use the shortest signed change across the -180/180 boundary.
                // Accumulate signed motion so small back-and-forth noise cancels.
                const float delta = std::remainder(position.heading - previousHeading, 360.0f);
                sweptDegrees += delta;
            }
            previousHeading = position.heading;

            // See if we found the beacon
            const bool beaconFound = beacon.valid &&
                (beacon.clamped25Hz == BEACON_25_FREQUENCY_HZ ||
                 beacon.clamped662Hz == BEACON_662_FREQUENCY_HZ);

            // If we found the beacon, simply update our status
            if (beaconFound) {
                detectionStatus = BeaconDetectionStatus::BEACON_FOUND;
            
            // Otherwise, if we have completed a 360 degree rotation, 
            // without finding the beacon before, then update status to no beacon found
            } else if (std::fabs(sweptDegrees) >= 360.0f) {
                detectionStatus = BeaconDetectionStatus::NO_BEACON_FOUND;
            
            
            // Otherwise, just keep turning
            } else {
                motorInput.leftRpm = BEACON_DETECTION_TURN_SPEED.first;
                motorInput.rightRpm = BEACON_DETECTION_TURN_SPEED.second;
            }
        }

        // Cache the sensor-based decision so that if we lose readings 
        // for a brief time we don't abruptly stop. 
        previousMotorInput.calculated = motorInput;
        lastValidMotorUpdateMs = nowMs;

    } else {
        // If we've elapsed the timeout period of just using the cached reading, 
        // let's just stop everything and wait until we have sensors again 
        if (nowMs - lastValidMotorUpdateMs > MOTOR_COMMAND_TIMEOUT_MS) {
            motorInput = {0.0f, 0.0f, true};
        } else {
            motorInput = previousMotorInput.calculated;
        }
        
        // Do not infer rotation across a tracking gap. Resume measuring from
        // the next valid heading; any unobserved rotation is not counted.
        previousHeading = UNDEFINED;
    }

    
    // Keep the stamina override and motor update common to every path.
    if (stamina.valid && stamina.points == 0) {
        motorInput.leftRpm = 0.0f;
        motorInput.rightRpm = 0.0f;
    }
    updateMotorRPM(motorInput);
    previousMotorInput.sent = motorInput;

    // Get the result before resetBeaconSweep() clears detectionStatus
    // if we are about to end
    const BeaconDetectionStatus status = detectionStatus;

    // If we are finished in this state, reset the variables 
    // used in this state
    if(detectionStatus == BeaconDetectionStatus::BEACON_FOUND || detectionStatus == BeaconDetectionStatus::NO_BEACON_FOUND) {
        resetBeaconSweep(); 

        // If we are finished in this state and we are 
        // not called as a substate, then we can 
        // just switch back to manual control
        if(!calledAsSubstate) {
            previousState = currentState;
            currentState = RobotState::MANUAL_CONTROL;
        }
    }

    // Otherwise, we are still in the FindingBeacon status

    return status;
}
