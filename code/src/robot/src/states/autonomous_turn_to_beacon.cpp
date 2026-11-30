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
static BeaconDetectionStatus detectionStatus = FindingBeacon;

void resetBeaconSweep()
{
    previousHeading = UNDEFINED;
    sweptDegrees = 0.0f;
    detectionStatus = FindingBeacon;
}

BeaconDetectionStatus autonomous_turn_to_beacon(const WebReading &webInput,
                     const PositionReading &position,
                     const StaminaReading &stamina,
                     const BeaconReading &beacon,
                     const MotorReading &motor,
                     const ArmsReading &arms,
                     const DistanceReading &distance,
                     const bool called_as_substate)
{
    // Default to stopped while waiting for heading, or after finishing a scan.
    MotorInput motorInput{};
    motorInput.valid = true;

    // First, we need heading measurements before we do any of this, 
    // so just skip if we don't have heading measurements
    if (position.all_readings_valid && std::isfinite(position.heading)) {

        // If we are finding the beacon (e.g. haven't completed a 360 degree turn / not found it yet)
        if (detectionStatus == FindingBeacon) {
            
            
            if (previousHeading != UNDEFINED) {
                // Use the shortest signed change across the -180/180 boundary.
                // Accumulate signed motion so small back-and-forth noise cancels.
                const float delta = std::remainder(position.heading - previousHeading, 360.0f);
                sweptDegrees += delta;
            }
            previousHeading = position.heading;

            // See if we found the beacon
            const bool beaconFound = beacon.valid &&
                (beacon.clamped_25hz == BEACON_25_FREQUENCY_HZ ||
                 beacon.clamped_662hz == BEACON_662_FREQUENCY_HZ);

            // If we found the beacon, simply update our status
            if (beaconFound) {
                detectionStatus = BeaconFound;
            
            // Otherwise, if we have completed a 360 degree rotation, 
            // without finding the beacon before, then update status to no beacon found
            } else if (std::fabs(sweptDegrees) >= 360.0f) {
                detectionStatus = NoBeaconFound;
            
            
            // Otherwise, just keep turning
            } else {
                motorInput.leftRPM = -10.0f;
                motorInput.rightRPM = 10.0f;
            }
        }
    
    
    } else {
        // Do not infer rotation across a tracking gap. Resume measuring from
        // the next valid heading; any unobserved rotation is not counted.
        previousHeading = UNDEFINED;
    }

    
    // Keep the stamina override and motor update common to every path.
    if (stamina.valid && stamina.points == 0) {
        motorInput.leftRPM = 0.0f;
        motorInput.rightRPM = 0.0f;
    }
    updateMotorRPM(motorInput);

    // Get the result before resetBeaconSweep() clears detectionStatus
    // if we are about to end
    const BeaconDetectionStatus status = detectionStatus;

    // If we are finished in this state, reset the variables 
    // used in this state
    if(detectionStatus == BeaconFound || detectionStatus == NoBeaconFound) {
        resetBeaconSweep(); 

        // If we are finished in this state and we are 
        // not called as a substate, then we can 
        // just switch back to manual control
        if(!called_as_substate) {
            PREVIOUS_STATE = CURRENT_STATE;
            CURRENT_STATE = RobotState::ManualControl;
        }
    }

    // Otherwise, we are still in the FindingBeacon status

    return status;
}
