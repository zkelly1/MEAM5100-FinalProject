#include "autonomous_find_beacon.h"
#include "autonomous_turn_to_beacon.h"
#include "autonomous_navigate.h"
#include "../../robot.h"
#include "../sensors/web_and_wifi/webserver.h"

const char *const BEACON_SEARCH_STATUS_STRS[BEACON_SEARCH_STATUS_COUNT] = {
    "Navigating",
    "Sweeping",
    "BeaconFound",
    "NoPathFound",
    "NoBeaconFound",
    "CollectingLocationSamples"
};

// We start at -1 here because we will always check
// the current position we are at first before
// going through the waypoints.
static int currentWaypointIdx = -1;
static VivePoseSamples startingSamples{};
static PositionReading searchStartingPosition{};
static BeaconSearchStatus detectionStatus = BeaconSearchStatus::COLLECTING_LOCATION_SAMPLES;

void resetBeaconSearch()
{
    currentWaypointIdx = -1;
    startingSamples = {};
    searchStartingPosition = {};
    detectionStatus = BeaconSearchStatus::COLLECTING_LOCATION_SAMPLES;
    resetBeaconSweep();
    resetNav();
}

BeaconSearchStatus autonomous_find_beacon(const WebReading &webInput,
                     const PositionReading &position,
                     const StaminaReading &stamina,
                     const BeaconReading &beacon,
                     const MotorReading &motor,
                     const ArmsReading &arms,
                     const DistanceReading &distance,
                     const bool calledAsSubstate)
{
   
    switch (detectionStatus) {
        case BeaconSearchStatus::COLLECTING_LOCATION_SAMPLES: {
            // Hold still while we measure where to start this search.
            MotorInput motorInput{};
            motorInput.valid = true;
            updateMotorRPM(motorInput);

            searchStartingPosition = collectAveragePoseSample(
                position, startingSamples, AUTONOMOUS_FIND_BEACON_N_SAMPLES_PER_POINT);

            // allReadingsValid only becomes true once nValidSamples reaches the requested
            // count and the averaged receiver positions give us a heading.
            if (searchStartingPosition.allReadingsValid) {
                detectionStatus = BeaconSearchStatus::NAVIGATING;
            }
            break;
        }


        // If we are navigating to a waypoint before doing a 360 degree sweep at that point 
        // (we "navigate" to the current starting position too as a hack)
        case BeaconSearchStatus::NAVIGATING: {
            // First, to do anything, we need a valid front position sensor reading
            if (!position.front.valid) {
                return detectionStatus;
            }

            // Otherwise, first let's get the current target way point we
            // want to navigate to to search for the beacon. The first waypoint
            // will always be where we currently are now
            const std::pair<int, int> nextNavPoint = currentWaypointIdx == -1
                ? std::pair<int, int>{searchStartingPosition.front.x, searchStartingPosition.front.y}
                : AUTONOMOUS_FIND_BEACON_WAYPOINTS[currentWaypointIdx];

            // Build a local WebReading so Navigate receives the search waypoint in
            // args["goal"], just as it would for a command from the website.
            WebReading navigationInput;
            navigationInput.args["method"] = "a*";
            navigationInput.args["goal"][0] = nextNavPoint.first;
            navigationInput.args["goal"][1] = nextNavPoint.second;
            navigationInput.valid = !navigationInput.args.overflowed();
            const NavigationStatus navStatus = autonomous_navigate(
                navigationInput, position, stamina, beacon, motor, arms, distance, true);

            // If the navigation couldn't find a path to a waypoint, we need to throw an error
            if (navStatus == NavigationStatus::NO_PATH_FOUND) {
                detectionStatus = BeaconSearchStatus::NO_PATH_FOUND;
                break;
            
            // If we arrived at the destination, we can do a 360 degree sweep
            } else if (navStatus == NavigationStatus::ARRIVED_AT_DESTINATION) {
                detectionStatus = BeaconSearchStatus::SWEEPING;
            
            // Otherwise, we are still navigating
            } else {
                return detectionStatus;
            }
        }

        // Once we arrive at a target destination, 
        // we will 360 degree sweep at that destination
        case BeaconSearchStatus::SWEEPING: {
            // Otherwise, we've now arrived at the location
            // let's do a rotation to see if we can find it
            const BeaconDetectionStatus beaconStatus = autonomous_turn_to_beacon(
                webInput, position, stamina, beacon, motor, arms, distance, true);

            // If we found the beacon, we can immediately just stop
            if (beaconStatus == BeaconDetectionStatus::BEACON_FOUND) {
                detectionStatus = BeaconSearchStatus::BEACON_FOUND;
                break; 
            
            // Otherwise, if we didn't find the beacon on this sweep
            } else if (beaconStatus == BeaconDetectionStatus::NO_BEACON_FOUND) {
                // If we haven't found the beacon, move to the next waypoint
                // and then rotate there
                ++currentWaypointIdx;

                // If we are out of waypoints, then we did not find the beacon at all, this is a problem
                if (currentWaypointIdx >= static_cast<int>(AUTONOMOUS_FIND_BEACON_WAYPOINTS.size())) {
                    detectionStatus = BeaconSearchStatus::NO_BEACON_FOUND;
                    break; 
                
                // Otherwise, simply reset the navigation and we will head 
                // to the next way point
                } else {
                    resetNav();
                    resetBeaconSweep();
                    detectionStatus = BeaconSearchStatus::NAVIGATING;
                }
            }
            break;
        }

        case BeaconSearchStatus::BEACON_FOUND: {
            break; 
        }

        case BeaconSearchStatus::NO_BEACON_FOUND:
        case BeaconSearchStatus::NO_PATH_FOUND: {
            break; 
        }
    }

    // Preserve the result before resetting this state for its next use.
    const BeaconSearchStatus status = detectionStatus;

    // Handle the terminal states
    if (status == BeaconSearchStatus::BEACON_FOUND ||
        status == BeaconSearchStatus::NO_PATH_FOUND ||
        status == BeaconSearchStatus::NO_BEACON_FOUND) {
        resetBeaconSearch();
        
        if (!calledAsSubstate) {
            previousState = currentState;
            currentState = RobotState::MANUAL_CONTROL; // maybe add an error state here?
        }
    }
    
    return status;
}
