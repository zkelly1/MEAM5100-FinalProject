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
    "NoBeaconFound"
};

// We start at -1 here because we will always check
// the current position we are at first before
// going through the waypoints.
static int currentWaypointIdx = -1;
static BeaconSearchStatus detectionStatus = BeaconSearchStatus::Navigating;

void resetBeaconSearch()
{
    currentWaypointIdx = -1;
    detectionStatus = BeaconSearchStatus::Navigating;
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
                     const bool called_as_substate)
{
   
    switch (detectionStatus) {
        // If we are navigating to a waypoint before doing a 360 degree sweep at that point 
        // (we "navigate" to the current starting position too as a hack)
        case BeaconSearchStatus::Navigating: {
            // First, to do anything, we need a valid front position sensor reading
            if (!position.front.valid) {
                return detectionStatus;
            }

            // Otherwise, first let's get the current target way point we
            // want to navigate to to search for the beacon. The first waypoint
            // will always be where we currently are now
            const std::pair<int, int> nextNavPoint = currentWaypointIdx == -1
                ? std::pair<int, int>{position.front.x, position.front.y}
                : AUTONOMOUS_FIND_BEACON_WAYPOINTS[currentWaypointIdx];

            // Let's navigate to that waypoint
            // We make a fake webInput here so we can act as if we were commanded to go to this
            // point
            WebReading navigationCommand;
            navigationCommand.valid = true;
            navigationCommand.goalPosXY = nextNavPoint;
            const NavigationStatus navStatus = autonomous_navigate(
                navigationCommand, position, stamina, beacon, motor, arms, distance, true);

            // If the navigation couldn't find a path to a waypoint, we need to throw an error
            if (navStatus == NavigationStatus::NoPathFound) {
                detectionStatus = BeaconSearchStatus::NoPathFound;
                break;
            
            // If we arrived at the destination, we can do a 360 degree sweep
            } else if (navStatus == NavigationStatus::ArrivedAtDestination) {
                detectionStatus = BeaconSearchStatus::Sweeping;
            
            // Otherwise, we are still navigating
            } else {
                return detectionStatus;
            }
        }

        // Once we arrive at a target destination, 
        // we will 360 degree sweep at that destination
        case BeaconSearchStatus::Sweeping: {
            // Otherwise, we've now arrived at the location
            // let's do a rotation to see if we can find it
            const BeaconDetectionStatus beaconStatus = autonomous_turn_to_beacon(
                webInput, position, stamina, beacon, motor, arms, distance, true);

            // If we found the beacon, we can immediately just stop
            if (beaconStatus == BeaconFound) {
                detectionStatus = BeaconSearchStatus::BeaconFound;
                break; 
            
            // Otherwise, if we didn't find the beacon on this sweep
            } else if (beaconStatus == NoBeaconFound) {
                // If we haven't found the beacon, move to the next waypoint
                // and then rotate there
                ++currentWaypointIdx;

                // If we are out of waypoints, then we did not find the beacon at all, this is a problem
                if (currentWaypointIdx >= static_cast<int>(AUTONOMOUS_FIND_BEACON_WAYPOINTS.size())) {
                    detectionStatus = BeaconSearchStatus::NoBeaconFound;
                    break; 
                
                // Otherwise, simply reset the navigation and we will head 
                // to the next way point
                } else {
                    resetNav();
                    resetBeaconSweep();
                    detectionStatus = BeaconSearchStatus::Navigating;
                }
            }
            break;
        }

        case BeaconSearchStatus::BeaconFound: {
            break; 
        }

        case BeaconSearchStatus::NoPathFound: {
            break; 
        }
    }

    // Preserve the result before resetting this state for its next use.
    const BeaconSearchStatus status = detectionStatus;

    // Handle the terminal states
    if (status == BeaconSearchStatus::BeaconFound ||
        status == BeaconSearchStatus::NoPathFound ||
        status == BeaconSearchStatus::NoBeaconFound) {
        resetBeaconSearch();
        
        if (!called_as_substate) {
            PREVIOUS_STATE = CURRENT_STATE;
            CURRENT_STATE = RobotState::ManualControl; // maybe add an error state here?
        }
    }
    
    return status;
}
