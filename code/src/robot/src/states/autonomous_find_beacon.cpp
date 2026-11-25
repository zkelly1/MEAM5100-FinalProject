#include "autonomous_find_beacon.h"
#include "autonomous_turn_to_beacon.h"
#include "autonomous_navigate.h"
#include "../../robot.h"
#include "../sensors/web_and_wifi/webserver.h"

static uint8_t currentWaypointIdx = 0; 

void resetBeaconSearch()
{
    currentWaypointIdx = 0;
    resetBeaconSweep();
    resetNav(); 
}

void autonomous_find_beacon(const WebReading &webInput,
                     const PositionReading &position,
                     const StaminaReading &stamina,
                     const BeaconReading &beacon,
                     const MotorReading &motor,
                     const WhiskerReading &whisker)
{
    // Rotate through a full sweep. The substate handles motors and stamina.
    const BeaconDetectionStatus status = autonomous_turn_to_beacon(
        webInput, position, stamina, beacon, motor, whisker, true);

    // If we found the beacon, we can immediately just stop
    if (status == BEACON_FOUND) {
        PREVIOUS_STATE_IDX = CURRENT_STATE_IDX;
        CURRENT_STATE_IDX = STATE_MANUAL_CONTROL;
        return;
    }

    // If we haven't found the beacon, move to the next waypoint
    // and then rotate there
    if (status == NO_BEACON_FOUND) {
        
        // If we are out of waypoints, then we did not find the beacon at all, this is a problem
        if(currentWaypointIdx >= AUTONOMOUS_FIND_BEACON_WAYPOINTS.size()) {
            PREVIOUS_STATE_IDX = CURRENT_STATE_IDX;
            CURRENT_STATE_IDX = STATE_MANUAL_CONTROL; // maybe add an error state here?
            
            return; 
        }

        // TODO: navigate to the next waypoint, then resume scanning.
        // Until waypoint travel is implemented, end the search stopped.
        PREVIOUS_STATE_IDX = CURRENT_STATE_IDX;
        CURRENT_STATE_IDX = STATE_MANUAL_CONTROL;
    }   
}
