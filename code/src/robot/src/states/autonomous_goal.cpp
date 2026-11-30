#include "autonomous_goal.h"
#include "../../robot.h"
#include "../sensors/web_and_wifi/webserver.h"

void autonomous_goal(const WebReading &webInput,
                     const PositionReading &position,
                     const StaminaReading &stamina,
                     const BeaconReading &beacon,
                     const MotorReading &motor,
                     const ArmsReading &arms,
                     const DistanceReading &distance,
                     const bool called_as_substate)
{
    
    
    // Approach: 1. Autonomously find cube
    //           2. Auto Navigate to the goal state
    
    
    
    
    
    // TODO: Score cubes in the low and high goals.
    // Keep the motors stopped until this behavior is implemented.
    MotorInput motorInput{};
    motorInput.valid = true;

    // If we have no stamina, stop even if there is no new web input.
    if (stamina.valid && stamina.points == 0) {
        motorInput.leftRPM = 0.0f;
        motorInput.rightRPM = 0.0f;
        motorInput.valid = true;
    }

    updateMotorRPM(motorInput);
}
