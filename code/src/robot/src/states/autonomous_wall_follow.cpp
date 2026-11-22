#include "autonomous_wall_follow.h"
#include "../../robot.h"
#include "../sensors/web_and_wifi/webserver.h"

void autonomous_wall_follow(const WebReading &webInput,
                     const PositionReading &position,
                     const StaminaReading &stamina,
                     const BeaconReading &beacon,
                     const MotorReading &motor,
                     const WhiskerReading &whisker)
{
    // TODO: Complete a wall-following circuit.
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
    Serial.println(STATE_STRS[CURRENT_STATE_IDX]);
}
