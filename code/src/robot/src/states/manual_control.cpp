#include "manual_control.h"
#include "../../robot.h"
#include "../sensors/web_and_wifi/webserver.h"

void manual_control(const WebReading &webInput,
                     const PositionReading &position,
                     const StaminaReading &stamina,
                     const BeaconReading &beacon,
                     const MotorReading &motor,
                     const WhiskerReading &whisker)
{
    // Manual tasks: score cubes, drive the ramp, read a beacon, and tackle the TA bot.
    MotorInput motorInput{};
    motorInput.valid = webInput.valid;
    motorInput.leftRPM = webInput.leftRPM;
    motorInput.rightRPM = webInput.rightRPM;

    // If we have no stamina, stop even if there is no new web input.
    if (stamina.valid && stamina.points == 0) {
        motorInput.leftRPM = 0.0f;
        motorInput.rightRPM = 0.0f;
        motorInput.valid = true;
    }

    updateMotorRPM(motorInput);

    // Send the requested arm angle when we have a new web command.
    WhiskerInput whiskerInput{};
    whiskerInput.angleDegrees = webInput.whiskerAngleDegrees;
    whiskerInput.valid = webInput.valid;
    updateWhisker(whiskerInput);

    Serial.println(STATE_STRS[CURRENT_STATE_IDX]);
}
