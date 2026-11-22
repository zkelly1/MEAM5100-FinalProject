#include "manual_control.h"
#include "../../robot.h"
#include "../sensors/web_and_wifi/webserver.h"

void manual_control(const WebReading &webInput,
                     const PositionReading &position,
                     const StaminaReading &stamina,
                     const BeaconReading &beacon,
                     const MotorReading &motor)
{
    // Manual tasks: score cubes, drive the ramp, read a beacon, and tackle the TA bot.
    MotorInput motorInput{};
    motorInput.valid = webInput.valid;
    motorInput.leftRPM = webInput.leftRPM;
    motorInput.rightRPM = webInput.rightRPM;
    updateMotorRPM(motorInput);
    Serial.println(STATE_STRS[CURRENT_STATE_IDX]);
}
