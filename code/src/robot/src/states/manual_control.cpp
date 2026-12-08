#include "manual_control.h"
#include "../../robot.h"
#include "../sensors/web_and_wifi/webserver.h"

const char *const MANUAL_CONTROL_STATUS_STRS[1] = {"RECEIVING_CONTROL"};
static ManualControlStatus manualControlStatus = ManualControlStatus::RECEIVING_CONTROL;

ManualControlStatus manual_control(const WebReading &webInput,
                     const PositionReading &position,
                     const StaminaReading &stamina,
                     const BeaconReading &beacon,
                     const MotorReading &motor,
                     const ArmsReading &arms,
                     const DistanceReading &distance,
                     const bool calledAsSubstate)
{
    // No new command means keep the previous motor target. The motor watchdog
    // stops it after 750 ms without a fresh command; telemetry GETs do not renew it.
    MotorInput motorInput{};
    ArmsInput armsInput{};

    switch (manualControlStatus) {
        // Hnalde the receiving command state
        case ManualControlStatus::RECEIVING_CONTROL:

            // If we received valid input from the 
            // web, let's control the robot
            if (webInput.valid) {
                motorInput = {webInput.leftRpm, webInput.rightRpm, true};
                armsInput = webInput.arms;
            }
            
            break;
        
        default:
            motorInput.valid = true; // Unknown manual state: explicitly stop.
            break;
    }

    // Stop on zero stamina from the connected Top Hat, even between controller commands.
    if (ROBOT_TOPHAT_IS_CONNECTED && stamina.valid && stamina.points == 0) {
        motorInput.leftRpm = 0.0f;
        motorInput.rightRpm = 0.0f;
        motorInput.valid = true;
    }

    // Update the motor and the arms input
    updateMotorRPM(motorInput);
    updateArms(armsInput);

    return manualControlStatus;
}
