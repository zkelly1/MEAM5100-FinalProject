#include "autonomous_navigate.h"
#include "../../robot.h"
#include "../sensors/web_and_wifi/webserver.h"

void autonomous_navigate(const WebReading &webInput,
                     const PositionReading &position,
                     const StaminaReading &stamina,
                     const BeaconReading &beacon,
                     const MotorReading &motor)
{
    // TODO: Visit three Vive locations.
    // Keep the motors stopped until this behavior is implemented.
    MotorInput motorInput{};
    motorInput.valid = true;
    updateMotorRPM(motorInput);
}
