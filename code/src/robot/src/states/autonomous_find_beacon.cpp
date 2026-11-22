#include "autonomous_find_beacon.h"
#include "../../robot.h"
#include "../sensors/web_and_wifi/webserver.h"

void autonomous_find_beacon(const WebReading &webInput,
                     const PositionReading &position,
                     const StaminaReading &stamina,
                     const BeaconReading &beacon,
                     const MotorReading &motor)
{
    // TODO: Find and read the beacon.
    // Keep the motors stopped until this behavior is implemented.
    MotorInput motorInput{};
    motorInput.valid = true;
    updateMotorRPM(motorInput);
}
