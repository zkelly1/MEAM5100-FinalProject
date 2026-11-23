// Use the same I2C setup, packet write, and stamina read as the robot.
#include "../../src/robot/src/sensors/tophat/tophat.cpp"

// The test controls the timing so we can get a fresh reading every 250 ms.
bool sendTestPackets(uint8_t packets)
{
    return tophat_send(packets);
}

StaminaReading readTestStamina()
{
    const auto response = tophat_receive();
    StaminaReading reading{};
    reading.valid = response.first;
    reading.points = response.second;
    return reading;
}
