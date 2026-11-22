#include <cassert>
#include <iostream>
#include <limits>
#include "../../src/robot/robot.h"

// Exercise both connection settings without changing the robot configuration.
#define ROBOT_WHISKER_IS_CONNECTED TEST_WHISKER_CONNECTED
#include "../../src/robot/src/sensors/whisker/whisker.cpp"

int main()
{
    WhiskerInput input{};
    input.valid = true;
    testAttachSucceeds = false;
    setupWhisker();
    assert(testWriteCalls == 0);
    testMillis = 20;
    assert(!readWhisker().valid);

    testAttachSucceeds = true;
    setupWhisker();
    if (!TEST_WHISKER_CONNECTED) {
        updateWhisker(input);
        testMillis = 40;
        assert(!readWhisker().valid);
        assert(testAttachCalls == 0 && testWriteCalls == 0);
        std::cout << "Disconnected whisker checks passed.\n";
        return 0;
    }

    assert(testPwmPin == 48 && testPwmFrequency == 50);
    assert(testPwmBits == 14 && testPwmChannel == 4);
    assert(testDuty == 1229); // 1500 us of a 20000 us period.
    assert(!readWhisker().valid); // Cached until the next interval.
    testMillis = 40;
    assert(readWhisker().valid && readWhisker().pulseWidthUs == 1500);
    assert(readWhisker().last_update_ms == 20);

    input.angleDegrees = -10;
    updateWhisker(input);
    assert(testDuty == 819);
    assert(input.angleDegrees == -10); // Input stays immutable.
    assert(readWhisker().requestedAngleDegrees == 90);
    testMillis = 60;
    assert(readWhisker().requestedAngleDegrees == 0);

    input.angleDegrees = 200;
    updateWhisker(input);
    assert(testDuty == 1638);
    testMillis = 80;
    assert(readWhisker().requestedAngleDegrees == 180);
    assert(readWhisker().pulseWidthUs == 2000);

    const int writes = testWriteCalls;
    input.valid = false;
    updateWhisker(input);
    input.valid = true;
    input.angleDegrees = std::numeric_limits<float>::quiet_NaN();
    updateWhisker(input);
    input.angleDegrees = std::numeric_limits<float>::infinity();
    updateWhisker(input);
    assert(testWriteCalls == writes);

    input.angleDegrees = 45;
    testWriteSucceeds = false;
    updateWhisker(input);
    testMillis = 100;
    assert(!readWhisker().valid);
    testWriteSucceeds = true;
    updateWhisker(input);
    testMillis = 120;
    assert(readWhisker().valid && readWhisker().pulseWidthUs == 1250);

    testMillis = UINT32_MAX - 10;
    readWhisker();
    input.angleDegrees = 90;
    updateWhisker(input);
    testMillis = 5;
    assert(readWhisker().requestedAngleDegrees == 45);
    testMillis = 9;
    assert(readWhisker().requestedAngleDegrees == 90);
    std::cout << "Whisker PWM, limits, invalid inputs, failures and read intervals passed.\n";
}
