#include <cassert>
#include <iostream>
#include "../../src/robot/robot.ino"

static WebReading nextCommand;
static BeaconReading nextBeacon;
static StaminaReading nextStamina;

void setupWiFi() {}
void setupServer() {}
void setupVive() {}
void setupTophat() {}
void setupBeacon() {}
PositionReading readPosition() { return {}; }
StaminaReading readStamina() { return nextStamina; }
BeaconReading readBeaconFrequency() { return nextBeacon; }
WebReading readFromController(const PositionReading &, const StaminaReading &,
                              const BeaconReading &, const MotorReading &,
                              const WhiskerReading &)
{
    const WebReading result = nextCommand;
    nextCommand.valid = false;
    return result;
}

static void expectRPM(float left, float right)
{
    const MotorReading reading = readMotor();
    assert(reading.leftRequestedRPM == left);
    assert(reading.rightRequestedRPM == right);
}

static void request(uint8_t state, float left = 0, float right = 0)
{
    nextCommand.valid = true;
    nextCommand.requestedStateIdx = state;
    nextCommand.leftRPM = left;
    nextCommand.rightRPM = right;
    loop();
}

int main()
{
    setup();
    request(STATE_MANUAL_CONTROL, 12, -8);
    expectRPM(12, -8);
    loop(); // An invalid input must not refresh or replace the manual command.
    expectRPM(12, -8);
    testMillis = 750;
    loop();
    expectRPM(0, 0);

    request(STATE_MANUAL_CONTROL, 100, -100);
    expectRPM(20, -20);
    request(STATE_AUTONOMOUS_TURN_TO_BEACON, 20, 20);
    expectRPM(-10, 10);
    assert(PREVIOUS_STATE_IDX == STATE_MANUAL_CONTROL);
    testMillis += 800;
    loop(); // Autonomous behavior refreshes its own motor input.
    expectRPM(-10, 10);

    nextBeacon.valid = false;
    nextBeacon.clamped_25hz = BEACON_25_FREQUENCY_HZ;
    loop();
    expectRPM(-10, 10); // An invalid sensor reading cannot end the turn.
    nextBeacon.valid = true;
    loop(); // Beacon found without any new POST: stop on this same loop.
    expectRPM(0, 0);
    assert(CURRENT_STATE_IDX == STATE_MANUAL_CONTROL);
    assert(PREVIOUS_STATE_IDX == STATE_AUTONOMOUS_TURN_TO_BEACON);
    loop();
    expectRPM(0, 0);

    nextBeacon.clamped_25hz = -1;
    nextBeacon.clamped_662hz = BEACON_662_FREQUENCY_HZ;
    request(STATE_AUTONOMOUS_TURN_TO_BEACON, 20, 20);
    expectRPM(0, 0); // Incoming RPM cannot overwrite the beacon stop.
    assert(CURRENT_STATE_IDX == STATE_MANUAL_CONTROL);
    assert(nextCommand.leftRPM == 20 && nextCommand.rightRPM == 20);

    const WebReading immutableInput{true, 18, 19, STATE_AUTONOMOUS_TURN_TO_BEACON, 42};
    CURRENT_STATE_IDX = STATE_AUTONOMOUS_TURN_TO_BEACON;
    autonomous_turn_to_beacon(immutableInput, {}, {}, nextBeacon, readMotor(), {});
    expectRPM(0, 0);
    assert(immutableInput.valid && immutableInput.requestedStateIdx == STATE_AUTONOMOUS_TURN_TO_BEACON);
    assert(immutableInput.leftRPM == 18 && immutableInput.rightRPM == 19 && immutableInput.timestamp == 42);

    for (uint8_t state : {STATE_AUTONOMOUS_NAVIGATE, STATE_AUTONOMOUS_WALL_FOLLOW,
                          STATE_AUTONOMOUS_GOAL, STATE_AUTONOMOUS_FIND_BEACON}) {
        request(STATE_MANUAL_CONTROL, 15, 15);
        request(state, 20, 20);
        expectRPM(0, 0);
        assert(CURRENT_STATE_IDX == state);
        assert(PREVIOUS_STATE_IDX == STATE_MANUAL_CONTROL);
    }

    nextStamina.valid = true;
    nextStamina.points = 0;
    testMillis += 50;
    request(STATE_MANUAL_CONTROL, 20, 20);
    expectRPM(0, 0);
    // Stamina depletion must stop a previous manual command without a new POST.
    nextStamina.points = 10;
    request(STATE_MANUAL_CONTROL, 12, 12);
    nextStamina.points = 0;
    loop();
    expectRPM(0, 0);
    nextStamina.points = 10;
    loop();
    expectRPM(0, 0); // Recovery does not replay an old manual command.
    request(STATE_MANUAL_CONTROL, 12, 12);
    expectRPM(12, 12);

    // Every autonomous state also stops on zero stamina.
    nextBeacon.clamped_25hz = -1;
    nextBeacon.clamped_662hz = -1;
    for (uint8_t state : {STATE_AUTONOMOUS_NAVIGATE, STATE_AUTONOMOUS_WALL_FOLLOW,
                          STATE_AUTONOMOUS_GOAL, STATE_AUTONOMOUS_FIND_BEACON,
                          STATE_AUTONOMOUS_TURN_TO_BEACON}) {
        nextStamina.points = 10;
        request(STATE_MANUAL_CONTROL, 15, 15);
        nextStamina.points = 0;
        request(state, 20, 20);
        expectRPM(0, 0);
    }
    nextStamina.points = 10;
    loop();
    expectRPM(-10, 10); // Autonomous behavior can continue when stamina recovers.
    nextStamina.points = 0;
    loop();
    expectRPM(0, 0);

    // Missing readings are not a measured zero stamina value.
    nextStamina.valid = false;
    request(STATE_MANUAL_CONTROL, 7, 8);
    expectRPM(7, 8);
    request(STATE_AUTONOMOUS_TURN_TO_BEACON);
    expectRPM(-10, 10);

    std::cout << "State dispatch, immutable web input, beacon stops, motor limits, watchdog and stamina checks passed.\n";
}
