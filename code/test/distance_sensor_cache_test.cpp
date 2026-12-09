// Compile the actual sensor driver against controllable I2C/ranging adapters.
#include "../src/robot/src/sensors/distance_sensors/distance_sensors.cpp"
#include <cassert>

TestWire Wire1;
static uint32_t clockMs = 100;
uint32_t millis() { return clockMs; }
void delay(unsigned long) {}
void digitalWrite(int, int) {}
void pinMode(int, int) {}

int main() {
    Adafruit_VL53L0X sensor;
    TimeOfFlightReading result;
    auto poll = [&] { readSensor(sensor, 0x30, result); };
    sensor.complete = false;
    poll();
    assert(!result.valid); // No invented reading before the first completion.
    sensor.complete = true;
    poll();
    assert(result.valid && result.distanceMm == 76 && result.lastUpdateMs == 100);
    sensor.complete = false;
    for (clockMs = 101; clockMs < 250; ++clockMs) {
        poll();
        assert(result.valid && result.distanceMm == 76 && result.lastUpdateMs == 100);
    }
    poll();
    assert(!result.valid); // Deadline never moves forward on a pending poll.
    sensor.complete = true;
    sensor.sample.RangeMilliMeter = 50;
    poll();
    assert(result.valid && result.distanceMm == 50); // New obstacle replaces cache immediately.
    sensor.complete = false;
    Wire1.error = 1;
    poll();
    assert(!result.valid); // I2C failure is not a pending conversion.
    Wire1.error = 0;
    sensor.complete = true;
    poll();
    sensor.Status = 1;
    poll();
    assert(!result.valid);
    sensor.Status = 0;
    sensor.readError = 1;
    poll();
    assert(!result.valid);
    sensor.readError = 0;
    sensor.clearError = 1;
    poll();
    assert(!result.valid);
    sensor.clearError = 0;
    for (const uint8_t status : {0, 1, 2, 3}) {
        sensor.sample.RangeStatus = status;
        sensor.sample.RangeMilliMeter = DISTANCE_REJECTION_THRESHOLD_MM - 1;
        poll();
        assert(result.valid && result.status == TimeOfFlightStatus::WALL_DETECTED);
        assert(result.distanceMm == DISTANCE_REJECTION_THRESHOLD_MM - 1);
        sensor.sample.RangeMilliMeter = DISTANCE_REJECTION_THRESHOLD_MM;
        poll();
        assert(result.valid && result.status == TimeOfFlightStatus::NO_WALL_DETECTED);
    }
    sensor.sample.RangeStatus = 255;
    poll();
    assert(!result.valid);
    sensor.sample.RangeStatus = 5;
    poll();
    assert(!result.valid);
    sensor.sample.RangeStatus = 4;
    poll();
    assert(result.valid && result.status == TimeOfFlightStatus::NO_WALL_DETECTED);
    clockMs = UINT32_MAX - 49;
    poll();
    sensor.complete = false;
    clockMs = 99;
    poll();
    assert(result.valid);
    clockMs = 100;
    poll();
    assert(!result.valid); // Freshness works across millis() wraparound.
}
