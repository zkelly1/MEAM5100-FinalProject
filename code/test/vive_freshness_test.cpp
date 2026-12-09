// Exercise the real receiver filter with controllable hardware snapshots.
#include "../src/robot/src/sensors/vive_detection/vive_detection.cpp"
#include <cassert>

static uint32_t clockUs = 100000;
static uint32_t sampleXUs = 100000, sampleYUs = 100000;
static uint16_t sampleX = 4000, sampleY = 4500;
uint32_t millis() { return clockUs / 1000; }
uint32_t micros() { return clockUs; }
Vive510::Vive510(int pin) {}
void Vive510::begin() {}
int Vive510::status() { return VIVE_RECEIVING; }
uint32_t Vive510::sync(int) { return VIVE_RECEIVING; }
bool Vive510::readCoordinates(uint16_t &x, uint16_t &y, uint32_t &xUs, uint32_t &yUs) {
    x = sampleX; y = sampleY; xUs = sampleXUs; yUs = sampleYUs;
    return true;
}

int main() {
    Vive510 sensor(15);
    ViveHistory history;
    ViveReading reading;
    assert(readReceiver(sensor, history, reading));
    assert(history.count == 1 && reading.lastUpdateMs == 100);
    for (clockUs = 101000; clockUs < 250000; clockUs += 1000) {
        assert(readReceiver(sensor, history, reading));
        assert(history.count == 1 && reading.lastUpdateMs == 100);
    }
    assert(!readReceiver(sensor, history, reading));
    assert(!reading.valid); // Cached status must not keep an old heading alive.
    sampleXUs = sampleYUs = clockUs;
    assert(readReceiver(sensor, history, reading));
    sampleX = 4100;
    sampleXUs = ++clockUs;
    assert(readReceiver(sensor, history, reading));
    assert(history.count == 1 && reading.x == 4000); // Wait for Y too.
    sampleYUs = ++clockUs;
    assert(readReceiver(sensor, history, reading));
    assert(history.count == 2 && reading.x == 4050);
    // One fresh axis cannot hide the other axis timing out.
    clockUs += 150000;
    sampleXUs = clockUs;
    assert(!readReceiver(sensor, history, reading));
    // Unsigned age remains valid across the micros() clock wrap.
    history = ViveHistory{};
    sampleXUs = sampleYUs = UINT32_MAX - 1000;
    clockUs = 1000;
    assert(readReceiver(sensor, history, reading));
}
