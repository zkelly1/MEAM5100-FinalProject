// Run the actual interrupt decoder with synthetic sync, sweep and lost pulses.
#include "../src/robot/src/sensors/vive_detection/vive510.cpp"
#include <cassert>

static uint32_t clockUs = 0;
static int pinLevel = LOW;
static Vive510 *syncSensor = nullptr;
uint32_t micros() { return clockUs; }
uint32_t millis() { return clockUs / 1000; }
int digitalRead(int) { return pinLevel; }
void pinMode(int, int) {}
void attachInterruptArg(int, void (*)(void *), void *, int) {}
void detachInterrupt(int) {}

static void pulse(Vive510 &sensor, uint32_t start, uint32_t width) {
    pinLevel = HIGH;
    sensor.pulseISR(start);
    pinLevel = LOW;
    sensor.pulseISR(start + width);
}

void yield() {
    clockUs += 1000;
    pulse(*syncSensor, clockUs, 60);
}

static void sync(Vive510 &sensor) {
    syncSensor = &sensor;
    assert(sensor.sync(1) == VIVE_RECEIVING);
}

int main() {
    Vive510 sensor(15);
    sync(sensor);
    uint16_t x, y;
    uint32_t xUs, yUs;
    assert(!sensor.readCoordinates(x, y, xUs, yUs));

    // Preserve the course library's axis convention: J -> Y and K -> X.
    pulse(sensor, 100000, 60);
    pulse(sensor, 104060, 10);
    pulse(sensor, 108333, 80);
    pulse(sensor, 111413, 10);
    assert(sensor.readCoordinates(x, y, xUs, yUs));
    assert(x == 3000 && y == 4000);

    // Slide 49's J0/K0/J1/K1 widths, including circuit broadening. Both data
    // bit values must update the same axis. No global X/Y convention change.
    uint32_t stamp = 200000;
    for (uint32_t width : {66u, 86u, 90u}) {
        pulse(sensor, stamp, width); // Corrected J widths: 63, 83, 87.
        pulse(sensor, stamp + width + 4200, 10);
        sensor.readCoordinates(x, y, xUs, yUs);
        assert(y == 4200 && yUs == stamp + width + 4210);
        stamp += 16666;
    }
    for (uint32_t width : {73u, 76u, 94u, 97u}) {
        pulse(sensor, stamp, width); // Includes old decoder's misclassified 73/94.
        pulse(sensor, stamp + width + 3200, 10);
        sensor.readCoordinates(x, y, xUs, yUs);
        assert(x == 3200 && xUs == stamp + width + 3210);
        stamp += 16666;
    }

    // Longer measured sync widths must not starve a receiver of an axis.
    // Keep the lecture classifier, but allow a following sweep for every class.
    for (uint32_t width : {107u, 118u, 128u, 138u}) {
        pulse(sensor, stamp, width);
        pulse(sensor, stamp + width + 5000, 10);
        sensor.readCoordinates(x, y, xUs, yUs);
        if (width == 107 || width == 128) {
            assert(y == 5000 && yUs == stamp + width + 5010);
        } else {
            assert(x == 5000 && xUs == stamp + width + 5010);
        }
        stamp += 16666;
    }

    // Restore the baseline for the lost-pulse checks below.
    pulse(sensor, 100000, 60);
    pulse(sensor, 104060, 10);
    pulse(sensor, 108333, 80);
    pulse(sensor, 111413, 10);
    sensor.readCoordinates(x, y, xUs, yUs);
    const uint32_t acceptedXUs = xUs;

    // A second sweep without a new sync must not overwrite the first one.
    pulse(sensor, 115413, 10);
    sensor.readCoordinates(x, y, xUs, yUs);
    assert(x == 3000 && xUs == acceptedXUs);

    // Miss both the expected sweep and the next sync. The next axis's sweep
    // must be rejected instead of being recorded under the old K/X label.
    pulse(sensor, 120000, 80);
    pulse(sensor, 132000, 10);
    sensor.readCoordinates(x, y, xUs, yUs);
    assert(x == 3000 && xUs == acceptedXUs);

    // An early glitch must not become the time origin of the real sweep.
    pulse(sensor, 140000, 80);
    pulse(sensor, 140380, 5);
    pulse(sensor, 143580, 10);
    sensor.readCoordinates(x, y, xUs, yUs);
    assert(x == 3500);

    // An invalid long pulse cancels the pending sync.
    pulse(sensor, 150000, 80);
    pulse(sensor, 150500, 200);
    pulse(sensor, 154080, 10);
    sensor.readCoordinates(x, y, xUs, yUs);
    assert(x == 3500);

    // Recover after loss, and keep unsigned timing correct over micros wrap.
    sync(sensor);
    assert(!sensor.readCoordinates(x, y, xUs, yUs));
    const uint32_t start = UINT32_MAX - 1000;
    pulse(sensor, start, 60);
    pulse(sensor, start + 60 + 4000, 10);
    assert(!sensor.readCoordinates(x, y, xUs, yUs));
    pulse(sensor, 7333, 80);
    pulse(sensor, 10413, 10);
    assert(sensor.readCoordinates(x, y, xUs, yUs));
    assert(x == 3000 && y == 4000);
}
