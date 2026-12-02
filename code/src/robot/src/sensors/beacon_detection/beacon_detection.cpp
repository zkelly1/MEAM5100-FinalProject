#include <Arduino.h>
#include "../../../robot.h"
#include "beacon_detection.h"

static volatile uint32_t beacon662Edges = 0;
static volatile uint32_t beacon25Edges = 0;
static portMUX_TYPE beaconMux = portMUX_INITIALIZER_UNLOCKED;
static uint32_t lastReadTimeMs = 0;

static void IRAM_ATTR countBeacon662Pulse()
{
    portENTER_CRITICAL_ISR(&beaconMux);
    ++beacon662Edges;
    portEXIT_CRITICAL_ISR(&beaconMux);
}

static void IRAM_ATTR countBeacon25Pulse()
{
    portENTER_CRITICAL_ISR(&beaconMux);
    ++beacon25Edges;
    portEXIT_CRITICAL_ISR(&beaconMux);
}

// Keep both inputs' raw measurements and classifications in one reading.
// Each clamped value is its input's target frequency, or -1 when unrecognized.
static void calculateFrequency(BeaconReading &reading, uint32_t edges662, uint32_t edges25,
                               uint32_t elapsedMs)
{

    // Each rising edge is one cycle. Convert cycles per millisecond to Hz using
    // the actual measurement window shared by both counters. The caller waits
    // for the measurement interval, so elapsedMs is always greater than zero.
    reading.raw25Hz = edges25 * 1000.0f / elapsedMs;
    reading.raw662Hz = edges662 * 1000.0f / elapsedMs;

    // Include both tolerance bounds. Classify each input independently so that
    // detecting one beacon does not discard the other input's measurement.
    if (reading.raw25Hz >= BEACON_25_MIN_HZ && reading.raw25Hz <= BEACON_25_MAX_HZ) {
        reading.clamped25Hz = 25.0f;
    } else {
        reading.clamped25Hz = -1.0f;
    }

    if (reading.raw662Hz >= BEACON_662_MIN_HZ && reading.raw662Hz <= BEACON_662_MAX_HZ) {
        reading.clamped662Hz = 662.0f;
    } else {
        reading.clamped662Hz = -1.0f;
    }

}

void setupBeacon()
{
    // Pins are input because they detect frequency
    pinMode(BEACON_662_PIN, INPUT);
    pinMode(BEACON_25_PIN, INPUT);

    // Mutex lock to force the stuff to 0 when
    portENTER_CRITICAL(&beaconMux);
    beacon662Edges = 0;
    beacon25Edges = 0;
    lastReadTimeMs = millis();
    portEXIT_CRITICAL(&beaconMux);

    // Count edges from each of the pins
    attachInterrupt(digitalPinToInterrupt(BEACON_662_PIN), countBeacon662Pulse, RISING);
    attachInterrupt(digitalPinToInterrupt(BEACON_25_PIN), countBeacon25Pulse, RISING);
}

BeaconReading readBeaconFrequency()
{
    // This is updated in measurement intervals.
    // Outside of an interval, the most recent reading is returned.
    static BeaconReading reading{};

    // Then, let's get the current time.
    uint32_t currentTimeMs = millis();


    // Let's get the current reading when the measurement interval has elapsed.
    if (currentTimeMs - lastReadTimeMs >= BEACON_MEASUREMENT_INTERVAL_MS) {
        // Only access the hardware when it is connected.
        if (ROBOT_BEACONSENSOR_IS_CONNECTED) {

            // Enter mutex lock to copy current values to
            // stack and reset them to 0
            portENTER_CRITICAL(&beaconMux);
            currentTimeMs = millis();
            const uint32_t edges662 = beacon662Edges;
            const uint32_t edges25 = beacon25Edges;

            beacon662Edges = 0;
            beacon25Edges = 0;
            portEXIT_CRITICAL(&beaconMux);

            // Use the actual time covered by the counters, since loop delays can
            // make a measurement window longer than the configured interval.
            const uint32_t elapsedMs = currentTimeMs - lastReadTimeMs;

            // One call preserves both raw frequencies and their independent classifications.
            calculateFrequency(reading, edges662, edges25, elapsedMs);
        }

        // Save the time of this read attempt
        reading.lastUpdateMs = millis();

        // Advance the interval even when the sensor is disconnected.
        lastReadTimeMs = currentTimeMs;
    }

    return reading;
}
