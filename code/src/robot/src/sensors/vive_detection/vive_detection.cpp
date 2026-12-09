#include <Arduino.h>
#include <algorithm>
#include "../../../robot.h"
#include "vive_detection.h"
#include "vive510.h"

constexpr float RADIANS_TO_DEGREES = 180.0f / 3.14159265358979323846f;

// We use 2 vive sensors, one at the front and one at the back of our robot
static Vive510 viveFront(VIVE_FRONT_PIN);
static Vive510 viveBack(VIVE_BACK_PIN);

constexpr uint8_t VIVE_FILTER_SIZE = 5;

// Sort a copy so the history retains its insertion order. During startup,
// use only populated entries, averaging the middle two for even counts.
static uint16_t medianCoordinate(const uint16_t *samples, uint8_t count)
{
    uint16_t sorted[VIVE_FILTER_SIZE];
    for (uint8_t i = 0; i < count; ++i) {
        sorted[i] = samples[i];
        for (uint8_t j = i; j > 0 && sorted[j] < sorted[j - 1]; --j) {
            const uint16_t value = sorted[j];
            sorted[j] = sorted[j - 1];
            sorted[j - 1] = value;
        }
    }
    if (count % 2 == 0) {
        return (static_cast<uint32_t>(sorted[count / 2 - 1]) + sorted[count / 2]) / 2;
    }
    return sorted[count / 2];
}

// Set up the vive sensors
void setupVive()
{
    viveFront.begin();
    viveBack.begin();
}

struct ViveHistory {
    uint16_t x[VIVE_FILTER_SIZE] = {};
    uint16_t y[VIVE_FILTER_SIZE] = {};
    uint8_t count = 0;
    uint8_t next = 0;
    uint32_t xSweepUs = 0;
    uint32_t ySweepUs = 0;
};

static bool readReceiver(Vive510 &vive, ViveHistory &history, ViveReading &reading)
{
    // If the Vive sensor is receiving, use the logic given to us
    // in the demo code
    if (vive.status() == VIVE_RECEIVING) {
        uint16_t x, y;
        uint32_t xUs, yUs;
        if (!vive.readCoordinates(x, y, xUs, yUs)) return false;

        // Polling a cached coordinate is not a new measurement. Expire using
        // the older of the X/Y sweeps, even if status still says RECEIVING.
        const uint32_t nowUs = micros();
        const uint32_t ageUs = std::max(nowUs - xUs, nowUs - yUs);
        if (ageUs >= VIVE_READING_TIMEOUT * 1000UL) {
            history = ViveHistory{};
            reading.valid = false;
            return false;
        }

        // Do not fill the median filter with duplicate or half-updated pairs.
        if (history.count && (history.xSweepUs == xUs || history.ySweepUs == yUs))
            return reading.valid;
        history.xSweepUs = xUs;
        history.ySweepUs = yUs;
        // Reject the whole raw pair before it can contaminate either history.
        // Rejected polls leave the last accepted reading to age normally.
        if (x < VIVE_MIN_COORD || x > VIVE_MAX_COORD ||
            y < VIVE_MIN_COORD || y > VIVE_MAX_COORD) return false;

        history.x[history.next] = x;
        history.y[history.next] = y;
        history.next = (history.next + 1) % VIVE_FILTER_SIZE;
        if (history.count < VIVE_FILTER_SIZE) ++history.count;

        reading.x = medianCoordinate(history.x, history.count);
        reading.y = medianCoordinate(history.y, history.count);
        reading.valid = true;
        reading.lastUpdateMs = millis() - ageUs / 1000;
        return true;
    } else {
        // Clear filter history on sync loss. The last accepted reading ages separately.
        history = ViveHistory{};

        // Resync just like the example
        vive.sync(5);
    }
    return false;
}

// Point from the back receiver toward the front receiver to get orientation.
static float calculate_heading(const ViveReading &front, const ViveReading &back)
{
    // Convert before subtracting so negative differences stay signed.
    const float dx = static_cast<float>(front.x) - static_cast<float>(back.x);
    const float dy = static_cast<float>(front.y) - static_cast<float>(back.y);
    if (dx == 0.0f && dy == 0.0f) {
        return NAN;  
    }
    
    // atan2f returns radians, convert to degrees for the returned heading.
    return atan2f(dy, dx) * RADIANS_TO_DEGREES;
}

static bool viveReadingExpired(const ViveReading &reading, uint32_t nowMs)
{
    return nowMs - reading.lastUpdateMs >= VIVE_READING_TIMEOUT;
}

PositionReading readPosition()
{
    // Let's store the last read time of when we polled the vive
    static uint32_t lastReadTimeMs = 0;

    // Structs to store previous reading so we can do denoising
    static ViveHistory frontHistory{};
    static ViveHistory backHistory{};

    // This is updated in measurement intervals, 
    // if outside of an interval the most recent reading is returned. 
    static PositionReading reading{};

    // Then, let's get the current time
    const uint32_t currentTimeMs = millis();

    // Let's get the current reading
    if (currentTimeMs - lastReadTimeMs >= VIVE_MEASUREMENT_INTERVAL_MS) {
        reading.readingsSynced = false;
        // Only access the hardware when it is connected.
        if (ROBOT_VIVE_IS_CONNECTED) {
            // Read from the vive sensor on both the front and the back
            const bool frontAccepted = readReceiver(viveFront, frontHistory, reading.front);
            const bool backAccepted = readReceiver(viveBack, backHistory, reading.back);
            reading.readingsSynced = frontAccepted && backAccepted;
        }

        const uint32_t nowMs = millis();
        for (ViveReading *receiver : {&reading.front, &reading.back}) {
            receiver->valid = receiver->valid && !viveReadingExpired(*receiver, nowMs);
            if (!receiver->valid) {
                receiver->x = 0;
                receiver->y = 0;
            }
        }

        // Get the heading of the sensor if both positions are valid, otherwise
        // mark it as NAN
        reading.allReadingsValid = reading.front.valid && reading.back.valid;
        reading.readingsSynced = reading.readingsSynced && reading.allReadingsValid;
        if (reading.allReadingsValid) {
            reading.heading = calculate_heading(reading.front, reading.back);
        } else {
            reading.heading = NAN;
        }

        // Save the combined update time after both reads and the heading update.
        reading.lastUpdateMs = millis();

        // Advance the interval even when the sensors are disconnected.
        lastReadTimeMs = currentTimeMs;
    }

    return reading;
}
