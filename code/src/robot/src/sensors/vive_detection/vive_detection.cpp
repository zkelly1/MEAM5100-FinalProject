#include <Arduino.h>
#include "../../../robot.h"
#include "vive_detection.h"
#include "vive510.h"

constexpr float RADIANS_TO_DEGREES = 180.0f / 3.14159265358979323846f;

// We use 2 vive sensors, one at the front and one at the back of our robot
static Vive510 viveFront(VIVE_FRONT_PIN);
static Vive510 viveBack(VIVE_BACK_PIN);

// Median-of-three filter from the vive2test example.
static uint16_t med3filt(uint16_t a, uint16_t b, uint16_t c)
{
    if (a <= b && a <= c) {
        return b <= c ? b : c;
    }
    if (b <= a && b <= c) {
        return a <= c ? a : c;
    }
    return a <= b ? a : b;
}

// Set up the vive sensors
void setupVive()
{
    viveFront.begin();
    viveBack.begin();
}

struct ViveHistory {
    uint16_t x0 = 0, oldX1 = 0, oldX2 = 0;
    uint16_t y0 = 0, oldY1 = 0, oldY2 = 0;
};

static void readReceiver(Vive510 &vive, ViveHistory &history, ViveReading &reading)
{
    // If the Vive sensor is receiving, use the logic given to us
    // in the demo code
    if (vive.status() == VIVE_RECEIVING) {
        // Shift the previous coordinates back before taking the newest sample.
        history.oldX2 = history.oldX1;
        history.oldY2 = history.oldY1;
        history.oldX1 = history.x0;
        history.oldY1 = history.y0;
        history.x0 = vive.xCoord();
        history.y0 = vive.yCoord();

        const uint16_t x = med3filt(history.x0, history.oldX1, history.oldX2);
        const uint16_t y = med3filt(history.y0, history.oldY1, history.oldY2);
        if (x >= VIVE_MIN_COORD && x <= VIVE_MAX_COORD &&
            y >= VIVE_MIN_COORD && y <= VIVE_MAX_COORD) {
            reading.x = x;
            reading.y = y;
            reading.valid = true;
            reading.lastUpdateMs = millis();
        }
    } else {
        // Clear filter history on sync loss. The last accepted reading ages separately.
        history = ViveHistory{};

        // Resync just like the example
        vive.sync(5);
    }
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

        // Only access the hardware when it is connected.
        if (ROBOT_VIVE_IS_CONNECTED) {
            // Read from the vive sensor on both the front and the back
            readReceiver(viveFront, frontHistory, reading.front);
            readReceiver(viveBack, backHistory, reading.back);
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
