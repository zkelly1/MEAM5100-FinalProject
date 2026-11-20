#include <Arduino.h>
#include "../../robot.h"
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
    uint16_t x0 = 0, oldx1 = 0, oldx2 = 0;
    uint16_t y0 = 0, oldy1 = 0, oldy2 = 0;
};

static void readReceiver(Vive510 &vive, ViveHistory &history, ViveReading &reading)
{
    // If the Vive sensor is receiving, use the logic given to us
    // in the demo code
    if (vive.status() == VIVE_RECEIVING) {
        // Shift the previous coordinates back before taking the newest sample.
        history.oldx2 = history.oldx1;
        history.oldy2 = history.oldy1;
        history.oldx1 = history.x0;
        history.oldy1 = history.y0;
        history.x0 = vive.xCoord();
        history.y0 = vive.yCoord();

        reading.x = med3filt(history.x0, history.oldx1, history.oldx2);
        reading.y = med3filt(history.y0, history.oldy1, history.oldy2);
        reading.valid = reading.x >= VIVE_MIN_COORD && reading.x <= VIVE_MAX_COORD &&
                        reading.y >= VIVE_MIN_COORD && reading.y <= VIVE_MAX_COORD;

        // In the example, only out-of-range coordinates are set to zero.
        if (!reading.valid) {
            reading.x = 0;
            reading.y = 0;
        }


    } else {
        // The example sets coordinates to zero when not synchronized.
        reading.x = 0;
        reading.y = 0;
        reading.valid = false;

        // Discard history on loss so recalculation doens't use super bad coords
        history = ViveHistory{};

        // Resync just like the example
        vive.sync(5);
    }

    // Save the last time we updated this sensor
    reading.last_update_ms = millis();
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

PositionReading readPosition()
{
    // Let's store the last read time of when we polled the vive
    static uint32_t lastReadTime = 0;

    // Structs to store previous reading so we can do denoising
    static ViveHistory frontHistory{};
    static ViveHistory backHistory{};

    // This is updated in measurement intervals, 
    // if outside of an interval the most recent reading is returned. 
    static PositionReading reading{};

    // Then, let's get the current time
    const uint32_t currentTime = millis();

    // If the vive sensors are not connected, just return a dummy value
    if (!ROBOT_VIVE_IS_CONNECTED) {
        return reading; 
    }


    // Let's get the current reading
    if (currentTime - lastReadTime >= VIVE_MEASUREMENT_INTERVAL_MS) {

        // Read from the vive sensor on both the front and the back
        readReceiver(viveFront, frontHistory, reading.front);
        readReceiver(viveBack, backHistory, reading.back);

        // Get the heading of the sensor if both positions are valid, otherwise
        // mark it as NAN
        reading.both_positions_valid = reading.front.valid && reading.back.valid;
        if (reading.both_positions_valid) {
            reading.heading = calculate_heading(reading.front, reading.back);
        } else {
            reading.heading = NAN;
        }

        // Save the combined update time after both reads and the heading update.
        reading.last_update_ms = millis();

        // Save the last read time as the current read time
        lastReadTime = currentTime;
    }

    return reading;
}
