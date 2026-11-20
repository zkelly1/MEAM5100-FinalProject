#include <Arduino.h>
#include "../../robot.h"
#include "beacon_detection.h"

void setupBeacon()
{
    pinMode(BEACON_662_PIN, INPUT);
    pinMode(BEACON_25_PIN, INPUT);
    // TODO: Attach pulse-capture interrupts when we implement detection.
}

BeaconReading readBeaconFrequency()
{
    // Let's store the last read time of when we polled the beacon.
    static uint32_t lastReadTime = 0;

    // This is updated in measurement intervals.
    // Outside of an interval, the most recent reading is returned.
    static BeaconReading reading{};

    // Then, let's get the current time.
    const uint32_t currentTime = millis();

    // If the beacon sensor is not connected, just return a dummy value
    if (!ROBOT_BEACONSENSOR_IS_CONNECTED) {
        return reading; 
    }

    // Let's get the current reading when the measurement interval has elapsed.
    if (currentTime - lastReadTime >= BEACON_MEASUREMENT_INTERVAL_MS) {
        // TODO: Snapshot interrupt timing safely, then calculate the beacon frequency.
        // Update the value and validity here once the read logic is implemented.
        // For now, the cached reading stays invalid.

        // Save the time of this read attempt
        reading.last_update_ms = millis();

        // Save the last read time as the current read time.
        lastReadTime = currentTime;
    }

    return reading;
}
