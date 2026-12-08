#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_VL53L0X.h>
#include "../../../robot.h"
#include "distance_sensors.h"

// We use two sensors on the second I2C bus, since the Top Hat uses Wire.
static Adafruit_VL53L0X distanceSensors[DISTANCE_SENSOR_COUNT];
static DistanceReading reading{};
static uint32_t lastReadTimeMs = 0;

void setupDistance()
{
    // Only access the hardware when it is connected.
    if (!ROBOT_DISTANCE_IS_CONNECTED) {
        return;
    }

    // Both sensors start at the same address, so keep them off before we 
    // reassign their addresses
    for (uint8_t i = 0; i < DISTANCE_SENSOR_COUNT; ++i) {
        digitalWrite(DISTANCE_XSHUT_PINS[i], LOW);
        pinMode(DISTANCE_XSHUT_PINS[i], OUTPUT);
    }
    delay(10);

    // Start our separate bus without changing the Top Hat's I2C pins.
    if (!Wire1.begin(DISTANCE_SDA_PIN, DISTANCE_SCL_PIN, DISTANCE_I2C_CLOCK_HZ)) {
        return;
    }

    // Then, enable one sensor at a time and give it its own address.
    for (uint8_t i = 0; i < DISTANCE_SENSOR_COUNT; ++i) {
        // Stop driving XSHUT low by making the ESP32 pin an input.
        // The sensor board's pull-up then brings XSHUT high, enabling this sensor.
        // Wait 10 ms for it to start before communicating over I2C.
        pinMode(DISTANCE_XSHUT_PINS[i], INPUT);
        delay(10);

        // Start the sensor and start making measurements
        const bool initialized = distanceSensors[i].begin(DISTANCE_I2C_ADDRESSES[i], false, &Wire1);
        const bool started = initialized &&
            distanceSensors[i].startRangeContinuous(DISTANCE_MEASUREMENT_INTERVAL_MS);

        // If setup failed, keep this sensor off so it cannot conflict with the next one.
        if (!started) {
            digitalWrite(DISTANCE_XSHUT_PINS[i], LOW);
            pinMode(DISTANCE_XSHUT_PINS[i], OUTPUT);
        }
    }

    return; 
}

static void readSensor(Adafruit_VL53L0X &sensor, uint8_t address, TimeOfFlightReading &sensorReading)
{
    // Start with an invalid reading unless we get a new valid measurement.
    sensorReading = TimeOfFlightReading{};
    sensorReading.lastUpdateMs = millis();

    // First, check that this sensor responds at its assigned I2C address.
    // A zero result means communication succeeded, just like with the Top Hat.
    Wire1.beginTransmission(address);
    if (Wire1.endTransmission() != 0) {
        return;
    }

    // If the measurement is still running, let the main loop continue instead of waiting.
    if (!sensor.isRangeComplete() || sensor.Status != VL53L0X_ERROR_NONE) {
        return;
    }

    // Read the distance and acknowledge this measurement so the next one can complete.
    VL53L0X_RangingMeasurementData_t measurement{};
    const VL53L0X_Error readStatus = sensor.getRangingMeasurement(&measurement);
    const VL53L0X_Error clearStatus = sensor.clearInterruptMask();

    // Only use the result if reading and acknowledging it both succeeded.
    if (readStatus == VL53L0X_ERROR_NONE && clearStatus == VL53L0X_ERROR_NONE) {
        // Status 0: a surface was detected at a usable distance.
        if (measurement.RangeStatus == 0) {
            sensorReading.valid = true;
            sensorReading.status = TimeOfFlightStatus::WALL_DETECTED;
            sensorReading.distanceMm = measurement.RangeMilliMeter;
    
        // Status 2: the return signal was too weak. No usable distance.
        // Accept this as "no wall detected," though a wall may still exist.
        } else if (measurement.RangeStatus == 2) {
            sensorReading.valid = true;
            sensorReading.status = TimeOfFlightStatus::NO_WALL_DETECTED;
        }
        
        // Other statuses leave valid false
    }
    sensorReading.lastUpdateMs = millis();
}

DistanceReading readDistance()
{
    // Then, let's get the current time.
    const uint32_t currentTimeMs = millis();

    // This is updated in measurement intervals.
    // Outside of an interval, the most recent reading is returned.
    if (currentTimeMs - lastReadTimeMs >= DISTANCE_MEASUREMENT_INTERVAL_MS) {
        // Only access the hardware when it is connected.
        if (ROBOT_DISTANCE_IS_CONNECTED) {
            // GPIO41 is the lower front sensor. GPIO40's position is still unconfirmed.
            readSensor(distanceSensors[1], DISTANCE_I2C_ADDRESSES[1], reading.frontBottom);
        }

        // The combined reading is valid only if all five sensor readings are valid.
        reading.allReadingsValid = reading.frontBottom.valid && reading.frontTop.valid &&
                                   reading.right.valid && reading.left.valid && reading.cubeBay.valid;
        reading.lastUpdateMs = millis();

        // Advance the interval even when the sensors are disconnected.
        lastReadTimeMs = currentTimeMs;
    }
    return reading;
}
