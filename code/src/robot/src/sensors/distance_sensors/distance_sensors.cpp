#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_VL53L0X.h>
#include "../../../robot.h"
#include "distance_sensors.h"

// We use five sensors on the second I2C bus, since the Top Hat uses Wire.
static Adafruit_VL53L0X distanceSensors[DISTANCE_SENSOR_COUNT];
static DistanceReading reading{};
static uint32_t lastReadTimeMs = 0;

void setupDistance()
{
    // Only access the hardware when it is connected.
    if (!ROBOT_DISTANCE_IS_CONNECTED) {
        return;
    }

    // The sensors start at the same address, so keep switched sensors off before we
    // reassign their addresses
    for (uint8_t i = 0; i < DISTANCE_SENSOR_COUNT; ++i) {
        if (DISTANCE_XSHUT_PINS[i] >= 0) {
            digitalWrite(DISTANCE_XSHUT_PINS[i], LOW);
            pinMode(DISTANCE_XSHUT_PINS[i], OUTPUT);
        }
    }
    delay(10);

    // Start our separate bus without changing the Top Hat's I2C pins.
    if (!Wire1.begin(DISTANCE_SDA_PIN, DISTANCE_SCL_PIN, DISTANCE_I2C_CLOCK_HZ)) {
        return;
    }

    // S4 stays powered across ESP32 resets and can retain its old address.
    // With every switched sensor off, restore it to the default address.
    for (uint8_t address : DISTANCE_I2C_ADDRESSES) {
        Wire1.beginTransmission(address);
        if (Wire1.endTransmission() == 0) {
            Wire1.beginTransmission(address);
            Wire1.write(0x8A); // Select the sensor's register that stores its I2C address.
            Wire1.write(0x29); // Set that register to the default address (0x29).
            // Send both bytes to S4 at its old address; it will then respond at 0x29.
            if (Wire1.endTransmission() != 0) {
                return;
            }
            delay(10);
        }
    }

    // S4 has no XSHUT, so address it first; then enable the others one at a time.
    const uint8_t startOrder[DISTANCE_SENSOR_COUNT] = {3, 0, 1, 2, 4};
    for (uint8_t i : startOrder) {
        // Stop driving XSHUT low by making the ESP32 pin an input.
        // The sensor board's pull-up then brings XSHUT high, enabling this sensor.
        // Wait 10 ms for it to start before communicating over I2C.
        if (DISTANCE_XSHUT_PINS[i] >= 0) {
            pinMode(DISTANCE_XSHUT_PINS[i], INPUT);
            delay(10);
        }

        // Start the sensor and start making measurements
        const bool initialized = distanceSensors[i].begin(DISTANCE_I2C_ADDRESSES[i], false, &Wire1);
        const bool started = initialized &&
            distanceSensors[i].startRangeContinuous(DISTANCE_MEASUREMENT_INTERVAL_MS);

        // If setup failed, keep this sensor off so it cannot conflict with the next one.
        if (!started && DISTANCE_XSHUT_PINS[i] >= 0) {
            digitalWrite(DISTANCE_XSHUT_PINS[i], LOW);
            pinMode(DISTANCE_XSHUT_PINS[i], OUTPUT);
        }
    }

    return; 
}

static void readSensor(Adafruit_VL53L0X &sensor, uint8_t address, TimeOfFlightReading &sensorReading)
{
    const uint32_t nowMs = millis();

    // First check that the sensor responds at its assigned address.
    Wire1.beginTransmission(address);
    if (Wire1.endTransmission() != 0) {
        sensorReading = TimeOfFlightReading{};
        sensorReading.lastUpdateMs = nowMs;
        return;
    }

    const bool measurementComplete = sensor.isRangeComplete();

    // A communication error invalidates the reading immediately.
    if (sensor.Status != VL53L0X_ERROR_NONE) {
        sensorReading = TimeOfFlightReading{};
        sensorReading.lastUpdateMs = nowMs;
        return;

    // Otherwise, if the next measurement is not ready, keep our previous reading.
    } else if (!measurementComplete) {
        // Don't keep using that reading forever if the sensor stops completing.
        if (sensorReading.valid && nowMs - sensorReading.lastUpdateMs >= DISTANCE_READING_MAX_AGE_MS) {
            sensorReading = TimeOfFlightReading{};
            sensorReading.lastUpdateMs = nowMs;
        }
        // Pending polls do not change the previous measurement's timestamp.
        return;

    // Otherwise, replace the previous reading with this completed measurement.
    } else {
        sensorReading = TimeOfFlightReading{};
        sensorReading.lastUpdateMs = nowMs;
    }

    // Read the distance and acknowledge this measurement so the next one can complete.
    VL53L0X_RangingMeasurementData_t measurement{};
    const VL53L0X_Error readStatus = sensor.getRangingMeasurement(&measurement);
    const VL53L0X_Error clearStatus = sensor.clearInterruptMask();

    // Only use the result if reading and acknowledging it both succeeded.
    if (readStatus == VL53L0X_ERROR_NONE && clearStatus == VL53L0X_ERROR_NONE) {
        // A completed result; rejected distances keep the default NO_WALL_DETECTED.
        sensorReading.valid = true;
        
        // VL53L0X range statuses:
        // 0 = valid range; 1 = sigma (distance uncertainty) check failed;
        // 2 = signal-strength check failed; 3 = minimum-range check failed;
        // 4 = phase check failed; 5 = hardware failure; 255 = no update.
        switch (measurement.RangeStatus) {
            // Temporarily let these statuses use the distance cutoff below.
            // case 1: // Sigma (distance uncertainty) failure
            // case 2: // Signal-strength failure
            // case 3: // Minimum-range failure
            case 5: // Hardware failure
            case 255: // No updated result
                sensorReading.valid = false;
                break;
            case 4: { // Phase failure / no usable return
                sensorReading.status = TimeOfFlightStatus::NO_WALL_DETECTED;
                break;
            }

            default: {
                if (measurement.RangeMilliMeter >= DISTANCE_REJECTION_THRESHOLD_MM) {
                    sensorReading.status = TimeOfFlightStatus::NO_WALL_DETECTED;
                    break;
                }

                sensorReading.status = TimeOfFlightStatus::WALL_DETECTED;
                sensorReading.distanceMm = measurement.RangeMilliMeter;
                break;
            }
        }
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
            // S1 through S5: front top, front bottom, right, left, cube bay.
            readSensor(distanceSensors[0], DISTANCE_I2C_ADDRESSES[0], reading.frontTop);
            readSensor(distanceSensors[1], DISTANCE_I2C_ADDRESSES[1], reading.frontBottom);
            readSensor(distanceSensors[2], DISTANCE_I2C_ADDRESSES[2], reading.right);
            readSensor(distanceSensors[3], DISTANCE_I2C_ADDRESSES[3], reading.left);
            readSensor(distanceSensors[4], DISTANCE_I2C_ADDRESSES[4], reading.cubeBay);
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
