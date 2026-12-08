#pragma once
#include "Wire.h"
using VL53L0X_Error = int;
constexpr int VL53L0X_ERROR_NONE = 0;
struct VL53L0X_RangingMeasurementData_t {
    uint8_t RangeStatus = 0;
    uint16_t RangeMilliMeter = 76;
};
struct Adafruit_VL53L0X {
    int Status = 0, readError = 0, clearError = 0;
    bool complete = true;
    VL53L0X_RangingMeasurementData_t sample{};
    bool begin(uint8_t, bool, TestWire*) { return true; }
    bool startRangeContinuous(uint32_t) { return true; }
    bool isRangeComplete() { return complete; }
    int getRangingMeasurement(VL53L0X_RangingMeasurementData_t* out) { *out = sample; return readError; }
    int clearInterruptMask() { return clearError; }
};
