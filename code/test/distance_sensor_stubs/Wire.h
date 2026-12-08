#pragma once
#include <cstdint>
void delay(unsigned long);
struct TestWire {
    int error = 0;
    bool begin(int, int, uint32_t) { return true; }
    void beginTransmission(uint8_t) {}
    int endTransmission() { return error; }
    void write(uint8_t) {}
};
extern TestWire Wire1;
