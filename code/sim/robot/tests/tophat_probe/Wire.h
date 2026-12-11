#pragma once
#include <cstdio>
#include <cstddef>
#include <cstdint>
uint32_t millis();
struct CaptureBus {
    unsigned address = 0, value = 0;
    void begin(int,int,int) {}
    void beginTransmission(unsigned dest) { address = dest; }
    void write(unsigned byte) { value = byte; }
    int endTransmission() { std::printf("%u,%u,%u\n",millis(),address,value); return 0; }
    int requestFrom(unsigned,size_t count) { return count; }
    int read() { return 100; }
};
inline CaptureBus Wire;
