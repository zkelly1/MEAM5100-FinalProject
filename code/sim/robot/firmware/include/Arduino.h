#pragma once
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <string>
using String = std::string;
using std::isfinite;
constexpr int INPUT=0, OUTPUT=1, LOW=0, HIGH=1, RISING=1;
#define IRAM_ATTR
using portMUX_TYPE = int;
#define portMUX_INITIALIZER_UNLOCKED 0
inline void portENTER_CRITICAL(portMUX_TYPE*) {}
inline void portEXIT_CRITICAL(portMUX_TYPE*) {}
inline void portENTER_CRITICAL_ISR(portMUX_TYPE*) {}
inline void portEXIT_CRITICAL_ISR(portMUX_TYPE*) {}
template<class T> T constrain(T value, T low, T high) { return std::min(high, std::max(low, value)); }
uint32_t millis();
uint32_t micros();
void pinMode(int, int);
void digitalWrite(int, int);
inline int digitalPinToInterrupt(int pin) { return pin; }
void attachInterrupt(int, void (*)(), int);
bool ledcAttachChannel(uint8_t, uint32_t, uint8_t, uint8_t);
bool ledcWrite(uint8_t, uint32_t);
struct SimulatorSerial {
    void begin(int) {}
    void println(const char*);
};
extern SimulatorSerial Serial;
