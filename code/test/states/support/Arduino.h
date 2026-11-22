#pragma once
#include <cstdint>
#include <cmath>

// Host-only stand-ins. No pins or network devices are accessed by these tests.
inline uint32_t testMillis = 0;
inline unsigned long millis() { return testMillis; }
struct TestSerial { void begin(int) {} void println(const char *) {} };
inline TestSerial Serial;
using portMUX_TYPE = int;
#define portMUX_INITIALIZER_UNLOCKED 0
#define IRAM_ATTR
constexpr int OUTPUT = 1, INPUT = 0, LOW = 0, HIGH = 1, RISING = 1;
inline void pinMode(int, int) {}
inline void digitalWrite(int, int) {}
inline void ledcAttachChannel(int, int, int, int) {}
inline void ledcWrite(int, int) {}
inline int digitalPinToInterrupt(int pin) { return pin; }
inline void attachInterrupt(int, void (*)(), int) {}
inline void portENTER_CRITICAL(portMUX_TYPE *) {}
inline void portEXIT_CRITICAL(portMUX_TYPE *) {}
inline void portENTER_CRITICAL_ISR(portMUX_TYPE *) {}
inline void portEXIT_CRITICAL_ISR(portMUX_TYPE *) {}
