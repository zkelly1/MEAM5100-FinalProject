#pragma once
#include "../../sim/robot/firmware/include/Arduino.h"
constexpr int CHANGE = 2;
int digitalRead(int);
void attachInterruptArg(int, void (*)(void *), void *, int);
void detachInterrupt(int);
void yield();
