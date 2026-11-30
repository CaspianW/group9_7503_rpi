#pragma once
#include <cstdint>
constexpr int OUTPUT = 1, LOW = 0;
uint32_t millis();
inline void pinMode(uint8_t, int) {}
inline void digitalWrite(uint8_t, int) {}
