#pragma once

#include <Arduino.h>

// Arduino-ESP32 3.x pin-based LEDC wrapper.
bool pwmChannelBegin(uint8_t channel, uint32_t frequency, uint8_t resolutionBits);
bool pwmAttachPin(uint8_t pin, uint8_t channel, uint32_t frequency, uint8_t resolutionBits);
bool pwmWritePin(uint8_t pin, uint8_t channel, uint32_t duty);
void pwmDetachPin(uint8_t pin);

