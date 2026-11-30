#include "pwm_compat.h"

#include <esp_arduino_version.h>

#if ESP_ARDUINO_VERSION_MAJOR < 3
#error "This project requires Arduino-ESP32 core 3.x or newer."
#endif

bool pwmChannelBegin(
    uint8_t channel,
    uint32_t frequency,
    uint8_t resolutionBits)
{
    (void)channel;
    (void)frequency;
    (void)resolutionBits;
    return true;
}

bool pwmAttachPin(
    uint8_t pin,
    uint8_t channel,
    uint32_t frequency,
    uint8_t resolutionBits)
{
    return ledcAttachChannel(pin, frequency, resolutionBits, channel);
}

bool pwmWritePin(uint8_t pin, uint8_t channel, uint32_t duty)
{
    (void)channel;
    return ledcWrite(pin, duty);
}

void pwmDetachPin(uint8_t pin)
{
    ledcDetach(pin);
    pinMode(pin, OUTPUT);
    digitalWrite(pin, LOW);
}

