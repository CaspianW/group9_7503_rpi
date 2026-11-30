// Execute production lift state-machine code with only clock/PWM/chassis I/O stubbed.
#include <cassert>
#include <cmath>
#include <iostream>
#include "config.h"
#include "lifter_controller.h"
#include "pwm_compat.h"

uint32_t now_ms = 0;
bool inhibited = true, pwm_ok = true;
uint32_t millis() { return now_ms; }
void chassisControllerSetSafetyInhibit(bool value) { inhibited = value; }
bool pwmChannelBegin(uint8_t, uint32_t, uint8_t) { return pwm_ok; }
bool pwmAttachPin(uint8_t, uint8_t, uint32_t, uint8_t) { return pwm_ok; }
bool pwmWritePin(uint8_t, uint8_t, uint32_t) { return pwm_ok; }
void pwmDetachPin(uint8_t) {}

void advance(unsigned ms) {
    for (unsigned i = 0; i < ms; i += 20) {
        now_ms += 20;
        lifterControllerUpdate();
    }
}
void settled(uint8_t angle, uint8_t status) {
    assert(lifterControllerSetAngle(angle));
    assert(inhibited);
    advance(400);
    assert(inhibited); // Base-stop guard must expire first.
    advance(6000);
    assert(!inhibited);
    assert(lifterControllerGetStatus() == status);
    assert(std::fabs(lifterControllerGetAngleDeg() - angle) < .1f);
}
int main() {
    static_assert(LIFTER_RAISED_ANGLE_DEG == 25);
    static_assert(LIFTER_LOWERED_ANGLE_DEG == 200);
    lifterControllerBegin();
    assert(lifterControllerGetStatus() == LIFTER_STATUS_UNKNOWN);
    assert(!lifterControllerSetAngle(251));
    settled(200, LIFTER_STATUS_LOWERED_ESTIMATED);
    settled(25, LIFTER_STATUS_RAISED_ESTIMATED);
    settled(200, LIFTER_STATUS_LOWERED_ESTIMATED);
    settled(100, LIFTER_STATUS_HOLDING);

    assert(lifterControllerSetAngle(25));
    advance(1000);
    assert(inhibited);
    assert(!lifterControllerSetAngle(200));
    lifterControllerEmergencyHold();
    float stopped_angle = lifterControllerGetAngleDeg();
    advance(6000);
    assert(inhibited);
    assert(lifterControllerGetAngleDeg() == stopped_angle);

    pwm_ok = false;
    assert(lifterControllerSetAngle(200));
    advance(1000);
    assert(lifterControllerGetFault() == LIFTER_FAULT_PWM_WRITE);
    assert(inhibited);
    assert(!lifterControllerSetAngle(25));
    lifterControllerEmergencyHold();
    assert(lifterControllerGetFault() == LIFTER_FAULT_PWM_WRITE);

    pwm_ok = true;
    now_ms = UINT32_MAX - 200;
    lifterControllerBegin();
    settled(200, LIFTER_STATUS_LOWERED_ESTIMATED); // millis() rollover.
    std::cout << "production lift: endpoints, interlocks, STOP, PWM fault, timer rollover passed\n";
}
