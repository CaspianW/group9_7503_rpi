// Production chassis + lift controllers; replace only hardware-facing I/O.
#include <cassert>
#include <cmath>
#include <iostream>
#include "config.h"
#include "chassis_controller.h"
#include "lifter_controller.h"
#include "motor_controller.h"
#include "pwm_compat.h"

uint32_t now_ms = 0;
bool ready = false;
uint8_t motor_fault = 0;
float wheels[4] = {};
uint32_t millis() { return now_ms; }
bool motorControllerReady() { return ready; }
bool motorControllerCalibrating() { return false; }
uint8_t motorControllerFault() { return motor_fault; }
void motorControllerSetTargets(float a, float b, float c, float d) {
    wheels[0]=a; wheels[1]=b; wheels[2]=c; wheels[3]=d;
}
void motorControllerStopImmediately() { motorControllerSetTargets(0,0,0,0); }
bool pwmChannelBegin(uint8_t, uint32_t, uint8_t) { return true; }
bool pwmAttachPin(uint8_t, uint8_t, uint32_t, uint8_t) { return true; }
bool pwmWritePin(uint8_t, uint8_t, uint32_t) { return true; }
void pwmDetachPin(uint8_t) {}
void advance(unsigned ms) {
    for (unsigned i=0; i<ms; i+=10) {
        now_ms+=10;
        lifterControllerUpdate();
        chassisControllerUpdate();
    }
}
void stopped() {
    assert(!chassisControllerIsEnabled());
    for (float w:wheels) assert(w==0);
}
void drive() {
    chassisControllerSetEnabled(true);
    assert(chassisControllerSetCommand(.03f,0,0));
    advance(100);
    for (float w:wheels) assert(w>.029f && w<.031f);
}
int main() {
    chassisControllerBegin(); lifterControllerBegin();
    chassisControllerSetEnabled(true);
    assert(!chassisControllerSetCommand(.03f,0,0));
    stopped();
    ready=true;
    // Finite requests beyond navigation targets pass through without speed
    // clipping. Refresh commands while the acceleration ramp runs.
    for (int axis=0;axis<3;++axis) {
        for (float direction : {-1.f,1.f}) {
            chassisControllerEmergencyStop();
            chassisControllerSetEnabled(true);
            for (int step=0;step<400;++step) {
                assert(chassisControllerSetCommand(axis==0?direction*1.5f:0,
                    axis==1?direction*1.5f:0,axis==2?direction*2:0));
                advance(10);
            }
            const float vx=(wheels[0]+wheels[1]+wheels[2]+wheels[3])/4;
            const float vy=(-wheels[0]+wheels[1]+wheels[2]-wheels[3])/4;
            const float wz=(-wheels[0]-wheels[1]+wheels[2]+wheels[3])/
                (4*(CHASSIS_HALF_LENGTH_M+CHASSIS_HALF_WIDTH_M));
            assert(fabsf(vx-(axis==0?direction*1.5f:0))<.001f);
            assert(fabsf(vy-(axis==1?direction*1.5f:0))<.001f);
            assert(fabsf(wz-(axis==2?direction*2.f:0))<.001f);
            advance(150);stopped();
        }
    }
    drive();
    advance(50); // Exactly 150 ms without a command must disarm.
    stopped();
    chassisControllerSetEnabled(true);
    advance(20);
    for (float w:wheels) assert(w==0); // Re-enabling cannot replay a command.
    drive();
    assert(lifterControllerSetAngle(200));
    stopped();
    advance(1200);
    assert(lifterControllerGetStatus()==LIFTER_STATUS_LOWERED_ESTIMATED);
    assert(!chassisControllerIsSafetyInhibited());
    stopped(); // Settling permits a fresh command, not autonomous restart.
    drive();
    assert(lifterControllerSetAngle(25));
    advance(500);
    assert(chassisControllerIsSafetyInhibited());
    stopped();
    advance(5000);
    assert(lifterControllerGetStatus()==LIFTER_STATUS_RAISED_ESTIMATED);
    drive();
    motor_fault=1; advance(10); stopped(); motor_fault=0;
    chassisControllerSetEnabled(true);
    assert(!chassisControllerSetCommand(NAN,0,0));
    stopped();
    now_ms=UINT32_MAX-80;
    chassisControllerBegin();
    drive(); advance(50); stopped(); // Watchdog across millis() rollover.
    std::cout << "production chassis/lift: 200 drive, 25 drive, watchdog, no replay, faults passed\n";
}
