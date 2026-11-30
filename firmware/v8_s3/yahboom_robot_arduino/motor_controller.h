#pragma once

#include <Arduino.h>

enum MotorRunState : uint8_t {
    MOTOR_STOPPED = 0, MOTOR_STARTUP = 1, MOTOR_CLOSED_LOOP = 2, MOTOR_RESTART = 3
};
struct MotorTelemetry {
    bool valid;
    uint32_t windowMs, endMs, lastPeriodMs;
    float averageMps[4];
};

void motorControllerBegin();
void motorControllerSetTargets(float m1, float m2, float m3, float m4);
void motorControllerStopImmediately();
void motorControllerUpdate();
uint8_t motorControllerFault();
uint8_t motorControllerFaultWheel();
uint8_t motorControllerCalibratedMask();
bool motorControllerReady();
bool motorControllerCalibrating();
bool motorControllerStartCalibration(uint8_t wheel, uint8_t percent = 50);
uint8_t motorControllerLastCalibrationWheel();
uint16_t motorControllerLastCalibrationDuty();
int32_t motorControllerCalibrationForward();
int32_t motorControllerCalibrationReverse();
uint16_t motorControllerDutyLimit(uint8_t wheel);
int16_t motorControllerAppliedDuty(uint8_t wheel);
uint8_t motorControllerRunState(uint8_t wheel);
uint16_t motorControllerRestartCount(uint8_t wheel);
float motorControllerTarget(uint8_t wheel);
// Independent diagnostic windows; no averaging is inserted in PID feedback.
void motorControllerResetTelemetry();
void motorControllerGetTelemetry(MotorTelemetry &result);
bool motorControllerRestoreCalibration(const int8_t signs[4], const uint16_t limits[4]);
void motorControllerClearFault();
float motorControllerSpeed(uint8_t wheel);
int8_t motorControllerEncoderSign(uint8_t wheel);

