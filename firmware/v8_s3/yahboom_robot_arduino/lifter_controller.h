#pragma once

#include <Arduino.h>

enum LifterCommand : uint8_t
{
    LIFTER_CMD_HOLD = 0,
    LIFTER_CMD_LOWER = 1,
    LIFTER_CMD_RAISE = 2,
    LIFTER_CMD_CLEAR_FAULT = 3,
};

enum LifterStatus : uint8_t
{
    LIFTER_STATUS_UNKNOWN = 0,
    LIFTER_STATUS_LOWERED_ESTIMATED = 1,
    LIFTER_STATUS_RAISING = 2,
    LIFTER_STATUS_RAISED_ESTIMATED = 3,
    LIFTER_STATUS_LOWERING = 4,
    LIFTER_STATUS_HOLDING = 5,
    LIFTER_STATUS_FAULT = 6,
    LIFTER_STATUS_WAITING_BASE_STOP = 7,
    LIFTER_STATUS_MOVING_TO_ANGLE = 8,
};

enum LifterFault : uint8_t
{
    LIFTER_FAULT_NONE = 0,
    LIFTER_FAULT_INVALID_COMMAND = 1,
    LIFTER_FAULT_INVALID_TRANSITION = 2,
    LIFTER_FAULT_PWM_WRITE = 3,
};

void lifterControllerBegin();
bool lifterControllerCommand(uint8_t command);
bool lifterControllerSetAngle(uint8_t angle);
void lifterControllerEmergencyHold();
void lifterControllerUpdate();
uint8_t lifterControllerGetStatus();
uint8_t lifterControllerGetFault();
float lifterControllerGetAngleDeg();

