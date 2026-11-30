#include "lifter_controller.h"

#include <math.h>

#include "chassis_controller.h"
#include "config.h"
#include "pwm_compat.h"

namespace
{
constexpr uint8_t SERVO_LEDC_CHANNEL = 4;

enum StablePosition : uint8_t
{
    STABLE_UNKNOWN,
    STABLE_LOWERED,
    STABLE_RAISED,
};

bool pwmEnabled = false;
float currentAngle = LIFTER_LOWERED_ANGLE_DEG;
float targetAngle = LIFTER_LOWERED_ANGLE_DEG;
LifterStatus status = LIFTER_STATUS_UNKNOWN;
LifterStatus pendingMotionStatus = LIFTER_STATUS_UNKNOWN;
LifterFault fault = LIFTER_FAULT_NONE;
StablePosition stablePosition = STABLE_UNKNOWN;
uint32_t motionAllowedAfterMs = 0;
uint32_t settleStartedMs = 0;
uint32_t lastUpdateMs = 0;

float clampFloat(float value, float minimum, float maximum)
{
    return fminf(fmaxf(value, minimum), maximum);
}

bool deadlineReached(uint32_t now, uint32_t deadline)
{
    return static_cast<int32_t>(now - deadline) >= 0;
}

bool attachServoPwm()
{
    if (pwmEnabled)
    {
        return true;
    }
    if (!pwmChannelBegin(
            SERVO_LEDC_CHANNEL,
            LIFTER_SERVO_FREQUENCY_HZ,
            LIFTER_SERVO_RESOLUTION_BITS))
    {
        return false;
    }
    if (!pwmAttachPin(
            LIFTER_SERVO_GPIO,
            SERVO_LEDC_CHANNEL,
            LIFTER_SERVO_FREQUENCY_HZ,
            LIFTER_SERVO_RESOLUTION_BITS))
    {
        return false;
    }
    pwmEnabled = true;
    return true;
}

bool writeServoAngle(float angleDegrees)
{
    if (!pwmEnabled)
    {
        return false;
    }

    const float angle = clampFloat(angleDegrees, LIFTER_RAISED_ANGLE_DEG, LIFTER_LOWERED_ANGLE_DEG);
    const float pulseUs =
        LIFTER_SERVO_MIN_PULSE_US +
        (angle / 180.0f) *
            (LIFTER_SERVO_MAX_PULSE_US - LIFTER_SERVO_MIN_PULSE_US);
    constexpr float periodUs = 1000000.0f / LIFTER_SERVO_FREQUENCY_HZ;
    constexpr uint32_t maximumDuty =
        (1UL << LIFTER_SERVO_RESOLUTION_BITS) - 1UL;
    const uint32_t duty = static_cast<uint32_t>(lroundf(
        pulseUs * static_cast<float>(maximumDuty) / periodUs));
    return pwmWritePin(LIFTER_SERVO_GPIO, SERVO_LEDC_CHANNEL, duty);
}

void setFault(LifterFault newFault)
{
    fault = newFault;
    status = LIFTER_STATUS_FAULT;
    pendingMotionStatus = LIFTER_STATUS_UNKNOWN;
    stablePosition = STABLE_UNKNOWN;
    targetAngle = currentAngle;
    settleStartedMs = 0;
    chassisControllerSetSafetyInhibit(true);
}

bool movingToAngle()
{
    return status == LIFTER_STATUS_MOVING_TO_ANGLE ||
        (status == LIFTER_STATUS_WAITING_BASE_STOP &&
         pendingMotionStatus == LIFTER_STATUS_MOVING_TO_ANGLE);
}

void startMotion(float angle, LifterStatus motionStatus)
{
    targetAngle = angle;
    motionAllowedAfterMs = millis() + LIFTER_BASE_STOP_GUARD_MS;
    status = LIFTER_STATUS_WAITING_BASE_STOP;
    pendingMotionStatus = motionStatus;
    stablePosition = STABLE_UNKNOWN;
    settleStartedMs = 0;
    chassisControllerSetSafetyInhibit(true);
}

} // namespace

void lifterControllerBegin()
{
    pinMode(LIFTER_SERVO_GPIO, OUTPUT);
    digitalWrite(LIFTER_SERVO_GPIO, LOW);
    pwmEnabled = false;
    currentAngle = LIFTER_LOWERED_ANGLE_DEG;
    targetAngle = currentAngle;
    status = LIFTER_STATUS_UNKNOWN;
    pendingMotionStatus = LIFTER_STATUS_UNKNOWN;
    fault = LIFTER_FAULT_NONE;
    stablePosition = STABLE_UNKNOWN;
    motionAllowedAfterMs = 0;
    settleStartedMs = 0;
    lastUpdateMs = millis();
}

bool lifterControllerCommand(uint8_t commandValue)
{
    if (movingToAngle() &&
        (commandValue == LIFTER_CMD_LOWER || commandValue == LIFTER_CMD_RAISE))
    {
        return false;
    }

    switch (commandValue)
    {
        case LIFTER_CMD_HOLD:
            targetAngle = currentAngle;
            motionAllowedAfterMs = 0;
            settleStartedMs = 0;
            pendingMotionStatus = LIFTER_STATUS_UNKNOWN;
            if (fault != LIFTER_FAULT_NONE)
            {
                status = LIFTER_STATUS_FAULT;
                chassisControllerSetSafetyInhibit(true);
            }
            else if (
                status == LIFTER_STATUS_RAISING ||
                status == LIFTER_STATUS_LOWERING ||
                status == LIFTER_STATUS_MOVING_TO_ANGLE ||
                status == LIFTER_STATUS_WAITING_BASE_STOP)
            {
                status = LIFTER_STATUS_HOLDING;
                stablePosition = STABLE_UNKNOWN;
                chassisControllerSetSafetyInhibit(true);
            }
            else if (stablePosition == STABLE_LOWERED)
            {
                status = LIFTER_STATUS_LOWERED_ESTIMATED;
            }
            else if (stablePosition == STABLE_RAISED)
            {
                status = LIFTER_STATUS_RAISED_ESTIMATED;
            }
            else
            {
                status = pwmEnabled ? LIFTER_STATUS_HOLDING : LIFTER_STATUS_UNKNOWN;
                chassisControllerSetSafetyInhibit(true);
            }
            return true;

        case LIFTER_CMD_LOWER:
            if (fault != LIFTER_FAULT_NONE)
            {
                return false;
            }
            if (
                status == LIFTER_STATUS_RAISING ||
                (status == LIFTER_STATUS_WAITING_BASE_STOP &&
                 pendingMotionStatus == LIFTER_STATUS_RAISING))
            {
                setFault(LIFTER_FAULT_INVALID_TRANSITION);
                return false;
            }
            if (
                status == LIFTER_STATUS_LOWERING ||
                (status == LIFTER_STATUS_WAITING_BASE_STOP &&
                 pendingMotionStatus == LIFTER_STATUS_LOWERING))
            {
                chassisControllerSetSafetyInhibit(true);
                return true;
            }
            if (stablePosition == STABLE_LOWERED)
            {
                status = LIFTER_STATUS_LOWERED_ESTIMATED;
                return true;
            }
            if (!attachServoPwm())
            {
                setFault(LIFTER_FAULT_PWM_WRITE);
                return false;
            }
            if (status == LIFTER_STATUS_UNKNOWN)
            {
                // There is no position sensor. The first LOWER command defines
                // the estimated starting position during commissioning.
                currentAngle = LIFTER_LOWERED_ANGLE_DEG;
            }
            startMotion(LIFTER_LOWERED_ANGLE_DEG, LIFTER_STATUS_LOWERING);
            return true;

        case LIFTER_CMD_RAISE:
            if (fault != LIFTER_FAULT_NONE)
            {
                return false;
            }
            if (
                status == LIFTER_STATUS_RAISING ||
                (status == LIFTER_STATUS_WAITING_BASE_STOP &&
                 pendingMotionStatus == LIFTER_STATUS_RAISING))
            {
                chassisControllerSetSafetyInhibit(true);
                return true;
            }
            if (stablePosition == STABLE_RAISED)
            {
                status = LIFTER_STATUS_RAISED_ESTIMATED;
                return true;
            }
            if (stablePosition != STABLE_LOWERED)
            {
                setFault(LIFTER_FAULT_INVALID_TRANSITION);
                return false;
            }
            startMotion(LIFTER_RAISED_ANGLE_DEG, LIFTER_STATUS_RAISING);
            return true;

        case LIFTER_CMD_CLEAR_FAULT:
            fault = LIFTER_FAULT_NONE;
            targetAngle = currentAngle;
            motionAllowedAfterMs = 0;
            pendingMotionStatus = LIFTER_STATUS_UNKNOWN;
            status = pwmEnabled ? LIFTER_STATUS_HOLDING : LIFTER_STATUS_UNKNOWN;
            stablePosition = STABLE_UNKNOWN;
            settleStartedMs = 0;
            chassisControllerSetSafetyInhibit(true);
            return true;

        default:
            setFault(LIFTER_FAULT_INVALID_COMMAND);
            return false;
    }
}

bool lifterControllerSetAngle(uint8_t angle)
{
    if (angle < LIFTER_RAISED_ANGLE_DEG || angle > LIFTER_LOWERED_ANGLE_DEG ||
        fault != LIFTER_FAULT_NONE ||
        status == LIFTER_STATUS_RAISING || status == LIFTER_STATUS_LOWERING ||
        status == LIFTER_STATUS_MOVING_TO_ANGLE || status == LIFTER_STATUS_WAITING_BASE_STOP)
    {
        return false;
    }
    if (!attachServoPwm())
    {
        setFault(LIFTER_FAULT_PWM_WRITE);
        return false;
    }
    startMotion(angle, LIFTER_STATUS_MOVING_TO_ANGLE);
    return true;
}

void lifterControllerEmergencyHold()
{
    // Preserve a known stable pose; STOP does not unlock an existing fault.
    if (status != LIFTER_STATUS_RAISING && status != LIFTER_STATUS_LOWERING &&
        status != LIFTER_STATUS_MOVING_TO_ANGLE &&
        status != LIFTER_STATUS_WAITING_BASE_STOP) return;
    targetAngle = currentAngle;
    pendingMotionStatus = LIFTER_STATUS_UNKNOWN;
    settleStartedMs = 0;
    stablePosition = STABLE_UNKNOWN;
    status = fault == LIFTER_FAULT_NONE
        ? (pwmEnabled ? LIFTER_STATUS_HOLDING : LIFTER_STATUS_UNKNOWN)
        : LIFTER_STATUS_FAULT;
    chassisControllerSetSafetyInhibit(true);
}

void lifterControllerUpdate()
{
    const uint32_t now = millis();
    if (static_cast<uint32_t>(now - lastUpdateMs) < LIFTER_UPDATE_PERIOD_MS)
    {
        return;
    }

    const float dt = static_cast<float>(now - lastUpdateMs) / 1000.0f;
    lastUpdateMs = now;

    if (
        status == LIFTER_STATUS_WAITING_BASE_STOP &&
        deadlineReached(now, motionAllowedAfterMs))
    {
        status = pendingMotionStatus;
        pendingMotionStatus = LIFTER_STATUS_UNKNOWN;
        settleStartedMs = 0;
    }

    const bool moving =
        status == LIFTER_STATUS_RAISING ||
        status == LIFTER_STATUS_LOWERING ||
        status == LIFTER_STATUS_MOVING_TO_ANGLE;
    if (!pwmEnabled || !moving || !deadlineReached(now, motionAllowedAfterMs))
    {
        return;
    }

    const float error = targetAngle - currentAngle;
    if (fabsf(error) > 0.1f)
    {
        const float maximumStep = LIFTER_MAX_RATE_DEG_PER_SEC * dt;
        currentAngle += clampFloat(error, -maximumStep, maximumStep);
        settleStartedMs = 0;
    }
    else
    {
        currentAngle = targetAngle;
        if (settleStartedMs == 0)
        {
            settleStartedMs = now;
        }
        else if (
            static_cast<uint32_t>(now - settleStartedMs) >=
            LIFTER_SETTLE_TIME_MS)
        {
            if (targetAngle == LIFTER_RAISED_ANGLE_DEG)
            {
                status = LIFTER_STATUS_RAISED_ESTIMATED;
                stablePosition = STABLE_RAISED;
            }
            else if (targetAngle == LIFTER_LOWERED_ANGLE_DEG)
            {
                status = LIFTER_STATUS_LOWERED_ESTIMATED;
                stablePosition = STABLE_LOWERED;
            }
            settleStartedMs = 0;
            if (stablePosition == STABLE_UNKNOWN)
            {
                status = LIFTER_STATUS_HOLDING;
            }
            // A completed, settled angle permits driving. Moving and fault paths still inhibit.
            chassisControllerSetSafetyInhibit(false);
        }
    }

    if (!writeServoAngle(currentAngle))
    {
        setFault(LIFTER_FAULT_PWM_WRITE);
    }
}

uint8_t lifterControllerGetStatus()
{
    return static_cast<uint8_t>(status);
}

uint8_t lifterControllerGetFault()
{
    return static_cast<uint8_t>(fault);
}

float lifterControllerGetAngleDeg()
{
    return currentAngle;
}

