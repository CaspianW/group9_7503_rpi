#include "chassis_controller.h"

#include <math.h>

#include "config.h"
#include "motor_controller.h"

namespace
{
float requestedVx = 0.0f;
float requestedVy = 0.0f;
float requestedWz = 0.0f;
float currentVx = 0.0f;
float currentVy = 0.0f;
float currentWz = 0.0f;
uint32_t lastCommandMs = 0;
uint32_t lastUpdateMs = 0;
bool baseEnabled = false;
bool safetyInhibited = false;
bool haveCommand = false;

float clampFloat(float value, float minimum, float maximum)
{
    return fminf(fmaxf(value, minimum), maximum);
}

float moveTowards(float value, float target, float maximumDelta)
{
    return value + clampFloat(target - value, -maximumDelta, maximumDelta);
}

void limitXyDelta(
    float currentX,
    float currentY,
    float targetX,
    float targetY,
    float maximumDelta,
    float &nextX,
    float &nextY)
{
    float dx = targetX - currentX;
    float dy = targetY - currentY;
    const float magnitude = sqrtf(dx * dx + dy * dy);
    if (magnitude > maximumDelta && magnitude > 0.0f)
    {
        const float scale = maximumDelta / magnitude;
        dx *= scale;
        dy *= scale;
    }
    nextX = currentX + dx;
    nextY = currentY + dy;
}

void sendBodySpeedToWheels(float vx, float vy, float wz)
{
    const float k = CHASSIS_HALF_LENGTH_M + CHASSIS_HALF_WIDTH_M;
    float wheelFl = vx - vy - k * wz;
    float wheelFr = vx + vy + k * wz;
    float wheelRl = vx + vy - k * wz;
    float wheelRr = vx - vy + k * wz;

    // Motor outputs use the logical FL, RL, FR, RR order.
    motorControllerSetTargets(wheelFl, wheelRl, wheelFr, wheelRr);
}

} // namespace

void chassisControllerBegin()
{
    requestedVx = requestedVy = requestedWz = 0.0f;
    currentVx = currentVy = currentWz = 0.0f;
    lastCommandMs = 0;
    lastUpdateMs = millis();
    baseEnabled = false;
    safetyInhibited = false;
    motorControllerStopImmediately();
}

bool chassisControllerSetCommand(float vxMps, float vyMps, float wzRps)
{
    if (!baseEnabled || safetyInhibited || !motorControllerReady()) return false;
    if (!isfinite(vxMps) || !isfinite(vyMps) || !isfinite(wzRps))
    {
        chassisControllerEmergencyStop();
        return false;
    }

    requestedVx = vxMps;
    requestedVy = vyMps;
    requestedWz = wzRps;
    lastCommandMs = millis();
    haveCommand = true;
    return true;
}

void chassisControllerSetEnabled(bool enabled)
{
    if (!enabled || safetyInhibited || !motorControllerReady()) {
        baseEnabled = false;
        chassisControllerEmergencyStop();
        return;
    }
    if (!baseEnabled) chassisControllerEmergencyStop();
    baseEnabled = true;
}

void chassisControllerSetSafetyInhibit(bool inhibited)
{
    safetyInhibited = inhibited;
    if (inhibited)
    {
        baseEnabled = false;
        chassisControllerEmergencyStop();
    }
}

bool chassisControllerIsSafetyInhibited()
{
    return safetyInhibited;
}

bool chassisControllerIsEnabled()
{
    return baseEnabled;
}

void chassisControllerEmergencyStop()
{
    baseEnabled = false;
    haveCommand = false;
    requestedVx = requestedVy = requestedWz = 0.0f;
    currentVx = currentVy = currentWz = 0.0f;
    lastCommandMs = 0;
    motorControllerStopImmediately();
}

void chassisControllerUpdate()
{
    // CAL is a bounded, independently timed open-loop test while disarmed.
    if (motorControllerCalibrating()) return;
    const uint32_t now = millis();
    if (static_cast<uint32_t>(now - lastUpdateMs) < MOTOR_CONTROL_PERIOD_MS)
    {
        return;
    }

    const float dt = static_cast<float>(now - lastUpdateMs) / 1000.0f;
    lastUpdateMs = now;

    float targetVx = requestedVx;
    float targetVy = requestedVy;
    float targetWz = requestedWz;
    const bool commandTimedOut = haveCommand &&
        static_cast<uint32_t>(now - lastCommandMs) >= CMD_VEL_TIMEOUT_MS;

    if (safetyInhibited || commandTimedOut || motorControllerFault())
    {
        chassisControllerEmergencyStop();
        return;
    }
    if (!baseEnabled || !haveCommand)
    {
        motorControllerSetTargets(0,0,0,0);
        return;
    }
    if (targetVx == 0 && targetVy == 0 && targetWz == 0)
    {
        currentVx = currentVy = currentWz = 0;
        motorControllerStopImmediately();
        return;
    }
    {
        limitXyDelta(
            currentVx,
            currentVy,
            targetVx,
            targetVy,
            CHASSIS_MAX_ACCEL_XY_MPS2 * dt,
            currentVx,
            currentVy);
        currentWz = moveTowards(
            currentWz,
            targetWz,
            CHASSIS_MAX_ACCEL_WZ_RPS2 * dt);
    }

    sendBodySpeedToWheels(currentVx, currentVy, currentWz);
}

