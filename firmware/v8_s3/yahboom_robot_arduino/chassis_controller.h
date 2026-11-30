#pragma once

#include <Arduino.h>

void chassisControllerBegin();
bool chassisControllerSetCommand(float vxMps, float vyMps, float wzRps);
void chassisControllerSetEnabled(bool enabled);
void chassisControllerSetSafetyInhibit(bool inhibited);
bool chassisControllerIsSafetyInhibited();
bool chassisControllerIsEnabled();
void chassisControllerUpdate();
void chassisControllerEmergencyStop();

