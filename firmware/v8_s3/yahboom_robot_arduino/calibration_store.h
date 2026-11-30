#pragma once
#include <Arduino.h>
// begin is called once at startup while all actuators are stopped.
void calibrationStoreBegin();
bool calibrationStoreSave();
bool calibrationStoreErase();
const char *calibrationStoreStatus();
