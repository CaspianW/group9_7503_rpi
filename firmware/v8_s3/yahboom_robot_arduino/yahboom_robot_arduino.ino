#include <Arduino.h>

#include "chassis_controller.h"
#include "command_interface.h"
#include "lifter_controller.h"
#include "motor_controller.h"
#include "calibration_store.h"

void setup()
{
    // Initialize every actuator in the safe stopped state first.
    motorControllerBegin();
    chassisControllerBegin();
    lifterControllerBegin();
    calibrationStoreBegin();
    commandInterfaceBegin();
}

void loop()
{
    commandInterfaceUpdate();
    chassisControllerUpdate();
    motorControllerUpdate();
    lifterControllerUpdate();
    delay(1);
}

