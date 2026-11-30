#pragma once

#include <Arduino.h>

// Yahboom ESP32-S3 board connector order:
// Logical wheel order is FL, RL, FR, RR; physical ports are 2, 4, 1, 3.
constexpr uint8_t MOTOR_COUNT = 4;

constexpr uint8_t MOTOR_PWM_A[MOTOR_COUNT] = {15, 13, 4, 9};
constexpr uint8_t MOTOR_PWM_B[MOTOR_COUNT] = {16, 14, 5, 10};
constexpr uint8_t ENCODER_A[MOTOR_COUNT] = {47, 1, 6, 11};
constexpr uint8_t ENCODER_B[MOTOR_COUNT] = {48, 2, 7, 12};

// Right-side motors are electrically reversed relative to the left.
// MOTOR_INVERT follows the logical FL, RL, FR, RR order.
constexpr bool MOTOR_INVERT[MOTOR_COUNT] = {false, false, true, true};
// SAVE_CAL persists verified feedback polarity and PWM limits in NVS.
// Increment this revision after hardware changes not represented by pin maps.
constexpr uint32_t CALIBRATION_HARDWARE_REVISION = 1;
constexpr uint32_t CAL_RUN_MS = 700;
constexpr uint32_t CAL_PAUSE_MS = 300;
constexpr uint16_t CAL_DUTY = 512;
constexpr uint8_t CAL_MAX_PERCENT = 90; // explicit, wheels-up CAL override only
constexpr uint16_t MOTOR_TEST_DUTY_LIMIT = 512;
constexpr uint32_t MOTOR_STALL_MS = 500;
// Bounded breakaway ramp, capped by the closed-loop PWM output limit.
constexpr uint32_t MOTOR_START_RAMP_MS = 300;
// Confirm net progress across samples; freeze boost at the first forward count.
constexpr uint8_t MOTOR_START_CONFIRM_COUNTS = 2;
constexpr uint32_t MOTOR_RESTART_ZERO_MS = 100;
constexpr uint32_t MOTOR_REVERSE_MS = 120;

constexpr uint32_t MOTOR_PWM_FREQUENCY_HZ = 25000;
constexpr uint8_t MOTOR_PWM_RESOLUTION_BITS = 10;
constexpr uint16_t MOTOR_PWM_MAX = (1U << MOTOR_PWM_RESOLUTION_BITS) - 1U;

// PID output is kept in the same 0..399 scale as the original Yahboom code.
constexpr float MOTOR_PID_OUTPUT_MAX = 399.0f;
constexpr float MOTOR_PWM_DEAD_ZONE = 35.0f;
constexpr uint32_t MOTOR_CONTROL_PERIOD_MS = 10;
constexpr uint32_t MOTOR_TELEMETRY_WINDOW_MS = 200;
constexpr float MOTOR_ENCODER_COUNTS_REV = 1040.0f;
constexpr float MOTOR_WHEEL_DIAMETER_M = 0.065f;
constexpr float MOTOR_PID_KP = 1.0f;
constexpr float MOTOR_PID_KI = 0.2f;
constexpr float MOTOR_PID_KD = 0.2f;

constexpr float CHASSIS_HALF_LENGTH_M = 0.0870f;
constexpr float CHASSIS_HALF_WIDTH_M = 0.0755f;
constexpr float CHASSIS_MAX_ACCEL_XY_MPS2 = 0.60f;
constexpr float CHASSIS_MAX_ACCEL_WZ_RPS2 = 1.50f;
constexpr uint32_t CMD_VEL_TIMEOUT_MS = 150;

// Upper-controller serial interface.
// true: use Arduino USB CDC (the COM port used to upload, easiest for testing).
// false: use UART2 on GPIO43/44 for a Raspberry Pi or other upper controller.
constexpr bool CONTROL_USE_USB_CDC = true;
constexpr uint32_t CONTROL_SERIAL_BAUD = 921600;
constexpr int8_t CONTROL_UART_TX_GPIO = 43;
constexpr int8_t CONTROL_UART_RX_GPIO = 44;

// Lift servo on connector S1.
constexpr uint8_t LIFTER_SERVO_GPIO = 8;
constexpr uint32_t LIFTER_SERVO_FREQUENCY_HZ = 50;
constexpr uint8_t LIFTER_SERVO_RESOLUTION_BITS = 14;
constexpr uint16_t LIFTER_SERVO_MIN_PULSE_US = 1000;
constexpr uint16_t LIFTER_SERVO_MAX_PULSE_US = 2000;
constexpr uint8_t LIFTER_LOWERED_ANGLE_DEG = 160;
constexpr uint8_t LIFTER_RAISED_ANGLE_DEG = 20;
constexpr float LIFTER_MAX_RATE_DEG_PER_SEC = 30.0f;
constexpr uint32_t LIFTER_UPDATE_PERIOD_MS = 20;
constexpr uint32_t LIFTER_BASE_STOP_GUARD_MS = 500;
constexpr uint32_t LIFTER_SETTLE_TIME_MS = 500;

