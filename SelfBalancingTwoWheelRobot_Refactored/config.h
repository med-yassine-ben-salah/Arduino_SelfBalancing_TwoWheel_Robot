/**
 * @file config.h
 * @brief Central configuration file for the Self-Balancing Robot
 * 
 * This file contains all configurable parameters, constants, and pin definitions.
 * Following embedded best practices: single point of configuration.
 */

#ifndef CONFIG_H
#define CONFIG_H

#include <Arduino.h>

//=============================================================================
// VERSION INFORMATION
//=============================================================================
#define FIRMWARE_VERSION_MAJOR    2
#define FIRMWARE_VERSION_MINOR    0
#define FIRMWARE_VERSION_PATCH    0
#define FIRMWARE_VERSION_STRING   "2.0.0"

//=============================================================================
// HARDWARE PIN DEFINITIONS
//=============================================================================
// Motor Driver Pins (L298N) - All pins must be PWM capable
namespace MotorPins {
    constexpr uint8_t LEFT_DIR      = 5;   // Direction control for left motor
    constexpr uint8_t LEFT_PWM      = 6;   // PWM speed control for left motor
    constexpr uint8_t RIGHT_PWM     = 9;   // PWM speed control for right motor
    constexpr uint8_t RIGHT_DIR     = 10;  // Direction control for right motor
}

//=============================================================================
// MOTOR CONTROL PARAMETERS
//=============================================================================
namespace MotorConfig {
    constexpr int16_t PWM_MIN       = 0;      // Minimum PWM value
    constexpr int16_t PWM_MAX       = 255;    // Maximum PWM value
    constexpr int16_t PWM_BASE      = 50;     // Base operating speed
    constexpr int16_t PWM_DEADZONE  = 5;      // Deadzone to overcome friction
}

//=============================================================================
// PID CONTROLLER PARAMETERS
//=============================================================================
namespace PIDConfig {
    constexpr float Kp              = 14.0f;  // Proportional gain
    constexpr float Kd              = 8.0f;   // Derivative gain
    constexpr float Ki              = 0.0f;   // Integral gain (not used in this implementation)
    constexpr float OUTPUT_MIN      = -255.0f;
    constexpr float OUTPUT_MAX      = 255.0f;
}

//=============================================================================
// SENSOR CONFIGURATION (MPU6050)
//=============================================================================
namespace SensorConfig {
    constexpr float FILTER_ALPHA    = 0.5f;   // Low-pass filter coefficient
    constexpr uint16_t CALIBRATION_SAMPLES = 500;
    constexpr float TARGET_ANGLE    = 0.0f;   // Target balance angle (degrees)
}

//=============================================================================
// COMMUNICATION SETTINGS
//=============================================================================
namespace CommConfig {
    constexpr uint32_t BAUD_RATE    = 115200;
    constexpr uint16_t STARTUP_DELAY_MS = 10;
    constexpr uint16_t SENSOR_INIT_DELAY_MS = 500;
}

//=============================================================================
// SYSTEM TIMING
//=============================================================================
namespace TimingConfig {
    constexpr uint16_t LOOP_TIMEOUT_MS = 100;  // Watchdog timeout for main loop
}

#endif // CONFIG_H
