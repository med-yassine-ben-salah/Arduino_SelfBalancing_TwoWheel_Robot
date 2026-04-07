/*
 * @file SelfBalancingTwoWheelRobot_Refactored.ino
 * @brief Self-Balancing Two-Wheel Robot - Refactored Version
 * 
 * Author: Mohamed Yassine Ben Salah (original)
 * Refactored by: [Your Name]
 * Date: 2024
 * 
 * Description: Arduino code for controlling a two-wheeled robot using a PID controller 
 *              with feedback from an MPU6050 accelerometer/gyroscope sensor.
 * 
 * This refactored version follows embedded software best practices:
 * - Modular design with separation of concerns
 * - Hardware abstraction layers
 * - State machine for robust control flow
 * - Centralized configuration
 * - Proper error handling and fault detection
 * - Anti-windup protection in PID controller
 * - Clear documentation and naming conventions
 */

#include <Wire.h>
#include "config.h"
#include "pid_controller.h"
#include "motor_driver.h"
#include "balance_controller.h"

// Global balance controller instance
BalanceController g_balanceController;

// Timing variables for non-blocking operation
uint32_t g_lastDebugTime = 0;
constexpr uint16_t DEBUG_INTERVAL_MS = 100;  // Print debug info every 100ms

void setup() {
    // Initialize the balance controller
    // This will initialize Serial, motors, and IMU sensor
    if (!g_balanceController.begin()) {
        // Initialization failed - enter safe state
        Serial.println(F("FATAL: Initialization failed! System halted."));
        while (true) {
            delay(1000);
        }
    }
    
    // Record start time
    g_lastDebugTime = millis();
    
    Serial.println(F("System ready. Starting control loop..."));
    Serial.println(F("----------------------------------------"));
}

void loop() {
    // Main control loop - update balance controller
    // This should be called as frequently as possible
    g_balanceController.update();
    
    // Periodic debug output (non-blocking)
    uint32_t currentTime = millis();
    if (currentTime - g_lastDebugTime >= DEBUG_INTERVAL_MS) {
        g_balanceController.printDebug();
        g_lastDebugTime = currentTime;
    }
    
    // Note: No explicit delay here to maximize control loop frequency
    // The PID controller handles timing internally
}

//=============================================================================
// OPTIONAL: Serial command interface for tuning (can be enabled for debugging)
//=============================================================================

/*
void serialEvent() {
    while (Serial.available()) {
        char cmd = Serial.read();
        
        switch (cmd) {
            case 'e':
                // Enable controller
                g_balanceController.enable();
                Serial.println(F("Controller enabled"));
                break;
                
            case 'd':
                // Disable controller
                g_balanceController.disable();
                Serial.println(F("Controller disabled"));
                break;
                
            case 'r':
                // Reset PID
                g_balanceController.getPIDController().reset();
                Serial.println(F("PID reset"));
                break;
                
            case '?':
                // Print help
                Serial.println(F("\nCommands:"));
                Serial.println(F("  e - Enable controller"));
                Serial.println(F("  d - Disable controller"));
                Serial.println(F("  r - Reset PID"));
                Serial.println(F("  ? - Show this help"));
                break;
        }
    }
}
*/
