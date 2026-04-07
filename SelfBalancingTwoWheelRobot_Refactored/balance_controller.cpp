/**
 * @file balance_controller.cpp
 * @brief Implementation of Balance Controller for the Self-Balancing Robot
 */

#include "balance_controller.h"

BalanceController::BalanceController()
    : m_state(ControllerState::INIT)
    , m_currentAngle(0.0f)
    , m_targetAngle(SensorConfig::TARGET_ANGLE)
    , m_filteredAngle(0.0f)
    , m_lastUpdateTime(0)
    , m_enabled(false) {
}

bool BalanceController::begin(void) {
    // Initialize Serial communication
    Serial.begin(CommConfig::BAUD_RATE);
    delay(CommConfig::STARTUP_DELAY_MS);
    
    Serial.println(F("========================================"));
    Serial.print(F("Self-Balancing Robot v"));
    Serial.println(FIRMWARE_VERSION_STRING);
    Serial.println(F("========================================"));
    
    // Initialize motor driver
    Serial.print(F("Initializing motor driver... "));
    if (!m_motorDriver.begin()) {
        Serial.println(F("FAILED"));
        m_state = ControllerState::FAULT;
        return false;
    }
    Serial.println(F("OK"));
    
    // Initialize sensor
    Serial.print(F("Initializing MPU6050 sensor... "));
    if (!initSensor()) {
        Serial.println(F("FAILED"));
        m_state = ControllerState::FAULT;
        return false;
    }
    Serial.println(F("OK"));
    
    // Start calibration
    Serial.print(F("Starting IMU calibration (keep device flat and still)... "));
    m_state = ControllerState::CALIBRATING;
    
    // Initial sensor read
    m_currentAngle = readSensor();
    m_filteredAngle = m_currentAngle;
    
    Serial.println(F("Calibration in progress..."));
    
    m_enabled = true;
    m_lastUpdateTime = millis();
    
    return true;
}

void BalanceController::update(void) {
    // Update state machine
    updateStateMachine();
    
    // Only process if enabled and not in fault state
    if (!m_enabled || m_state == ControllerState::FAULT || 
        m_state == ControllerState::DISABLED) {
        m_motorDriver.disable();
        return;
    }
    
    // Calculate time delta
    uint32_t currentTime = millis();
    float dt = (currentTime - m_lastUpdateTime) / 1000.0f;
    m_lastUpdateTime = currentTime;
    
    // Limit dt to reasonable values (prevent issues during debugging)
    if (dt > 1.0f) {
        dt = 0.01f; // Assume 10ms nominal loop time
    }
    
    // Read sensor data
    m_currentAngle = readSensor();
    
    // Calculate error
    float error = m_targetAngle - m_currentAngle;
    
    // Compute PID output
    float pidOutput = m_pidController.compute(error, dt);
    
    // Apply PID output to motors (both wheels get same command for balance)
    // Note: For a balancing robot, both motors move together based on tilt
    int16_t motorSpeed = static_cast<int16_t>(pidOutput);
    
    // Add base speed to overcome friction when moving
    if (abs(motorSpeed) > MotorConfig::PWM_DEADZONE) {
        if (motorSpeed > 0) {
            motorSpeed += MotorConfig::PWM_BASE;
        } else {
            motorSpeed -= MotorConfig::PWM_BASE;
        }
    }
    
    // Constrain final motor speed
    motorSpeed = constrain(motorSpeed, -MotorConfig::PWM_MAX, MotorConfig::PWM_MAX);
    
    // Drive motors - both wheels move in same direction for balance
    // When robot tilts forward (positive angle), motors should drive forward to catch it
    m_motorDriver.setSpeed(-motorSpeed, -motorSpeed);
    
    // Enable motor driver
    m_motorDriver.enable();
}

ControllerState BalanceController::getState(void) const {
    return m_state;
}

float BalanceController::getCurrentAngle(void) const {
    return m_currentAngle;
}

float BalanceController::getTargetAngle(void) const {
    return m_targetAngle;
}

void BalanceController::setTargetAngle(float angle) {
    m_targetAngle = angle;
    // Reset PID when changing setpoint to prevent integral windup
    m_pidController.reset();
}

void BalanceController::enable(void) {
    m_enabled = true;
    m_pidController.reset();
    if (m_state == ControllerState::DISABLED) {
        m_state = ControllerState::BALANCING;
    }
}

void BalanceController::disable(void) {
    m_enabled = false;
    m_motorDriver.disable();
    m_state = ControllerState::DISABLED;
}

bool BalanceController::isBalancing(void) const {
    return m_enabled && (m_state == ControllerState::BALANCING);
}

PIDController& BalanceController::getPIDController(void) {
    return m_pidController;
}

void BalanceController::printDebug(void) const {
    Serial.print(F(" Angle="));
    Serial.print(m_currentAngle, 2);
    Serial.print(F(" Target="));
    Serial.print(m_targetAngle, 2);
    Serial.print(F(" Error="));
    Serial.print(m_targetAngle - m_currentAngle, 2);
    Serial.print(F(" P="));
    Serial.print(m_pidController.getPTerm(), 1);
    Serial.print(F(" I="));
    Serial.print(m_pidController.getITerm(), 1);
    Serial.print(F(" D="));
    Serial.print(m_pidController.getDTerm(), 1);
    Serial.print(F(" Output="));
    Serial.print(m_pidController.getLastOutput(), 0);
    Serial.print(F(" State="));
    switch (m_state) {
        case ControllerState::INIT:
            Serial.print(F("INIT"));
            break;
        case ControllerState::CALIBRATING:
            Serial.print(F("CAL"));
            break;
        case ControllerState::BALANCING:
            Serial.print(F("BAL"));
            break;
        case ControllerState::FAULT:
            Serial.print(F("FAULT"));
            break;
        case ControllerState::DISABLED:
            Serial.print(F("DIS"));
            break;
    }
    Serial.println();
}

bool BalanceController::initSensor(void) {
    Wire.begin();
    delay(10);
    
    int error = m_mpu6050.begin(SensorConfig::CALIBRATION_SAMPLES);
    if (error != 0) {
        Serial.print(F("MPU6050 Error: "));
        Serial.println(m_mpu6050.error_str(error));
        return false;
    }
    
    return true;
}

float BalanceController::readSensor(void) {
    MPU6050_t data = m_mpu6050.get();
    
    // Check for NaN or invalid data
    if (isnan(data.dir.yaw)) {
        Serial.println(F("Warning: Invalid sensor data (NaN)"));
        // Attempt to reinitialize sensor
        Wire.begin();
        delay(5);
        m_mpu6050.begin(0); // Quick init without recalibration
        delay(5);
        data = m_mpu6050.get();
        
        if (isnan(data.dir.yaw)) {
            return m_filteredAngle; // Return last known good value
        }
    }
    
    // Apply low-pass filter
    return applyFilter(data.dir.yaw);
}

float BalanceController::applyFilter(float newValue) {
    // First-order low-pass filter (exponential moving average)
    m_filteredAngle = SensorConfig::FILTER_ALPHA * newValue + 
                      (1.0f - SensorConfig::FILTER_ALPHA) * m_filteredAngle;
    return m_filteredAngle;
}

void BalanceController::updateStateMachine(void) {
    switch (m_state) {
        case ControllerState::INIT:
            // Should not reach here after begin()
            break;
            
        case ControllerState::CALIBRATING:
            // Calibration is handled in begin(), transition to BALANCING
            // after a short delay to allow user to release the robot
            delay(1000); // Give user time to release
            m_state = ControllerState::BALANCING;
            Serial.println(F("Calibration complete. Starting balance control."));
            break;
            
        case ControllerState::BALANCING:
            // Monitor for fault conditions
            if (abs(m_currentAngle) > 45.0f) {
                // Robot has fallen over
                Serial.println(F("Fault: Robot tilted beyond recovery angle"));
                m_state = ControllerState::FAULT;
                m_motorDriver.disable();
            }
            break;
            
        case ControllerState::FAULT:
            // Stay in fault until reset
            break;
            
        case ControllerState::DISABLED:
            // Stay disabled until explicitly enabled
            break;
    }
}
