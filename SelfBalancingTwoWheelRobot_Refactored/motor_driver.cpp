/**
 * @file motor_driver.cpp
 * @brief Implementation of Motor Driver for the Self-Balancing Robot
 */

#include "motor_driver.h"

MotorDriver::MotorDriver()
    : m_initialized(false)
    , m_enabled(false)
    , m_currentState{0, 0, false, false} {
}

bool MotorDriver::begin(void) {
    // Configure motor control pins
    pinMode(MotorPins::LEFT_DIR, OUTPUT);
    pinMode(MotorPins::LEFT_PWM, OUTPUT);
    pinMode(MotorPins::RIGHT_DIR, OUTPUT);
    pinMode(MotorPins::RIGHT_PWM, OUTPUT);
    
    // Initialize pins to LOW (motors off)
    digitalWrite(MotorPins::LEFT_DIR, LOW);
    digitalWrite(MotorPins::LEFT_PWM, LOW);
    digitalWrite(MotorPins::RIGHT_DIR, LOW);
    digitalWrite(MotorPins::RIGHT_PWM, LOW);
    
    // Reset state
    m_currentState.leftSpeed = 0;
    m_currentState.rightSpeed = 0;
    m_currentState.leftEnabled = false;
    m_currentState.rightEnabled = false;
    m_enabled = false;
    m_initialized = true;
    
    return true;
}

void MotorDriver::setSpeed(int16_t leftSpeed, int16_t rightSpeed) {
    if (!m_initialized) {
        return;
    }
    
    // Constrain speeds to valid range
    leftSpeed = constrain(leftSpeed, -MotorConfig::PWM_MAX, MotorConfig::PWM_MAX);
    rightSpeed = constrain(rightSpeed, -MotorConfig::PWM_MAX, MotorConfig::PWM_MAX);
    
    // Apply deadzone compensation
    if (abs(leftSpeed) > MotorConfig::PWM_DEADZONE) {
        if (leftSpeed > 0) {
            leftSpeed += MotorConfig::PWM_DEADZONE;
        } else {
            leftSpeed -= MotorConfig::PWM_DEADZONE;
        }
    } else {
        leftSpeed = 0;
    }
    
    if (abs(rightSpeed) > MotorConfig::PWM_DEADZONE) {
        if (rightSpeed > 0) {
            rightSpeed += MotorConfig::PWM_DEADZONE;
        } else {
            rightSpeed -= MotorConfig::PWM_DEADZONE;
        }
    } else {
        rightSpeed = 0;
    }
    
    // Constrain again after deadzone adjustment
    leftSpeed = constrain(leftSpeed, -MotorConfig::PWM_MAX, MotorConfig::PWM_MAX);
    rightSpeed = constrain(rightSpeed, -MotorConfig::PWM_MAX, MotorConfig::PWM_MAX);
    
    // Write to motors
    writeMotor(MotorPins::LEFT_DIR, MotorPins::LEFT_PWM, leftSpeed);
    writeMotor(MotorPins::RIGHT_DIR, MotorPins::RIGHT_PWM, rightSpeed);
    
    // Update state
    m_currentState.leftSpeed = leftSpeed;
    m_currentState.rightSpeed = rightSpeed;
    m_currentState.leftEnabled = (leftSpeed != 0);
    m_currentState.rightEnabled = (rightSpeed != 0);
}

void MotorDriver::setLeftSpeed(int16_t speed) {
    setSpeed(speed, m_currentState.rightSpeed);
}

void MotorDriver::setRightSpeed(int16_t speed) {
    setSpeed(m_currentState.leftSpeed, speed);
}

void MotorDriver::stop(void) {
    setSpeed(0, 0);
}

void MotorDriver::enable(void) {
    m_enabled = true;
}

void MotorDriver::disable(void) {
    m_enabled = false;
    stop();
}

MotorState MotorDriver::getState(void) const {
    return m_currentState;
}

bool MotorDriver::isInitialized(void) const {
    return m_initialized;
}

void MotorDriver::writeMotor(uint8_t dirPin, uint8_t pwmPin, int16_t speed) {
    if (!m_enabled) {
        analogWrite(pwmPin, 0);
        digitalWrite(dirPin, LOW);
        return;
    }
    
    // Constrain speed
    speed = constrain(speed, -MotorConfig::PWM_MAX, MotorConfig::PWM_MAX);
    
    if (speed > 0) {
        // Forward direction
        digitalWrite(dirPin, HIGH);
        analogWrite(pwmPin, speed);
    } else if (speed < 0) {
        // Reverse direction
        digitalWrite(dirPin, LOW);
        analogWrite(pwmPin, -speed);
    } else {
        // Stop
        digitalWrite(dirPin, LOW);
        analogWrite(pwmPin, 0);
    }
}
