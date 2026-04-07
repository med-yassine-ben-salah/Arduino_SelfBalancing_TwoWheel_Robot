/**
 * @file pid_controller.cpp
 * @brief Implementation of PID Controller for the Self-Balancing Robot
 */

#include "pid_controller.h"

PIDController::PIDController() 
    : PIDController(PIDConfig::Kp, PIDConfig::Ki, PIDConfig::Kd) {
}

PIDController::PIDController(float kp, float ki, float kd)
    : m_kp(kp)
    , m_ki(ki)
    , m_kd(kd)
    , m_integral(0.0f)
    , m_prevError(0.0f)
    , m_minOutput(PIDConfig::OUTPUT_MIN)
    , m_maxOutput(PIDConfig::OUTPUT_MAX)
    , m_pTerm(0.0f)
    , m_iTerm(0.0f)
    , m_dTerm(0.0f)
    , m_lastOutput(0.0f) {
}

void PIDController::setGains(float kp, float ki, float kd) {
    m_kp = kp;
    m_ki = ki;
    m_kd = kd;
}

void PIDController::setOutputLimits(float min_output, float max_output) {
    if (min_output >= max_output) {
        return; // Invalid limits
    }
    m_minOutput = min_output;
    m_maxOutput = max_output;
    
    // Clamp current integral to new limits
    if (m_integral > m_maxOutput) {
        m_integral = m_maxOutput;
    } else if (m_integral < m_minOutput) {
        m_integral = m_minOutput;
    }
}

float PIDController::compute(float error, float dt) {
    // Proportional term
    m_pTerm = m_kp * error;
    
    // Integral term with anti-windup
    m_integral += error * dt;
    m_iTerm = m_ki * m_integral;
    
    // Derivative term
    m_dTerm = m_kd * (error - m_prevError) / (dt > 0.0f ? dt : 1.0f);
    
    // Compute total output
    float output = m_pTerm + m_iTerm + m_dTerm;
    
    // Apply output saturation (anti-windup)
    if (output > m_maxOutput) {
        output = m_maxOutput;
        // Back-calculate integral to prevent windup
        m_integral = (output - m_pTerm - m_dTerm) / m_ki;
    } else if (output < m_minOutput) {
        output = m_minOutput;
        // Back-calculate integral to prevent windup
        m_integral = (output - m_pTerm - m_dTerm) / m_ki;
    }
    
    // Store values for next iteration
    m_prevError = error;
    m_lastOutput = output;
    
    return output;
}

void PIDController::reset(void) {
    m_integral = 0.0f;
    m_prevError = 0.0f;
    m_pTerm = 0.0f;
    m_iTerm = 0.0f;
    m_dTerm = 0.0f;
    m_lastOutput = 0.0f;
}

float PIDController::getPTerm(void) const {
    return m_pTerm;
}

float PIDController::getITerm(void) const {
    return m_iTerm;
}

float PIDController::getDTerm(void) const {
    return m_dTerm;
}

float PIDController::getLastOutput(void) const {
    return m_lastOutput;
}
