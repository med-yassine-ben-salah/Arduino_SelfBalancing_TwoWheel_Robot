/**
 * @file pid_controller.h
 * @brief PID Controller implementation for the Self-Balancing Robot
 * 
 * Implements a discrete-time PID controller with anti-windup protection.
 * Following embedded best practices: modular design, clear interfaces.
 */

#ifndef PID_CONTROLLER_H
#define PID_CONTROLLER_H

#include <Arduino.h>
#include "config.h"

/**
 * @class PIDController
 * @brief Discrete-time PID controller with configurable gains
 */
class PIDController {
public:
    /**
     * @brief Constructor with default gains from config
     */
    PIDController();
    
    /**
     * @brief Constructor with custom gains
     * @param kp Proportional gain
     * @param ki Integral gain
     * @param kd Derivative gain
     */
    PIDController(float kp, float ki, float kd);
    
    /**
     * @brief Set PID gains
     * @param kp Proportional gain
     * @param ki Integral gain
     * @param kd Derivative gain
     */
    void setGains(float kp, float ki, float kd);
    
    /**
     * @brief Set output limits for anti-windup
     * @param min_output Minimum output value
     * @param max_output Maximum output value
     */
    void setOutputLimits(float min_output, float max_output);
    
    /**
     * @brief Compute PID output
     * @param error Current error value
     * @param dt Time step in seconds (optional, uses fixed timing if not provided)
     * @return Computed PID output
     */
    float compute(float error, float dt = 0.0f);
    
    /**
     * @brief Reset the integrator and previous error
     */
    void reset(void);
    
    /**
     * @brief Get the proportional term
     * @return Current P term
     */
    float getPTerm(void) const;
    
    /**
     * @brief Get the integral term
     * @return Current I term
     */
    float getITerm(void) const;
    
    /**
     * @brief Get the derivative term
     * @return Current D term
     */
    float getDTerm(void) const;
    
    /**
     * @brief Get the last computed output
     * @return Last output value
     */
    float getLastOutput(void) const;

private:
    float m_kp;           ///< Proportional gain
    float m_ki;           ///< Integral gain
    float m_kd;           ///< Derivative gain
    float m_integral;     ///< Accumulated integral
    float m_prevError;    ///< Previous error for derivative calculation
    float m_minOutput;    ///< Minimum output limit
    float m_maxOutput;    ///< Maximum output limit
    float m_pTerm;        ///< Last P term
    float m_iTerm;        ///< Last I term
    float m_dTerm;        ///< Last D term
    float m_lastOutput;   ///< Last computed output
};

#endif // PID_CONTROLLER_H
