/**
 * @file motor_driver.h
 * @brief Motor driver interface for the Self-Balancing Robot
 * 
 * Provides abstraction layer for controlling DC motors via H-bridge.
 * Following embedded best practices: hardware abstraction, encapsulation.
 */

#ifndef MOTOR_DRIVER_H
#define MOTOR_DRIVER_H

#include <Arduino.h>
#include "config.h"

/**
 * @struct MotorState
 * @brief Structure to hold motor state information
 */
struct MotorState {
    int16_t leftSpeed;      ///< Left motor speed (-255 to 255)
    int16_t rightSpeed;     ///< Right motor speed (-255 to 255)
    bool leftEnabled;       ///< Left motor enabled flag
    bool rightEnabled;      ///< Right motor enabled flag
};

/**
 * @class MotorDriver
 * @brief Dual H-bridge motor driver controller
 */
class MotorDriver {
public:
    /**
     * @brief Constructor
     */
    MotorDriver();
    
    /**
     * @brief Initialize motor driver pins and state
     * @return true if initialization successful
     */
    bool begin(void);
    
    /**
     * @brief Set both motors speed
     * @param leftSpeed Left motor speed (-255 to 255, negative for reverse)
     * @param rightSpeed Right motor speed (-255 to 255, negative for reverse)
     */
    void setSpeed(int16_t leftSpeed, int16_t rightSpeed);
    
    /**
     * @brief Set left motor speed
     * @param speed Motor speed (-255 to 255, negative for reverse)
     */
    void setLeftSpeed(int16_t speed);
    
    /**
     * @brief Set right motor speed
     * @param speed Motor speed (-255 to 255, negative for reverse)
     */
    void setRightSpeed(int16_t speed);
    
    /**
     * @brief Stop both motors
     */
    void stop(void);
    
    /**
     * @brief Enable motor output
     */
    void enable(void);
    
    /**
     * @brief Disable motor output (coast)
     */
    void disable(void);
    
    /**
     * @brief Get current motor state
     * @return Current motor state structure
     */
    MotorState getState(void) const;
    
    /**
     * @brief Check if motor driver is initialized
     * @return true if initialized
     */
    bool isInitialized(void) const;

private:
    /**
     * @brief Write PWM value to a motor channel
     * @param dirPin Direction pin
     * @param pwmPin PWM pin
     * @param speed Speed value (-255 to 255)
     */
    void writeMotor(uint8_t dirPin, uint8_t pwmPin, int16_t speed);
    
    bool m_initialized;         ///< Initialization flag
    bool m_enabled;             ///< Motor enable flag
    MotorState m_currentState;  ///< Current motor state
};

#endif // MOTOR_DRIVER_H
