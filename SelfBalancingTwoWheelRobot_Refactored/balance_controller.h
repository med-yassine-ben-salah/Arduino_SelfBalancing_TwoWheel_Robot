/**
 * @file balance_controller.h
 * @brief Main balance controller for the Self-Balancing Robot
 * 
 * Integrates sensor input, PID control, and motor output to maintain balance.
 * Following embedded best practices: separation of concerns, state management.
 */

#ifndef BALANCE_CONTROLLER_H
#define BALANCE_CONTROLLER_H

#include <Arduino.h>
#include "config.h"
#include "pid_controller.h"
#include "motor_driver.h"
#include "mpu6050.h"

/**
 * @enum ControllerState
 * @brief States for the balance controller state machine
 */
enum class ControllerState {
    INIT,           ///< Initializing sensors and hardware
    CALIBRATING,    ///< Calibrating IMU sensor
    BALANCING,      ///< Actively balancing
    FAULT,          ///< Error/fault state
    DISABLED        ///< Controller disabled
};

/**
 * @class BalanceController
 * @brief Main controller class for self-balancing robot
 */
class BalanceController {
public:
    /**
     * @brief Constructor
     */
    BalanceController();
    
    /**
     * @brief Initialize the balance controller
     * @return true if initialization successful
     */
    bool begin(void);
    
    /**
     * @brief Main control loop - must be called periodically
     */
    void update(void);
    
    /**
     * @brief Get current controller state
     * @return Current state enum value
     */
    ControllerState getState(void) const;
    
    /**
     * @brief Get current angle from IMU
     * @return Current angle in degrees
     */
    float getCurrentAngle(void) const;
    
    /**
     * @brief Get target balance angle
     * @return Target angle in degrees
     */
    float getTargetAngle(void) const;
    
    /**
     * @brief Set target balance angle
     * @param angle Target angle in degrees
     */
    void setTargetAngle(float angle);
    
    /**
     * @brief Enable the controller
     */
    void enable(void);
    
    /**
     * @brief Disable the controller and stop motors
     */
    void disable(void);
    
    /**
     * @brief Check if controller is actively balancing
     * @return true if balancing
     */
    bool isBalancing(void) const;
    
    /**
     * @brief Get PID controller instance for tuning
     * @return Reference to PID controller
     */
    PIDController& getPIDController(void);
    
    /**
     * @brief Print debug information to Serial
     */
    void printDebug(void) const;

private:
    /**
     * @brief Initialize MPU6050 sensor
     * @return true if successful
     */
    bool initSensor(void);
    
    /**
     * @brief Read and filter sensor data
     * @return Filtered angle value
     */
    float readSensor(void);
    
    /**
     * @brief Apply low-pass filter to sensor reading
     * @param newValue New raw value
     * @return Filtered value
     */
    float applyFilter(float newValue);
    
    /**
     * @brief Handle state transitions
     */
    void updateStateMachine(void);
    
    MPU6050 m_mpu6050;              ///< IMU sensor instance
    PIDController m_pidController;  ///< PID controller instance
    MotorDriver m_motorDriver;      ///< Motor driver instance
    
    ControllerState m_state;        ///< Current controller state
    float m_currentAngle;           ///< Current measured angle
    float m_targetAngle;            ///< Target balance angle
    float m_filteredAngle;          ///< Filtered angle value
    uint32_t m_lastUpdateTime;      ///< Last update timestamp
    bool m_enabled;                 ///< Controller enabled flag
};

#endif // BALANCE_CONTROLLER_H
