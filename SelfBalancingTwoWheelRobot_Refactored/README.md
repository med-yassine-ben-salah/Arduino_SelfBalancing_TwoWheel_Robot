# Self-Balancing Two-Wheel Robot - Refactored Version

## Overview

This is a refactored version of the self-balancing robot controller that follows **embedded software best practices**. The original code has been restructured to improve maintainability, readability, and robustness.

## Key Improvements

### 1. **Modular Architecture**
- **Separation of Concerns**: Each component (PID, Motor Driver, Sensor, Balance Controller) is in its own module
- **Hardware Abstraction Layer (HAL)**: Motor driver abstracts hardware details from control logic
- **Clear Interfaces**: Well-defined APIs between modules

### 2. **Centralized Configuration**
- All tunable parameters in `config.h`
- Easy to modify PID gains, pin assignments, and system parameters
- Namespaced constants for better organization

### 3. **Robust PID Controller**
- Full PID implementation with anti-windup protection
- Configurable output limits
- Proper integral term handling
- Accessor methods for tuning and debugging

### 4. **State Machine**
- Explicit state management (INIT, CALIBRATING, BALANCING, FAULT, DISABLED)
- Automatic fault detection (e.g., robot fallen over)
- Safe state transitions

### 5. **Error Handling**
- Initialization failure detection
- Sensor data validation (NaN checking)
- Recovery mechanisms for sensor errors
- Fault state prevents unsafe operation

### 6. **Code Quality**
- Doxygen-style documentation
- Consistent naming conventions (Hungarian notation for members)
- Const-correctness
- Type safety with enums and structs

### 7. **Timing**
- Non-blocking debug output
- Delta-time calculation for PID
- Maximum loop frequency (no unnecessary delays)

## File Structure

```
SelfBalancingTwoWheelRobot_Refactored/
├── SelfBalancingTwoWheelRobot_Refactored.ino  # Main sketch entry point
├── config.h                                   # Central configuration
├── pid_controller.h                           # PID controller interface
├── pid_controller.cpp                         # PID controller implementation
├── motor_driver.h                             # Motor driver interface
├── motor_driver.cpp                           # Motor driver implementation
├── balance_controller.h                       # Main controller interface
├── balance_controller.cpp                     # Main controller implementation
├── mpu6050.h                                  # MPU6050 sensor driver (original)
└── mpu6050.cpp                                # MPU6050 sensor driver (original)
```

## Configuration

Edit `config.h` to customize:

### PID Gains
```cpp
namespace PIDConfig {
    constexpr float Kp = 14.0f;  // Proportional gain
    constexpr float Kd = 8.0f;   // Derivative gain
    constexpr float Ki = 0.0f;   // Integral gain
}
```

### Motor Pins
```cpp
namespace MotorPins {
    constexpr uint8_t LEFT_DIR   = 5;
    constexpr uint8_t LEFT_PWM   = 6;
    constexpr uint8_t RIGHT_PWM  = 9;
    constexpr uint8_t RIGHT_DIR  = 10;
}
```

### Motor Parameters
```cpp
namespace MotorConfig {
    constexpr int16_t PWM_BASE     = 50;   // Base speed
    constexpr int16_t PWM_DEADZONE = 5;    // Friction compensation
}
```

## Usage

1. **Upload** the sketch to your Arduino board
2. **Keep the robot flat and still** during calibration (~2-3 seconds)
3. **Release** the robot when you see "Calibration complete"
4. **Monitor** the serial output at 115200 baud

## Serial Output

The debug output shows:
- Current angle
- Target angle
- Error value
- P, I, D terms
- PID output
- Controller state

Example:
```
 Angle=-2.34 Target=0.00 Error=2.34 P=32.8 I=0.0 D=15.2 Output=48 State=BAL
```

## Comparison with Original

| Aspect | Original | Refactored |
|--------|----------|------------|
| **Structure** | Monolithic | Modular |
| **Configuration** | Scattered globals | Centralized config.h |
| **PID** | Basic PD | Full PID with anti-windup |
| **Error Handling** | Minimal | Comprehensive |
| **State Management** | Implicit | Explicit state machine |
| **Documentation** | Comments | Doxygen-style |
| **Naming** | Inconsistent | Consistent conventions |
| **Extensibility** | Difficult | Easy to extend |

## Best Practices Applied

1. ✅ Single Responsibility Principle
2. ✅ Hardware Abstraction
3. ✅ Configuration Separation
4. ✅ Defensive Programming
5. ✅ Fail-Safe Design
6. ✅ Clear Documentation
7. ✅ Type Safety
8. ✅ Resource Management
9. ✅ Non-Blocking Design
10. ✅ Scalable Architecture

## Future Enhancements

- Add Bluetooth/WiFi for wireless tuning
- Implement command interface for runtime parameter adjustment
- Add data logging for analysis
- Implement advanced filtering (Kalman filter)
- Add steering control for directional movement
- Power management features

## License

Based on original work by Mohamed Yassine Ben Salah.
Refactored version maintains compatibility while improving architecture.
