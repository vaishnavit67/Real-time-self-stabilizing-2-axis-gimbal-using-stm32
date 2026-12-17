
# Real-Time Self-Stabilizing 2-Axis Gimbal Using STM32

A real-time 2-axis gimbal stabilization system built using the STM32F401CCU6 microcontroller and MPU6050 motion sensor. The system continuously estimates orientation and controls two servo motors to compensate for changes in tilt along the roll and pitch axes.

## Demo

Watch the complete working demonstration of the 2-axis self-stabilizing gimbal.

[![Watch Gimbal Demo](https://img.shields.io/badge/Watch-Demo-red?style=for-the-badge&logo=google-drive)](https://drive.google.com/file/d/1GRAr2K1Y-1xuRwT7WsYo3qPoAWXG3gUK/view?usp=sharing)

[**Click here to watch the demo video on Google Drive**](https://drive.google.com/file/d/1GRAr2K1Y-1xuRwT7WsYo3qPoAWXG3gUK/view?usp=sharing)

## Overview

The project implements a two-axis stabilization system that maintains a platform's orientation despite external tilting or movement.

An MPU6050 sensor measures acceleration and angular velocity. The STM32 processes this data using a complementary filter to estimate the roll and pitch angles. Based on these estimates, two servo motors adjust their positions to compensate for the detected movement.

The project focuses on understanding sensor interfacing, embedded C programming, real-time data processing, and PWM-based motor control.

## Hardware Components

| Component | Purpose |
|---|---|
| STM32F401CCU6 (Black Pill) | Main microcontroller |
| MPU6050 | Accelerometer and gyroscope |
| Servo Motor × 2 | Roll and pitch stabilization |
| Power Supply | Powers the controller and servo motors |
| Connecting Wires | Hardware connections |

## Software & Tools

- Embedded C
- Keil µVision 5
- STM32F4 Standard Peripheral / CMSIS device definitions
- Register-level programming
- I2C communication
- PWM (Pulse Width Modulation)

## System Architecture

```text
       MPU6050 Sensor
      (Accelerometer +
        Gyroscope)
             |
             | I2C
             v
      STM32F401CCU6
             |
      Sensor Calibration
             |
      Orientation Estimation
       (Roll and Pitch)
             |
      Complementary Filter
             |
       Servo Control
             |
        PWM Signals
          /     \
         v       v
     Roll Servo  Pitch Servo
```

## Working Principle

### 1. Sensor Communication

The MPU6050 communicates with the STM32 through the I2C1 interface. The microcontroller reads raw accelerometer and gyroscope measurements.

### 2. Sensor Calibration

The system collects 500 stationary sensor samples to calculate offsets and reduce measurement errors caused by sensor bias.

### 3. Orientation Estimation

Accelerometer readings are used to calculate roll and pitch angles, while gyroscope readings provide angular velocity.

### 4. Complementary Filter

A complementary filter combines accelerometer and gyroscope data to obtain more stable orientation estimates.

The implementation uses:

- 98% gyroscope contribution
- 2% accelerometer contribution

This helps combine the gyroscope's short-term responsiveness with the accelerometer's long-term stability.

### 5. Servo Motor Control

The calculated roll and pitch angles are mapped to PWM signals using the STM32's TIM3 timer.

The servo positions are updated continuously to compensate for changes in orientation.

## Implementation Stages

The development was divided into smaller stages to test and verify individual functionalities.

| Stage | Implementation |
|---|---|
| Step 1 | I2C communication with MPU6050 |
| Step 2 | Conversion of raw sensor readings into physical units |
| Step 3 | Sensor calibration |
| Step 4 | Roll and pitch calculation |
| Step 5 | Complementary filter implementation |
| Step 6 | SysTick timer configuration |
| Step 7 | Pitch servo control |
| Step 8 | Roll servo control |
| Step 9 | Complete gimbal stabilization system |

Individual implementation files are available in the repository.

## Repository Structure

```text
Real-time-self-stabilizing-2-axis-gimbal-using-stm32/
│
├── LCD Display.c
├── lcd final code.c
├── servo test.c
├── step 1 - I2C working.c
├── step 2 - conversion to physical units.c
├── step 3 - calibration.c
├── step 4 - orientation - calculate roll and pitch.c
├── step 5 - Complementary Filter
├── step 6 - Systick Timer
├── step 7 - pitch angle servo.c
├── step 8 - roll angle servo.c
├── step 9 - complete code.c
│
└── README.md
```

## How to Run

1. Clone this repository:

   ```bash
   git clone https://github.com/vaishnavit67/Real-time-self-stabilizing-2-axis-gimbal-using-stm32.git
   ```

2. Open Keil µVision 5.

3. Create or configure an STM32F401CCU6 project.

4. Add the complete implementation from `step 9 - complete code.c`.

5. Configure the target device and build the project.

6. Flash the program onto the STM32 board.

7. Connect the MPU6050 and servo motors according to the hardware connections.

8. Power the system and keep the sensor stationary during initial calibration.

9. Tilt the platform and observe the servo motors compensate for the movement.

## Key Learnings

- Interfacing sensors using I2C communication.
- Working with STM32 registers and peripheral configuration.
- Processing accelerometer and gyroscope data.
- Understanding sensor calibration and orientation estimation.
- Implementing complementary filters.
- Configuring timers and PWM signals for servo control.
- Developing and debugging a real-time embedded system.

## Future Improvements

- Implement PID-based stabilization for improved response.
- Explore Kalman filtering for orientation estimation.
- Improve mechanical design and servo positioning.
- Optimize stabilization response and reduce jitter.
