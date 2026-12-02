
# STM32 Mobile Robot – PID Control

## 1. Project Overview

Development of a two-wheel differential-drive mobile robot using an STM32 microcontroller. The robot uses encoder feedback and PID control to achieve accurate motion control.

## 2. Objectives

- Implement closed-loop motor control.
- Control robot rotation and forward displacement.
- Measure wheel movement using rotary encoders.
- Improve positioning accuracy using PID regulation.

## 3. Hardware

- STM32 NUCLEO-F446RE
- L298N motor driver
- Two DC motors with encoders
- Two-wheel mobile robot chassis
- OLED display SSD1306

## 4. Software & Technologies

- C / Embedded C
- STM32CubeIDE
- STM32 HAL
- PWM and hardware timers
- GPIO interrupts
- I2C communication
- PID control

## 5. Control Architecture

Encoder feedback → Position and speed calculation → PID controller → PWM generation → Motor driver → DC motors.

## 6. Performance

- Static error: less than 0.1% (under the tested conditions).
- Response time: approximately 1.2 seconds (under the tested conditions).
- Closed-loop control of rotation and forward motion.

## 7. Repository Structure

- Core/: STM32 application source code
- Drivers/: Peripheral and display drivers
- Documentation/: Architecture and technical documentation
- Images/: Robot photographs and experimental results

## 8. Author

Amine KHEDIMALLAH  
Electromechanical Engineering – Mechatronics  
ESPRIT – Tunisia
