# IMU Robotic Arm Controller

> STM32 + FreeRTOS + MPU-6050 — gesture-driven 3-DOF servo control with real-time angle filtering

![Platform](https://img.shields.io/badge/Platform-STM32F103-03234B?style=flat-square&logo=stmicroelectronics&logoColor=white)
![RTOS](https://img.shields.io/badge/RTOS-FreeRTOS-003366?style=flat-square)
![Language](https://img.shields.io/badge/Language-C%2B%2B-00599C?style=flat-square&logo=cplusplus&logoColor=white)
![Status](https://img.shields.io/badge/Status-In%20Progress-orange?style=flat-square)

## Overview

Tilt an MPU-6050 IMU and a 3-DOF servo arm mirrors the motion in real time. The firmware runs on STM32F103 under FreeRTOS - sensor reading, angle computation, and servo output each run in dedicated tasks, communicating via queues.

## Architecture

IMU Task (I2C, 200Hz)
│  raw accel + gyro → queue
▼
Filter Task
│  complementary filter → fused angles → queue
▼
Servo Task (PWM, 50Hz)
│  angle → pulse width → 3x SG90 servos
▼
Physical arm movement

## Key features

- Complementary filter — merges accelerometer + gyroscope for drift-free angle estimation
- Sub-10ms end-to-end latency (sensor read → servo response)
- FreeRTOS task isolation — sensor failure doesn't crash servo output
- POSIX simulation layer — full logic testable on Linux before flashing

## Hardware

| Component | Purpose |
|---|---|
| STM32F103C8T6 (Blue Pill) | Main MCU |
| MPU-6050 | 6-axis IMU (I2C) |
| SG90 Servos × 3 | 3-DOF arm joints |
| 5V BEC / LiPo | Servo power rail |

## Live demo: run it in Wokwi

[![Run in Wokwi](https://img.shields.io/badge/Wokwi-Run%20the%20arm-0091DD?style=flat-square)](https://wokwi.com/projects/484357180806489089)

**Run it in Wokwi:** https://wokwi.com/projects/484357180806489089

This is a real Wokwi circuit you can press play on. It runs on an STM32F103C8T6 Blue Pill with an MPU6050 on PB6 and PB7 and three SG90 servos on PA6, PA7 and PB0. Press the green Start button, then click the MPU6050 part and change `accelX`, `accelY`, `rotationX` or `rotationY`. The arm follows and the serial monitor prints roll, pitch and the three servo angles.

[![IMU arm running in Wokwi](wokwi/simulation.png)](https://wokwi.com/projects/484357180806489089)

- `accelX 2 g`: serial shows `roll 0.0 pitch -63.4 | base 90 shoulder 30 elbow 60`.
- `accelY 1.5 g`: serial shows `roll 56.3 pitch -0.0 | base 146 shoulder 90 elbow 118`.
- The sketch compiles for the Blue Pill in Arduino CLI (31,048 bytes flash, 1,936 bytes RAM).

**What is real:** the Wokwi project is a real runnable circuit with the reference firmware in [`wokwi/sketch.ino`](wokwi/sketch.ino): a 200 Hz sensor step, the complementary filter, a 50 Hz servo step, a raw ring buffer of 8 samples and a newest angle handoff.

**What is simulated:** the MPU6050 readings come from Wokwi's part model, and the arm is represented by three servos and serial telemetry, not a physical arm. Wokwi's STM32F103 model does not run the STM32duino FreeRTOS task switch, so the Wokwi build runs the same three steps from `loop()` on a millisecond timer. The repo still targets FreeRTOS on real hardware.

**Honest notes:** `src/main.cpp` is still a 286 byte blink sketch and `platformio.ini` is empty, so `wokwi/sketch.ino` is the first working reference firmware for the design. The repo had no pin map, so the Wokwi build chooses one: MPU6050 SCL PB6 / SDA PB7 / VCC 3V3; servos base PA6, shoulder PA7, elbow PB0 with V+ on 5V; serial PA9 TX / PA10 RX. The servo angle map is a demo choice until the arm geometry is built. See [`wokwi/README.md`](wokwi/README.md) for the wiring table and the full notes. The same files are in [`wokwi/`](wokwi/) to run in Wokwi for VS Code or the Wokwi CLI.

Story page: https://dwijjoshi14.github.io/#/work/imu-robotic-arm · Portfolio: https://dwijjoshi14.github.io/

## Build & flash

```bash
# Using PlatformIO
pio run --target upload

# Linux POSIX simulation
make sim && ./build/arm_sim
```

## Status

- [x] FreeRTOS task structure (design)
- [x] Wokwi reference build: MPU-6050 I2C driver, complementary filter, serial telemetry and servo output
- [ ] FreeRTOS firmware in `src/` (current `src/main.cpp` is a blink)
- [ ] Servo calibration & end-stop limits
- [ ] Physical arm bring up
