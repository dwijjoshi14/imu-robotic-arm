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

## Run it online in Wokwi

A real, runnable Wokwi circuit lives in [`wokwi/`](wokwi/). It runs on the STM32F103C8T6 Blue Pill with an MPU6050, three SG90 servos and the serial monitor.

[![IMU arm running in Wokwi](wokwi/simulation.png)](wokwi/README.md)

Since `src/main.cpp` is currently a 286 byte blink sketch and `platformio.ini` is empty, `wokwi/sketch.ino` is the first working reference firmware for the design. It implements the 200 Hz sensor step, the complementary filter and the 50 Hz servo step, with a raw ring buffer of 8 samples and a newest angle handoff.

[![Run in Wokwi](https://img.shields.io/badge/Wokwi-Run%20the%20arm-0091DD?style=flat-square)](https://wokwi.com/projects/484357180806489089)

**Run it in Wokwi:** https://wokwi.com/projects/484357180806489089

This is a real Wokwi circuit you can press play on. It runs on an STM32F103C8T6 Blue Pill with an MPU6050 and three SG90 servos. Open the link and press the green Start button.

**What to try:**
1. Press Start, then click the MPU6050 part and change `accelX`, `accelY`, `rotationX` or `rotationY`.
2. The arm follows and the serial monitor prints roll, pitch and servo angles.
3. The same files are in [`wokwi/`](wokwi/) if you want to run them in Wokwi for VS Code or the Wokwi CLI.

**What was verified in Wokwi:**
- `accelX 2 g`: serial shows `roll 0.0 pitch -63.4 | base 90 shoulder 30 elbow 60`.
- `accelY 1.5 g`: serial shows `roll 56.3 pitch -0.0 | base 146 shoulder 90 elbow 118`.
- The sketch compiles for the Blue Pill in Arduino CLI (31,048 bytes flash, 1,936 bytes RAM).

**Honest notes:**
- Wokwi's STM32F103 model does not run the standard STM32duino FreeRTOS task switch (a minimal task is created but never runs after `vTaskStartScheduler()`). The Wokwi build therefore runs the same three steps from `loop()` on a millisecond timer. The repo still targets FreeRTOS on real hardware.
- The repo had no pin map, so the Wokwi build chooses one: MPU6050 SCL PB6 / SDA PB7 / VCC 3V3; servos base PA6, shoulder PA7, elbow PB0 with V+ on 5V; serial PA9 TX / PA10 RX.
- The servo angle map is a demo choice until the arm geometry is built. See [`wokwi/README.md`](wokwi/README.md) for the wiring table and notes.

Portfolio story: [IMU Robotic Arm](https://dwijjoshi14.github.io/#/work/imu-robotic-arm)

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
