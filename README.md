# IMU Robotic Arm Controller

Tilt an MPU-6050 in your hand and a three joint servo arm follows the
motion. An STM32F103 reads the IMU at 200 Hz, a complementary filter
turns accelerometer and gyro readings into roll and pitch, and three
SG90 servos track the tilt at 50 Hz. The firmware is split into three
FreeRTOS tasks so sensor timing, filtering and servo output each keep
their own rate.

![Platform](https://img.shields.io/badge/Platform-STM32F103-03234B?style=flat-square&logo=stmicroelectronics&logoColor=white)
![RTOS](https://img.shields.io/badge/RTOS-FreeRTOS-003366?style=flat-square)
![Language](https://img.shields.io/badge/Language-C%2B%2B-00599C?style=flat-square&logo=cplusplus&logoColor=white)

The arm itself is modelled in CAD: the articulated arm, pedestal, joint
housings and gripper are on the
[project story page](https://dwijjoshi14.github.io/#/work/imu-robotic-arm)
as an interactive 3D model. This repo holds the controller: firmware,
wiring schematic, filter simulation and bring-up procedure.

## How it works

```
ImuTask (I2C, 200 Hz)     raw accel + gyro, queue depth 8
        |
FilterTask                complementary filter, newest roll/pitch kept
        |
ServoTask (PWM, 50 Hz)    tilt to joint map, slew limit, 3x SG90
```

- **Complementary filter**, tau 0.10 s. The gyro carries fast motion,
  the accelerometer pulls the estimate back so drift cannot build up.
  A 0.6 deg/s gyro deadband keeps a still hand still.
- **Servo map**: roll swings the base, pitch raises the shoulder, and
  the elbow follows the average of the two so the forearm stays roughly
  level with the hand. Tilt is clamped to +/-60 degrees and every joint
  keeps a margin from its mechanical ends.
- **Slew limit** of 90 deg/s, so a fast gesture moves the arm smoothly
  instead of snapping it to the new pose in one servo frame.
- The angle math lives in [`include/imu_filter.h`](include/imu_filter.h)
  and is shared by the firmware, the Wokwi build and the host tests.

## Simulation results

`tools/simulate_filter.py` drives the exact firmware filter with a
simulated hand motion (roll swinging +/-35 degrees, pitch +/-25
degrees), sensor noise, a constant gyro bias and MPU-6050 register
quantization. Measured from that run, in
[`docs/simulation_results.json`](docs/simulation_results.json):

| Metric | Value |
|---|---|
| Roll RMSE | 0.147 degrees |
| Pitch RMSE | 0.122 degrees |
| Worst roll error | 0.412 degrees |
| Worst pitch error | 0.750 degrees |

![Filter simulation: true and filtered tilt, error, and servo angles](docs/filter_simulation.png)

## Wiring

![Wiring schematic: MPU-6050, Blue Pill and three SG90 servos](docs/wiring.png)

| Part | Pin | Blue Pill |
|---|---|---|
| MPU-6050 | SCL, SDA | PB6, PB7 (I2C1, 400 kHz, address 0x68) |
| MPU-6050 | VCC, GND, AD0 | 3V3, GND, GND |
| Base servo | PWM | PA6 (TIM3 CH1) |
| Shoulder servo | PWM | PA7 (TIM3 CH2) |
| Elbow servo | PWM | PB0 (TIM3 CH3) |
| Servos | V+, GND | 5 V BEC rail, common ground |
| Serial telemetry | TX, RX | PA9, PA10 at 115200 baud |

Servo power comes from its own 5 V rail with a bulk capacitor at the
servo connector, so servo current spikes stay off the Blue Pill supply.
The bring-up and calibration procedure is in
[`docs/bringup.md`](docs/bringup.md).

## Run it in Wokwi

[![Run in Wokwi](https://img.shields.io/badge/Wokwi-Run%20the%20arm-0091DD?style=flat-square)](https://wokwi.com/projects/484357180806489089)

**Run it in Wokwi:** https://wokwi.com/projects/484357180806489089

Press the green Start button, click the MPU6050 part and change
`accelX`, `accelY`, `rotationX` or `rotationY`. The servos follow and
the serial monitor prints roll, pitch and the three servo angles. The
Wokwi build runs the same sensor, filter and servo steps from `loop()`
on a millisecond timer, because the Wokwi STM32 model does not switch
FreeRTOS tasks; timing, filter constants and the servo map match the
firmware in `src/`.

[![IMU arm running in Wokwi](wokwi/simulation.png)](https://wokwi.com/projects/484357180806489089)

- `accelX 2 g`: serial shows `roll 0.0 pitch -63.4 | base 90 shoulder 30 elbow 60`.
- `accelY 1.5 g`: serial shows `roll 56.3 pitch -0.0 | base 146 shoulder 90 elbow 118`.

## Build, test, flash

```bash
# Host tests for the filter and servo map, run with any C++17 compiler
g++ -std=c++17 -Iinclude test/test_filter.cpp -o /tmp/test_filter
/tmp/test_filter        # 21 checks, 0 failures

# Firmware for the Blue Pill
pio run -e bluepill -t upload
pio device monitor      # 115200 baud telemetry
```

## Repository layout

```
include/imu_filter.h    filter, servo map and slew limit (shared math)
src/main.cpp            FreeRTOS firmware: ImuTask, FilterTask, ServoTask
test/test_filter.cpp    host tests for the shared math
tools/simulate_filter.py  filter simulation and wiring schematic
docs/                   figures, simulation results, bring-up procedure
wokwi/                  runnable Wokwi circuit and reference sketch
platformio.ini          Blue Pill build configuration
```

Story page: https://dwijjoshi14.github.io/#/work/imu-robotic-arm ·
Portfolio: https://dwijjoshi14.github.io/

## CAD model and simulation

![Simulation](docs/simulation.gif)

CAD modelled and simulation tested: roll RMSE 0.147 degrees and pitch RMSE 0.122 degrees in filter simulation. The portfolio CAD model is in [`cad/`](cad/): a parametric CadQuery assembly with 93 named parts and 44,676 triangles ([`imu-robotic-arm.glb`](cad/imu-robotic-arm.glb), [`imu-robotic-arm.step.gz`](cad/imu-robotic-arm.step.gz)), designed, modelled and validated against its intended extents of 521.5 x 220 x 709.43 mm.
