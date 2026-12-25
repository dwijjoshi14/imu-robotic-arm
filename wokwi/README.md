# IMU Robotic Arm: Wokwi circuit

Real, runnable Wokwi build of the IMU robotic arm on an STM32F103C8T6 Blue Pill
with an MPU6050 and three SG90 servos.

![IMU arm running in Wokwi with roll 56.3 and base 146](simulation.png)

## What this firmware is

The repository source at `src/main.cpp` is currently a 286 byte blink sketch and
`platformio.ini` is empty, so this Wokwi build is the first working reference
firmware for the design. The pin map is also new: the repo had no wiring file.

The Wokwi build keeps the architecture from the README:

| Step | Rate | What it does |
|---|---|---|
| Sensor step | 200 Hz | Reads 14 raw accel and gyro bytes from the MPU6050 and queues the sample |
| Filter step | per sample | Complementary filter (tau 0.10 s, +/-2 g, +/-250 deg/s, 0.6 deg/s gyro deadband) |
| Servo step | 50 Hz | Clamps roll and pitch to +/-60 deg, maps them to three servos with a 90 deg/s slew limit |

**Scheduling note:** Wokwi's STM32F103 model does not run the standard
STM32duino FreeRTOS task switch. A minimal FreeRTOS task created fine but never
ran after `vTaskStartScheduler()`. So the Wokwi sketch runs the same three steps
from `loop()` on a millisecond timer. It keeps a ring buffer of 8 raw samples and
hands over only the newest angle pair, matching the FreeRTOS queue depths in the
original design. The repo still targets FreeRTOS on real hardware.

The servo angle map is a demo choice until the arm geometry is built: base is
90 + roll, shoulder is 90 + pitch, elbow is 90 + 0.5 x (pitch + roll). Change
`servoStep()` to match the real arm.

## Run it in Wokwi

[![Run in Wokwi](https://img.shields.io/badge/Wokwi-Run%20the%20arm-0091DD?style=flat-square)](https://wokwi.com/projects/484357180806489089)

**Run the public project:** https://wokwi.com/projects/484357180806489089

This is a real Wokwi circuit you can press play on. Open the link and press the
green Start button; the wiring and sketch are already loaded.

To run the same files yourself in a blank Wokwi project:

1. Open a Blue Pill project in Wokwi, for example the STM32 servo sample:
   https://wokwi.com/projects/442320084347961345
2. Paste `sketch.ino` into the `.ino` tab and `diagram.json` into the diagram tab.
3. Open the file menu (the three dots next to the tabs) and upload `libraries.txt`.
   It lists `Servo`; `Wire` ships with the STM32 Arduino core.
4. Press the green Start button.

Click the MPU6050 part and change `accelX`, `accelY`, `rotationX` or `rotationY`
while it runs. The serial monitor prints roll, pitch and the three servo angles
every 500 ms.

| MPU6050 input | Filter output | Servo output |
|---|---|---|
| accelX 2 g, accelZ 1 g | roll 0.0, pitch -63.4 | base 90, shoulder 30, elbow 60 |
| accelX 0 g, accelY 1.5 g, accelZ 1 g | roll 56.3, pitch 0.0 | base 146, shoulder 90, elbow 118 |
| accelX 0 g, accelY 0 g, accelZ 1 g | roll 0.0, pitch 0.0 | base 90, shoulder 90, elbow 90 |

For Wokwi for VS Code or the Wokwi CLI, build the sketch first
(`arduino-cli compile --fqbn STMicroelectronics:stm32:GenF1:pnum=BLUEPILL_F103C8 --output-dir build .`)
and point `wokwi.toml` at the output.

## Wiring

| Part | Pin | Blue Pill |
|---|---|---|
| MPU6050 | SDA | PB7 |
| MPU6050 | SCL | PB6 |
| MPU6050 | VCC, GND | 3V3, GND |
| Base servo | PWM | PA6 (TIM3 CH1) |
| Shoulder servo | PWM | PA7 (TIM3 CH2) |
| Elbow servo | PWM | PB0 (TIM3 CH3) |
| All servos | V+ | 5V |
| All servos | GND | GND |
| Serial monitor | RX, TX | PA9 (TX), PA10 (RX) |

PA9 and PA10 stay free for the serial monitor, and the I2C pins PB6 and PB7 do
not overlap the servo timers.

## Notes on the simulation

- The MPU6050 address is 0x68. The sketch reads WHO_AM_I, wakes the sensor and
  sets the DLPF, gyro range and accel range.
- The I2C read sends a STOP before `requestFrom`. The STM32duino I2C path in
  Wokwi hangs on `endTransmission(false)` (repeated START).
- The sketch uses `Servo` from Library Manager. There is no RTOS library in the
  Wokwi build; see the scheduling note above.
- This is a simulation, not a physical arm test. Servo calibration, end stops
  and the FreeRTOS build for the board are still to do.

## Portfolio

Story page: https://dwijjoshi14.github.io/#/work/imu-robotic-arm
