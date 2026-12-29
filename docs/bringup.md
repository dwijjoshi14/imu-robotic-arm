# Bring-up and calibration procedure

The sequence for putting the controller on the arm, in order. Each step
has a pass condition before moving on, so a wiring fault is found at
the step that causes it instead of at the end.

## 1. Power and ground

- Blue Pill powered over USB or its 5 V pin. MPU-6050 VCC on the 3V3
  rail, AD0 tied to GND for address 0x68.
- Servos on the separate 5 V BEC rail, bulk capacitor across the servo
  connector, BEC ground tied to Blue Pill ground.
- Pass: 3V3 rail measures 3.3 V, servo rail measures 5 V, grounds are
  common.

## 2. I2C check

- Flash the firmware (`pio run -e bluepill -t upload`) and open the
  serial monitor at 115200 baud.
- Pass: the monitor prints `MPU6050 ready at 0x68`. If it prints the
  not-found message, check SDA on PB7, SCL on PB6 and the 4.7k pull-ups
  to 3V3 before anything else.

## 3. Sensor orientation

- Hold the IMU level and still. Pass: roll and pitch both read within
  about a degree of zero in the telemetry line.
- Roll the IMU to the right: roll increases. Pitch the nose down:
  pitch increases. If a sign is flipped, the IMU is mounted rotated;
  note the mounting and flip that axis in `imu_filter.h` rather than
  rewiring.

## 4. Servo centring, one joint at a time

- Connect the base servo only, with the horn off. Power up: the
  firmware writes 90 degrees, so fit the horn pointing straight ahead.
- Repeat for shoulder (horn level) and elbow (forearm level), one at a
  time so a swapped PWM lead is obvious.
- Pass: with the IMU level, all three joints sit at their centre pose
  and the telemetry reads `base 90 shoulder 90 elbow 90`.

## 5. Range and end stops

- Tilt slowly to the +/-60 degree clamp in roll, then pitch, then
  both together. The map keeps base within 30 to 150 degrees, shoulder
  20 to 160 and elbow 15 to 165.
- Pass: no joint buzzes against a mechanical stop at any corner. If a
  joint reaches its stop early, narrow that joint's clamp in
  `servo_targets()` and rerun the host tests.

## 6. Tracking check

- Swing the IMU in a slow figure eight. Pass: the arm follows without
  jitter at rest, lag you can feel, or steps in the motion. The filter
  simulation puts tracking error at 0.147 degrees RMSE in roll and
  0.122 degrees in pitch under noise and gyro bias
  (`docs/simulation_results.json`), so visible lag points at the slew
  limit or a loose horn, not the filter.
- Leave the IMU still for a minute. Pass: roll and pitch hold steady,
  which confirms the deadband and accelerometer correction are keeping
  gyro drift out.
