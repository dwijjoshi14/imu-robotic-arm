// Complementary filter and servo mapping for the IMU robotic arm.
//
// This header is the single source for the angle math. The STM32 firmware
// in src/main.cpp, the Wokwi reference sketch and the host tests in test/
// all use these same equations, so a change here is checked everywhere.
//
// Sensor setup the constants assume (set in the firmware init):
//   accelerometer +/-2 g    -> 16384 LSB/g
//   gyroscope     +/-250 dps -> 131 LSB/(deg/s)
#pragma once

#include <math.h>
#include <stdint.h>

namespace imu {

constexpr float kAccelScaleLsbPerG = 16384.0f;
constexpr float kGyroScaleLsbPerDps = 131.0f;
constexpr float kFilterTauS = 0.10f;      // complementary filter time constant
constexpr float kGyroDeadbandDps = 0.6f;  // below this the gyro reads as still
constexpr float kServoSlewDps = 90.0f;    // fastest a joint target may move
constexpr float kTiltLimitDeg = 60.0f;    // tilt the servo map accepts

struct RawSample {
  int16_t ax, ay, az;
  int16_t gx, gy, gz;
};

struct Angles {
  float roll_deg;
  float pitch_deg;
};

inline float clampf(float value, float low, float high) {
  if (value < low) return low;
  if (value > high) return high;
  return value;
}

// Move current toward target by at most max_step. This is what keeps a
// fast hand movement from snapping the arm to a new pose in one servo frame.
inline float slew(float current, float target, float max_step) {
  const float diff = target - current;
  if (diff > max_step) return current + max_step;
  if (diff < -max_step) return current - max_step;
  return target;
}

class ComplementaryFilter {
 public:
  // Feed one raw sample taken dt_s after the previous one. The first sample
  // primes the estimate from the accelerometer so the arm starts at the
  // measured tilt instead of swinging up from zero.
  Angles update(const RawSample& sample, float dt_s) {
    const float ax = sample.ax / kAccelScaleLsbPerG;
    const float ay = sample.ay / kAccelScaleLsbPerG;
    const float az = sample.az / kAccelScaleLsbPerG;
    float gx = sample.gx / kGyroScaleLsbPerDps;
    float gy = sample.gy / kGyroScaleLsbPerDps;
    if (fabsf(gx) < kGyroDeadbandDps) gx = 0.0f;
    if (fabsf(gy) < kGyroDeadbandDps) gy = 0.0f;

    constexpr float kRadToDeg = 57.2957795f;
    const float roll_acc = atan2f(ay, az) * kRadToDeg;
    const float pitch_acc =
        atan2f(-ax, sqrtf(ay * ay + az * az)) * kRadToDeg;

    if (!primed_) {
      roll_ = roll_acc;
      pitch_ = pitch_acc;
      primed_ = true;
    } else {
      // alpha near 1 trusts the gyro integration; the accelerometer term
      // pulls the estimate back so gyro drift cannot accumulate.
      const float alpha = kFilterTauS / (kFilterTauS + dt_s);
      roll_ = alpha * (roll_ + gx * dt_s) + (1.0f - alpha) * roll_acc;
      pitch_ = alpha * (pitch_ + gy * dt_s) + (1.0f - alpha) * pitch_acc;
    }
    return {roll_, pitch_};
  }

  bool primed() const { return primed_; }

 private:
  float roll_ = 0.0f;
  float pitch_ = 0.0f;
  bool primed_ = false;
};

struct ServoTargets {
  float base_deg;
  float shoulder_deg;
  float elbow_deg;
};

// Tilt to joint map. Roll swings the base, pitch raises the shoulder, and
// the elbow follows the average so the forearm stays roughly level with
// the hand. Each joint keeps a margin from its mechanical ends.
inline ServoTargets servo_targets(Angles angles) {
  const float roll = clampf(angles.roll_deg, -kTiltLimitDeg, kTiltLimitDeg);
  const float pitch = clampf(angles.pitch_deg, -kTiltLimitDeg, kTiltLimitDeg);
  return {clampf(90.0f + roll, 30.0f, 150.0f),
          clampf(90.0f + pitch, 20.0f, 160.0f),
          clampf(90.0f + 0.5f * (pitch + roll), 15.0f, 165.0f)};
}

}  // namespace imu
