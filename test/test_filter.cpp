// Host tests for include/imu_filter.h. Runs on the host:
//   g++ -std=c++17 -Iinclude test/test_filter.cpp -o /tmp/test_filter
//   /tmp/test_filter
#include <cmath>
#include <cstdio>

#include "imu_filter.h"

static int failures = 0;
static int checks = 0;

static void expect_near(const char* name, float got, float want, float tol) {
  checks++;
  if (std::fabs(got - want) > tol) {
    failures++;
    std::printf("FAIL %s: got %.4f want %.4f (tol %.4f)\n", name, got, want,
                tol);
  }
}

static void expect_true(const char* name, bool condition) {
  checks++;
  if (!condition) {
    failures++;
    std::printf("FAIL %s\n", name);
  }
}

// Raw sample for a board tilted roll/pitch degrees, gyro still.
static imu::RawSample tilted(float roll_deg, float pitch_deg, float gx_dps,
                             float gy_dps) {
  const float r = roll_deg * 3.14159265f / 180.0f;
  const float p = pitch_deg * 3.14159265f / 180.0f;
  imu::RawSample s;
  s.ax = (int16_t)(-std::sin(p) * imu::kAccelScaleLsbPerG);
  s.ay = (int16_t)(std::sin(r) * std::cos(p) * imu::kAccelScaleLsbPerG);
  s.az = (int16_t)(std::cos(r) * std::cos(p) * imu::kAccelScaleLsbPerG);
  s.gx = (int16_t)(gx_dps * imu::kGyroScaleLsbPerDps);
  s.gy = (int16_t)(gy_dps * imu::kGyroScaleLsbPerDps);
  s.gz = 0;
  return s;
}

int main() {
  constexpr float dt = 0.005f;  // 200 Hz sensor step

  // Level board reads level, and the first sample primes the filter.
  {
    imu::ComplementaryFilter f;
    imu::Angles a = f.update(tilted(0, 0, 0, 0), dt);
    expect_near("level roll", a.roll_deg, 0.0f, 0.05f);
    expect_near("level pitch", a.pitch_deg, 0.0f, 0.05f);
    expect_true("primed after first sample", f.primed());
  }

  // A held tilt converges to the accelerometer angle.
  {
    imu::ComplementaryFilter f;
    imu::Angles a{0, 0};
    for (int i = 0; i < 400; i++) a = f.update(tilted(30, -20, 0, 0), dt);
    expect_near("held roll 30", a.roll_deg, 30.0f, 0.1f);
    expect_near("held pitch -20", a.pitch_deg, -20.0f, 0.1f);
  }

  // Step response follows the tau = 0.10 s design: after one time
  // constant the estimate covers about 63 percent of a 30 degree step.
  {
    imu::ComplementaryFilter f;
    f.update(tilted(0, 0, 0, 0), dt);
    imu::Angles a{0, 0};
    for (int i = 0; i < 20; i++) a = f.update(tilted(30, 0, 0, 0), dt);
    expect_near("63 percent at tau", a.roll_deg, 30.0f * 0.632f, 1.0f);
  }

  // Gyro integration carries the estimate through a fast move: with the
  // accelerometer still level, 90 deg/s for 0.1 s reads close to 9 degrees
  // before the accelerometer term pulls it back.
  {
    imu::ComplementaryFilter f;
    f.update(tilted(0, 0, 0, 0), dt);
    imu::Angles a{0, 0};
    for (int i = 0; i < 20; i++) a = f.update(tilted(0, 0, 90, 0), dt);
    expect_true("gyro carries the move", a.roll_deg > 5.0f && a.roll_deg < 9.5f);
  }

  // Gyro readings inside the deadband count as still.
  {
    imu::ComplementaryFilter f;
    f.update(tilted(0, 0, 0, 0), dt);
    imu::Angles a{0, 0};
    for (int i = 0; i < 200; i++) a = f.update(tilted(0, 0, 0.5f, -0.5f), dt);
    expect_near("deadband holds roll", a.roll_deg, 0.0f, 0.05f);
    expect_near("deadband holds pitch", a.pitch_deg, 0.0f, 0.05f);
  }

  // Servo map: centre, direction, and the joint margins.
  {
    imu::ServoTargets t = imu::servo_targets({0, 0});
    expect_near("centre base", t.base_deg, 90.0f, 0.01f);
    expect_near("centre shoulder", t.shoulder_deg, 90.0f, 0.01f);
    expect_near("centre elbow", t.elbow_deg, 90.0f, 0.01f);

    t = imu::servo_targets({60, 60});
    expect_near("full tilt base margin", t.base_deg, 150.0f, 0.01f);
    expect_near("full tilt shoulder margin", t.shoulder_deg, 150.0f, 0.01f);
    expect_near("full tilt elbow", t.elbow_deg, 150.0f, 0.01f);

    t = imu::servo_targets({-90, -90});  // beyond the tilt limit, clamped
    expect_near("clamped base", t.base_deg, 30.0f, 0.01f);
    expect_near("clamped shoulder", t.shoulder_deg, 30.0f, 0.01f);
    expect_near("clamped elbow", t.elbow_deg, 30.0f, 0.01f);
  }

  // Slew limit: one 20 ms servo frame moves at most 1.8 degrees.
  expect_near("slew step", imu::slew(90, 150, 1.8f), 91.8f, 0.001f);
  expect_near("slew down", imu::slew(90, 30, 1.8f), 88.2f, 0.001f);
  expect_near("slew arrival", imu::slew(90, 91, 1.8f), 91.0f, 0.001f);

  std::printf("%d checks, %d failures\n", checks, failures);
  return failures == 0 ? 0 : 1;
}
