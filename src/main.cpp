// IMU robotic arm firmware: STM32F103C8T6 (Blue Pill), MPU-6050, 3x SG90.
//
// Three FreeRTOS tasks, one job each:
//   ImuTask    200 Hz  reads the MPU-6050 over I2C1, queues raw samples
//   FilterTask event   complementary filter, keeps the newest roll/pitch
//   ServoTask  50 Hz   tilt to joint map, slew limit, PWM out
//
// Wiring (docs/wiring.png): MPU-6050 SCL PB6, SDA PB7, VCC 3V3, address
// 0x68. Servos base PA6, shoulder PA7, elbow PB0 (TIM3 channels 1 to 3),
// powered from the 5 V servo rail with a common ground. Serial telemetry
// on USART1, PA9 TX and PA10 RX.
//
// The angle math lives in include/imu_filter.h and is covered by the host
// tests in test/test_filter.cpp. The Wokwi reference build in wokwi/ runs
// the same steps from loop() because the Wokwi STM32 model does not switch
// FreeRTOS tasks; the timing, filter and servo map are identical.
#include <Arduino.h>
#include <STM32FreeRTOS.h>
#include <Servo.h>
#include <Wire.h>

#include "imu_filter.h"

namespace {

constexpr uint8_t kMpuAddr = 0x68;
constexpr uint8_t kRegWhoAmI = 0x75;
constexpr uint8_t kRegPwrMgmt1 = 0x6B;
constexpr uint8_t kRegConfig = 0x1A;
constexpr uint8_t kRegGyroConfig = 0x1B;
constexpr uint8_t kRegAccelConfig = 0x1C;
constexpr uint8_t kRegAccelXoutH = 0x3B;

constexpr uint32_t kImuPeriodMs = 5;     // 200 Hz
constexpr uint32_t kServoPeriodMs = 20;  // 50 Hz
constexpr UBaseType_t kRawQueueDepth = 8;

QueueHandle_t raw_queue = nullptr;
QueueHandle_t angle_queue = nullptr;  // depth 1, newest angle wins
volatile bool imu_ready = false;

bool mpu_write(uint8_t reg, uint8_t value) {
  Wire.beginTransmission(kMpuAddr);
  Wire.write(reg);
  Wire.write(value);
  return Wire.endTransmission(true) == 0;
}

bool mpu_read(uint8_t reg, uint8_t* buf, uint8_t len) {
  Wire.beginTransmission(kMpuAddr);
  Wire.write(reg);
  if (Wire.endTransmission(true) != 0) return false;
  if (Wire.requestFrom(kMpuAddr, len) != len) return false;
  for (uint8_t i = 0; i < len; i++) buf[i] = Wire.read();
  return true;
}

bool mpu_begin() {
  uint8_t who = 0;
  if (!mpu_read(kRegWhoAmI, &who, 1)) return false;
  if (who != 0x68 && who != 0x72) return false;
  // Wake up on the gyro X PLL clock, 44 Hz DLPF, +/-250 deg/s, +/-2 g.
  // These ranges are what imu_filter.h scales for.
  if (!mpu_write(kRegPwrMgmt1, 0x01)) return false;
  if (!mpu_write(kRegConfig, 0x03)) return false;
  if (!mpu_write(kRegGyroConfig, 0x00)) return false;
  if (!mpu_write(kRegAccelConfig, 0x00)) return false;
  delay(50);
  return true;
}

void imu_task(void*) {
  TickType_t last_wake = xTaskGetTickCount();
  for (;;) {
    vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(kImuPeriodMs));
    if (!imu_ready) continue;
    uint8_t raw[14];
    if (!mpu_read(kRegAccelXoutH, raw, 14)) continue;
    imu::RawSample sample;
    sample.ax = (int16_t)((raw[0] << 8) | raw[1]);
    sample.ay = (int16_t)((raw[2] << 8) | raw[3]);
    sample.az = (int16_t)((raw[4] << 8) | raw[5]);
    sample.gx = (int16_t)((raw[8] << 8) | raw[9]);
    sample.gy = (int16_t)((raw[10] << 8) | raw[11]);
    sample.gz = (int16_t)((raw[12] << 8) | raw[13]);
    // A full queue drops the new sample: stale tilt is worse than a
    // skipped frame for a gesture input.
    xQueueSend(raw_queue, &sample, 0);
  }
}

void filter_task(void*) {
  imu::ComplementaryFilter filter;
  imu::RawSample sample;
  for (;;) {
    if (xQueueReceive(raw_queue, &sample, portMAX_DELAY) != pdTRUE) continue;
    const imu::Angles angles = filter.update(sample, kImuPeriodMs / 1000.0f);
    xQueueOverwrite(angle_queue, &angles);
  }
}

void servo_task(void*) {
  Servo base, shoulder, elbow;
  base.attach(PA6);
  shoulder.attach(PA7);
  elbow.attach(PB0);
  float base_now = 90.0f, shoulder_now = 90.0f, elbow_now = 90.0f;
  base.write(90);
  shoulder.write(90);
  elbow.write(90);

  const float max_step = imu::kServoSlewDps * (kServoPeriodMs / 1000.0f);
  TickType_t last_wake = xTaskGetTickCount();
  uint32_t last_print_ms = 0;
  for (;;) {
    vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(kServoPeriodMs));
    imu::Angles angles;
    if (xQueuePeek(angle_queue, &angles, 0) != pdTRUE) continue;
    const imu::ServoTargets target = imu::servo_targets(angles);
    base_now = imu::slew(base_now, target.base_deg, max_step);
    shoulder_now = imu::slew(shoulder_now, target.shoulder_deg, max_step);
    elbow_now = imu::slew(elbow_now, target.elbow_deg, max_step);
    base.write((int)(base_now + 0.5f));
    shoulder.write((int)(shoulder_now + 0.5f));
    elbow.write((int)(elbow_now + 0.5f));

    if (millis() - last_print_ms >= 500) {
      last_print_ms = millis();
      Serial.print("roll ");
      Serial.print(angles.roll_deg, 1);
      Serial.print(" pitch ");
      Serial.print(angles.pitch_deg, 1);
      Serial.print(" | base ");
      Serial.print(base_now, 0);
      Serial.print(" shoulder ");
      Serial.print(shoulder_now, 0);
      Serial.print(" elbow ");
      Serial.println(elbow_now, 0);
    }
  }
}

}  // namespace

void setup() {
  Serial.begin(115200);
  pinMode(PC13, OUTPUT);
  digitalWrite(PC13, HIGH);  // Blue Pill LED is active low

  Wire.setSCL(PB6);
  Wire.setSDA(PB7);
  Wire.begin();
  Wire.setClock(400000);
  for (int attempt = 0; attempt < 10 && !imu_ready; attempt++) {
    imu_ready = mpu_begin();
    if (!imu_ready) delay(200);
  }
  Serial.println(imu_ready ? "MPU6050 ready at 0x68"
                           : "MPU6050 not found: check SDA PB7 and SCL PB6");

  raw_queue = xQueueCreate(kRawQueueDepth, sizeof(imu::RawSample));
  angle_queue = xQueueCreate(1, sizeof(imu::Angles));
  xTaskCreate(imu_task, "imu", 256, nullptr, 3, nullptr);
  xTaskCreate(filter_task, "filter", 256, nullptr, 2, nullptr);
  xTaskCreate(servo_task, "servo", 384, nullptr, 2, nullptr);
  vTaskStartScheduler();
}

void loop() {
  // The scheduler owns the CPU from here.
}
