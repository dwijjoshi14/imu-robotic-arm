/*
 * IMU Robotic Arm: Wokwi reference firmware
 *
 * Board:  STM32F103C8T6 Blue Pill
 * Sensor: MPU6050 on I2C1 (SCL = PB6, SDA = PB7, address 0x68)
 * Servos: SG90 x3 on PWM
 *         base = PA6 (TIM3 CH1), shoulder = PA7 (TIM3 CH2), elbow = PB0 (TIM3 CH3)
 * Serial: USART1 TX = PA9, RX = PA10 (kept free for the serial monitor)
 *
 * This is the runnable Wokwi version of the design in the repo README:
 *   sensor step   reads accelerometer and gyro at 200 Hz
 *   filter step   runs a complementary filter and stores roll and pitch
 *   servo step    maps the angles to three SG90 servos at 50 Hz
 *
 * Scheduling note: the repo design targets FreeRTOS on real hardware. Wokwi's
 * STM32F103 model does not run the standard STM32duino FreeRTOS task switch
 * (no task starts after vTaskStartScheduler), so this build runs the same three
 * steps from loop() with a millisecond timer. The raw queue is a ring buffer
 * of 8 samples, and the angle handoff keeps only the newest pair, matching the
 * queue depth used in the original design. The timing, filter and servo map
 * are the same.
 *
 * The repo firmware is still in progress, so this is the first working reference.
 * The repo had no pin map, so the pins above are the choice for this Wokwi build.
 * The angle to joint map is also a demo choice; change servoStep() after the arm
 * geometry is built. See README.md in this folder for the wiring table.
 *
 * In Wokwi: press Run, then click the MPU6050 part and change accelX / accelY /
 * rotationX / rotationY while the simulation runs. The arm follows.
 */

#include <Arduino.h>
#include <Wire.h>
#include <Servo.h>
#include <math.h>

#define MPU_ADDR 0x68
#define REG_WHO_AM_I 0x75
#define REG_PWR_MGMT_1 0x6B
#define REG_CONFIG 0x1A
#define REG_GYRO_CONFIG 0x1B
#define REG_ACCEL_CONFIG 0x1C
#define REG_ACCEL_XOUT_H 0x3B

#define SDA_PIN PB7
#define SCL_PIN PB6
#define SERVO_BASE_PIN PA6
#define SERVO_SHOULDER_PIN PA7
#define SERVO_ELBOW_PIN PB0
#define LED_PIN PC13

#define IMU_PERIOD_US 5000UL    // 200 Hz sensor step
#define SERVO_PERIOD_MS 20UL    // 50 Hz servo step
#define RAW_QUEUE_DEPTH 8       // same depth as the FreeRTOS raw queue
#define FILTER_TAU_S 0.10f      // complementary filter time constant
#define GYRO_DEADBAND_DPS 0.6f
#define SERVO_SLEW_DPS 90.0f

struct ImuSample {
  int16_t ax;
  int16_t ay;
  int16_t az;
  int16_t gx;
  int16_t gy;
  int16_t gz;
};

struct AngleSample {
  float roll;
  float pitch;
};

static ImuSample rawQueue[RAW_QUEUE_DEPTH];
static uint8_t rawHead = 0;
static uint8_t rawTail = 0;
static uint8_t rawCount = 0;

static AngleSample latestAngles = { 0.0f, 0.0f };
static bool haveAngles = false;

static Servo baseServo;
static Servo shoulderServo;
static Servo elbowServo;
static volatile bool imuReady = false;

static float baseNow = 90.0f;
static float shoulderNow = 90.0f;
static float elbowNow = 90.0f;
static uint32_t lastPrintMs = 0;

static bool mpuWrite(uint8_t reg, uint8_t value) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  Wire.write(value);
  return Wire.endTransmission(true) == 0;
}

static bool mpuRead(uint8_t reg, uint8_t *buf, uint8_t len) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  // Use a STOP before requestFrom: the STM32duino I2C path in Wokwi hangs
  // on endTransmission(false), which sends a repeated START.
  if (Wire.endTransmission(true) != 0) return false;
  if (Wire.requestFrom((uint8_t)MPU_ADDR, len) != len) return false;
  for (uint8_t i = 0; i < len; i++) buf[i] = Wire.read();
  return true;
}

static bool mpuBegin() {
  uint8_t who = 0;
  if (!mpuRead(REG_WHO_AM_I, &who, 1)) return false;
  if (who != 0x68 && who != 0x72) return false;
  // Wake up, use the gyro X PLL as clock, 44 Hz DLPF, +/-250 deg/s, +/-2 g.
  if (!mpuWrite(REG_PWR_MGMT_1, 0x01)) return false;
  if (!mpuWrite(REG_CONFIG, 0x03)) return false;
  if (!mpuWrite(REG_GYRO_CONFIG, 0x00)) return false;
  if (!mpuWrite(REG_ACCEL_CONFIG, 0x00)) return false;
  delay(50);
  return true;
}

static float clampf(float value, float low, float high) {
  if (value < low) return low;
  if (value > high) return high;
  return value;
}

static float slew(float current, float target, float maxStep) {
  float diff = target - current;
  if (diff > maxStep) return current + maxStep;
  if (diff < -maxStep) return current - maxStep;
  return target;
}

/* 200 Hz: read the 14 raw bytes at 0x3B and queue one sample. */
static void readImuStep() {
  uint8_t raw[14];
  if (!imuReady || !mpuRead(REG_ACCEL_XOUT_H, raw, 14)) return;
  if (rawCount >= RAW_QUEUE_DEPTH) return;  // drop when full, like a queue of 8

  ImuSample sample;
  sample.ax = (int16_t)((raw[0] << 8) | raw[1]);
  sample.ay = (int16_t)((raw[2] << 8) | raw[3]);
  sample.az = (int16_t)((raw[4] << 8) | raw[5]);
  sample.gx = (int16_t)((raw[8] << 8) | raw[9]);
  sample.gy = (int16_t)((raw[10] << 8) | raw[11]);
  sample.gz = (int16_t)((raw[12] << 8) | raw[13]);

  rawQueue[rawHead] = sample;
  rawHead = (rawHead + 1) % RAW_QUEUE_DEPTH;
  rawCount++;
}

/* Runs for each raw sample: fuse accelerometer and gyro into two angles. */
static void filterStep() {
  static const float accelScale = 16384.0f;  // +/-2 g
  static const float gyroScale = 131.0f;     // +/-250 deg/s
  static const float radToDeg = 57.2957795f;
  static float roll = 0.0f;
  static float pitch = 0.0f;
  static bool primed = false;
  static uint32_t lastUs = 0;

  if (rawCount == 0) return;
  ImuSample sample = rawQueue[rawTail];
  rawTail = (rawTail + 1) % RAW_QUEUE_DEPTH;
  rawCount--;

  uint32_t nowUs = micros();
  float dt = (float)(nowUs - lastUs) / 1000000.0f;
  lastUs = nowUs;
  if (dt <= 0.0f || dt > 0.2f) dt = IMU_PERIOD_US / 1000000.0f;

  float ax = sample.ax / accelScale;
  float ay = sample.ay / accelScale;
  float az = sample.az / accelScale;
  float gx = sample.gx / gyroScale;
  float gy = sample.gy / gyroScale;
  if (fabsf(gx) < GYRO_DEADBAND_DPS) gx = 0.0f;
  if (fabsf(gy) < GYRO_DEADBAND_DPS) gy = 0.0f;

  float rollAcc = atan2f(ay, az) * radToDeg;
  float pitchAcc = atan2f(-ax, sqrtf(ay * ay + az * az)) * radToDeg;

  if (!primed) {
    roll = rollAcc;
    pitch = pitchAcc;
    primed = true;
  } else {
    float alpha = FILTER_TAU_S / (FILTER_TAU_S + dt);
    roll = alpha * (roll + gx * dt) + (1.0f - alpha) * rollAcc;
    pitch = alpha * (pitch + gy * dt) + (1.0f - alpha) * pitchAcc;
  }

  latestAngles.roll = roll;
  latestAngles.pitch = pitch;
  haveAngles = true;
}

/* 50 Hz: map the filtered tilt to three servo angles and write the PWM. */
static void servoStep() {
  float maxStep = SERVO_SLEW_DPS * (SERVO_PERIOD_MS / 1000.0f);
  uint32_t nowMs = millis();

  if (haveAngles) {
    float roll = clampf(latestAngles.roll, -60.0f, 60.0f);
    float pitch = clampf(latestAngles.pitch, -60.0f, 60.0f);

    // Demo map: tilt left/right moves the base, tilt forward/back moves the
    // shoulder and the elbow follows the average of the two angles.
    float baseTarget = clampf(90.0f + roll, 30.0f, 150.0f);
    float shoulderTarget = clampf(90.0f + pitch, 20.0f, 160.0f);
    float elbowTarget = clampf(90.0f + 0.5f * (pitch + roll), 15.0f, 165.0f);

    baseNow = slew(baseNow, baseTarget, maxStep);
    shoulderNow = slew(shoulderNow, shoulderTarget, maxStep);
    elbowNow = slew(elbowNow, elbowTarget, maxStep);

    baseServo.write((int)(baseNow + 0.5f));
    shoulderServo.write((int)(shoulderNow + 0.5f));
    elbowServo.write((int)(elbowNow + 0.5f));

    if (nowMs - lastPrintMs >= 500) {
      lastPrintMs = nowMs;
      Serial.print("roll ");
      Serial.print(latestAngles.roll, 1);
      Serial.print(" pitch ");
      Serial.print(latestAngles.pitch, 1);
      Serial.print(" | base ");
      Serial.print(baseNow, 0);
      Serial.print(" shoulder ");
      Serial.print(shoulderNow, 0);
      Serial.print(" elbow ");
      Serial.println(elbowNow, 0);
    }
  }
}

void setup() {
  Serial.begin(115200);
  pinMode(LED_PIN, OUTPUT);
  digitalWrite(LED_PIN, HIGH);  // Blue Pill LED is active LOW

  Wire.setSCL(SCL_PIN);
  Wire.setSDA(SDA_PIN);
  Wire.begin();
  Wire.setClock(400000);

  for (int attempt = 0; attempt < 10 && !imuReady; attempt++) {
    imuReady = mpuBegin();
    if (!imuReady) delay(200);
  }
  if (imuReady) Serial.println("MPU6050 ready at 0x68");
  else Serial.println("MPU6050 not found: check SDA PB7 and SCL PB6");

  baseServo.attach(SERVO_BASE_PIN);
  shoulderServo.attach(SERVO_SHOULDER_PIN);
  elbowServo.attach(SERVO_ELBOW_PIN);
  baseServo.write(90);
  shoulderServo.write(90);
  elbowServo.write(90);

  Serial.println("IMU arm tasks started: 200 Hz sensor, 50 Hz servo");
}

void loop() {
  static uint32_t nextImuUs = 0;
  static uint32_t nextServoMs = 0;
  uint32_t nowUs = micros();
  uint32_t nowMs = millis();

  // Sensor step at 200 Hz, then run the filter for each queued sample.
  if ((int32_t)(nowUs - nextImuUs) >= 0) {
    nextImuUs += IMU_PERIOD_US;
    if ((int32_t)(nowUs - nextImuUs) > (int32_t)(IMU_PERIOD_US * 4)) nextImuUs = nowUs + IMU_PERIOD_US;
    readImuStep();
    while (rawCount > 0) filterStep();
  }

  // Servo step at 50 Hz.
  if ((int32_t)(nowMs - nextServoMs) >= 0) {
    nextServoMs += SERVO_PERIOD_MS;
    if ((int32_t)(nowMs - nextServoMs) > (int32_t)(SERVO_PERIOD_MS * 4)) nextServoMs = nowMs + SERVO_PERIOD_MS;
    servoStep();
  }
}
