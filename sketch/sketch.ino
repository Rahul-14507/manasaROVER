#include <Arduino.h>
#include <Wire.h>
#include <Arduino_HardwareServo.h>
#include <Arduino_RouterBridge.h>
#include <string.h>
#include <stdlib.h>
#include <math.h>

// ============================================================
// ROVER IIIT-B - ARDUINO UNO Q (STM32 side)
// MPU6500 + 3 ultrasonic sensors + encoders + servo lock
// ============================================================

// -------------------- PIN MAP --------------------

static const uint8_t CENTER_ECHO = 2;
static const uint8_t CENTER_TRIG = 3;

static const uint8_t LEFT_TRIG = 4;
static const uint8_t LEFT_ECHO = 5;

static const uint8_t RIGHT_TRIG = 12;
static const uint8_t RIGHT_ECHO = 13;

// Motor driver pins (swapped channels so IN1/IN2/ENA = physical LEFT, IN3/IN4/ENB = physical RIGHT)
static const uint8_t IN1 = 8;
static const uint8_t IN2 = 7;
static const uint8_t IN3 = 10;
static const uint8_t IN4 = 9;
static const uint8_t ENA = 6;
static const uint8_t ENB = 11;

static const uint8_t ENCODER_LEFT_PIN = A2;
static const uint8_t ENCODER_RIGHT_PIN = A3;

static const uint8_t LOCK_SERVO_PIN = A4;

// Motor driver supply relay (optocoupler channel 1)
static const uint8_t MOTOR_RELAY_PIN = A0;

// -------------------- CONFIGURATION --------------------

static const uint32_t DEFAULT_COMMAND_TIMEOUT_MS = 700;

static const bool MOTOR_RELAY_ACTIVE_LOW = true;
static const uint32_t MOTOR_RELAY_POWERUP_MS = 40;
static const uint32_t MOTOR_RELAY_OFF_DELAY_MS = 5000UL;

static const uint32_t ECHO_TIMEOUT_US = 10000UL;
static const uint32_t SONAR_STEP_MS = 30;

static const float ENCODER_PULSES_PER_WHEEL_REV = 20.0f;
static const uint32_t ENCODER_MIN_PULSE_GAP_US = 5000UL;

static const float WHEEL_DIAMETER_CM = 6.5f;
static const float CM_PER_TICK =
  (3.14159265f * WHEEL_DIAMETER_CM) /
  ENCODER_PULSES_PER_WHEEL_REV;

static const int FRONT_STOP_CM = 30;
static const int CLEAR_DISTANCE_CM = 300;
static const int MAX_PWM = 255;

static const float REVERSE_LEFT_FACTOR = 1.00f;
static const float REVERSE_RIGHT_FACTOR = 0.90f;

static const int LOCK_ANGLE = 10;
static const int UNLOCK_ANGLE = 100;
static const uint32_t LOCK_MOVE_MS = 700;

// -------------------- DRIVE CONFIGURATION --------------------

static const float HEADING_KP = 5.0f;
static const float HEADING_KD = 0.4f;

// Calmer approach speed with launch boost to break static friction from halt
static const int DRIVE_PWM_MAX = 135;
static const int DRIVE_PWM_MIN = 110;
static const int DRIVE_LAUNCH_PWM = 185;
static const float DRIVE_LAUNCH_CM = 3.0f;

static const float DRIVE_RAMP_DOWN_CM = 25.0f;

// Stop autonomous drive when remaining distance reaches this value.
static const float DRIVE_STOP_LEAD_CM = 10.0f;

static const uint32_t DRIVE_STALL_CHECK_MS = 1500;
static const float DRIVE_STALL_MIN_CM = 2.0f;
static const uint32_t DRIVE_TIMEOUT_MS = 60000;
static const uint32_t DRIVE_IMU_STALE_MS = 300;

// -------------------- TURN CONFIGURATION --------------------

static const int8_t LEFT_TURN_YAW_SIGN = +1;

// Hard-turn PWMs tuned for heavier rover chassis
static const int TURN_PWM_FAST = 255;
static const int TURN_PWM_MEDIUM = 255;
static const int TURN_PWM_SLOW = 255;

static const float TURN_MEDIUM_REMAINING_DEG = 50.0f;
static const float TURN_SLOW_REMAINING_DEG = 25.0f;

static const float TURN_BRAKE_LEAD_S = 0.15f;
static const float TURN_MIN_BRAKE_DEG = 1.0f;

static const int TURN_PWM_BRAKE = 255;
static const uint32_t TURN_BRAKE_MS = 80;
static const uint32_t TURN_SETTLE_MS = 350;

static const float TURN_TOLERANCE_DEG = 1.5f;
static const uint8_t TURN_MAX_NUDGES = 4;
static const int TURN_PWM_NUDGE = 255;
static const float TURN_NUDGE_LEAD_S = 0.10f;
static const uint32_t TURN_NUDGE_MAX_MS = 350;

static const uint32_t TURN_TIMEOUT_MS = 6000;
static const uint32_t TURN_IMU_STALE_MS = 150;

// -------------------- MPU6500 REGISTERS --------------------

static const uint8_t MPU_ADDR = 0x68;

static const uint8_t REG_SMPLRT_DIV = 0x19;
static const uint8_t REG_CONFIG = 0x1A;
static const uint8_t REG_GYRO_CONFIG = 0x1B;
static const uint8_t REG_ACCEL_CONFIG = 0x1C;
static const uint8_t REG_ACCEL_XOUT_H = 0x3B;
static const uint8_t REG_PWR_MGMT_1 = 0x6B;
static const uint8_t REG_WHO_AM_I = 0x75;

static const uint32_t IMU_READ_INTERVAL_US = 5000;
static const uint8_t IMU_RECOVER_AFTER_FAILS = 20;
static const float IMU_MAX_DT_S = 0.25f;
static const float IMU_MAX_EXTRAPOLATE_S = 0.12f;
static const float GYRO_STILL_RANGE_DPS = 3.0f;

// -------------------- HOST OUTPUT --------------------

struct HostOut {
  String line;

  template <typename T>
  void print(T v) {
    line += String(v);
  }

  void print(float v, int digits) {
    line += String(v, (unsigned char)digits);
  }

  template <typename T>
  void println(T v) {
    print(v);
    flush();
  }

  void println(float v, int digits) {
    print(v, digits);
    flush();
  }

  void println() {
    flush();
  }

  void flush() {
    if (line.length() == 0) return;
    Bridge.notify("evt", line);
    line = "";
  }
};

HostOut Host;

// -------------------- GENERAL STATE --------------------

volatile uint32_t leftPulseWindow = 0;
volatile uint32_t rightPulseWindow = 0;
volatile uint32_t leftTotal = 0;
volatile uint32_t rightTotal = 0;

volatile uint32_t lastLeftPulseUs = 0;
volatile uint32_t lastRightPulseUs = 0;

int requestedLeft = 0;
int requestedRight = 0;
int appliedLeft = 0;
int appliedRight = 0;

bool motorPowerOn = false;
uint32_t lastMotorActiveMs = 0;

int centerDistanceCm = CLEAR_DISTANCE_CM;
int leftDistanceCm = CLEAR_DISTANCE_CM;
int rightDistanceCm = CLEAR_DISTANCE_CM;

bool sensorDataReady = false;
uint8_t centerLowCount = 0;
bool centerBlocked = false;
uint8_t sonarStep = 0;

uint32_t lastCommandMs = 0;
uint32_t commandTimeoutMs = DEFAULT_COMMAND_TIMEOUT_MS;
uint32_t lastSensorMs = 0;
uint32_t lastReportMs = 0;

uint32_t wheelReportIntervalMs = 0;
uint32_t lastWheelReportMs = 0;

// -------------------- LOCK STATE --------------------

HardwareServo lockServo;
bool lockAttached = false;
uint32_t lockDetachAtMs = 0;

// -------------------- IMU STATE --------------------

bool imuReady = false;

float accelX = 0, accelY = 0, accelZ = 0;
float gyroX = 0, gyroY = 0, gyroZ = 0;
float prevGyroZ = 0;

float gyroBiasX = 0, gyroBiasY = 0, gyroBiasZ = 0;
float yawAngle = 0;

uint32_t lastImuReadUs = 0;
uint32_t lastImuUpdateUs = 0;
uint32_t lastSuccessfulImuMs = 0;
uint32_t lastGoodImuUs = 0;
uint32_t maxImuGapUs = 0;

uint8_t imuFailCount = 0;
uint16_t imuFailTotal = 0;
uint16_t imuRecoverTotal = 0;

// -------------------- DRIVE STATE --------------------

bool driveActive = false;
float driveTargetCm = 0.0f;
float driveHoldYaw = 0.0f;

uint32_t driveL0 = 0;
uint32_t driveR0 = 0;
uint32_t driveStartedMs = 0;

// -------------------- TURN STATE --------------------

bool turnActive = false;

float turnStartYaw = 0.0f;
float turnTargetDeg = 0.0f;

int8_t turnDirection = 0;
int8_t turnNudgeSign = 0;
uint8_t turnNudgeCount = 0;

uint32_t turnStartedMs = 0;
uint32_t turnPhaseStartedMs = 0;
uint32_t lastTurnDebugMs = 0;

enum TurnPhase : uint8_t {
  TURN_IDLE,
  TURN_ROTATING,
  TURN_BRAKING,
  TURN_SETTLING,
  TURN_NUDGING
};

TurnPhase turnPhase = TURN_IDLE;

// ============================================================
// ENCODER INTERRUPTS
// ============================================================

void leftEncoderISR() {
  uint32_t now = micros();

  if ((uint32_t)(now - lastLeftPulseUs) <
      ENCODER_MIN_PULSE_GAP_US) {
    return;
  }

  lastLeftPulseUs = now;
  leftPulseWindow++;
  leftTotal++;
}

void rightEncoderISR() {
  uint32_t now = micros();

  if ((uint32_t)(now - lastRightPulseUs) <
      ENCODER_MIN_PULSE_GAP_US) {
    return;
  }

  lastRightPulseUs = now;
  rightPulseWindow++;
  rightTotal++;
}

void reportEncoderTicks() {
  noInterrupts();
  uint32_t left = leftTotal;
  uint32_t right = rightTotal;
  interrupts();

  Host.print('e');
  Host.print(left);
  Host.print(',');
  Host.println(right);
}

// ============================================================
// MOTOR CONTROL
// ============================================================

void setMotorRelay(bool on) {
  bool pinLevel = MOTOR_RELAY_ACTIVE_LOW ? !on : on;
  digitalWrite(MOTOR_RELAY_PIN, pinLevel ? HIGH : LOW);
  if (motorPowerOn != on) {
    Host.println(on ? "iRELAY,ON" : "iRELAY,OFF");
  }
  motorPowerOn = on;
}

void ensureMotorPowerOn() {
  lastMotorActiveMs = millis();
  if (!motorPowerOn) {
    setMotorRelay(true);
    delay(MOTOR_RELAY_POWERUP_MS);
  }
}

void updateMotorRelay() {
  if (!motorPowerOn) return;

  if (appliedLeft != 0 || appliedRight != 0 || turnActive || driveActive) {
    lastMotorActiveMs = millis();
    return;
  }

  if (millis() - lastMotorActiveMs >= MOTOR_RELAY_OFF_DELAY_MS) {
    setMotorRelay(false);
  }
}

void stopMotors() {
  analogWrite(ENA, 0);
  analogWrite(ENB, 0);

  digitalWrite(IN1, LOW);
  digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW);
  digitalWrite(IN4, LOW);

  appliedLeft = 0;
  appliedRight = 0;
}

void brakeMotors() {
  digitalWrite(IN1, HIGH);
  digitalWrite(IN2, HIGH);
  digitalWrite(IN3, HIGH);
  digitalWrite(IN4, HIGH);

  analogWrite(ENA, TURN_PWM_BRAKE);
  analogWrite(ENB, TURN_PWM_BRAKE);

  appliedLeft = 0;
  appliedRight = 0;
}

void setOneSide(int command, uint8_t inA,
                uint8_t inB, uint8_t pwmPin) {
  command = constrain(command, -MAX_PWM, MAX_PWM);

  if (command > 0) {
    digitalWrite(inA, HIGH);
    digitalWrite(inB, LOW);
    analogWrite(pwmPin, command);
  }
  else if (command < 0) {
    digitalWrite(inA, LOW);
    digitalWrite(inB, HIGH);
    analogWrite(pwmPin, -command);
  }
  else {
    analogWrite(pwmPin, 0);
    digitalWrite(inA, LOW);
    digitalWrite(inB, LOW);
  }
}

void applyMotorCommands(int left, int right) {
  left = constrain(left, -MAX_PWM, MAX_PWM);
  right = constrain(right, -MAX_PWM, MAX_PWM);

  if (left > 0 || right > 0) {
    if (sensorDataReady && centerBlocked) {
      if (left > 0) left = 0;
      if (right > 0) right = 0;
    }
  }

  if (left < 0) left = (int)(left * REVERSE_LEFT_FACTOR);
  if (right < 0) right = (int)(right * REVERSE_RIGHT_FACTOR);

  left = constrain(left, -MAX_PWM, MAX_PWM);
  right = constrain(right, -MAX_PWM, MAX_PWM);

  if (left != 0 || right != 0) {
    ensureMotorPowerOn();
  }

  setOneSide(left, IN1, IN2, ENA);
  setOneSide(right, IN3, IN4, ENB);

  appliedLeft = left;
  appliedRight = right;
}

void applyTurnPivot(int physicalDirection, int pwm) {
  pwm = constrain(pwm, 0, MAX_PWM);

  if (pwm > 0) {
    ensureMotorPowerOn();
  }

  if (physicalDirection > 0) {
    setOneSide(-pwm, IN1, IN2, ENA);
    setOneSide(+pwm, IN3, IN4, ENB);

    appliedLeft = -pwm;
    appliedRight = +pwm;
  }
  else {
    setOneSide(+pwm, IN1, IN2, ENA);
    setOneSide(-pwm, IN3, IN4, ENB);

    appliedLeft = +pwm;
    appliedRight = -pwm;
  }
}

// ============================================================
// ANGLE HELPERS
// ============================================================

float wrapAngle180(float angle) {
  while (angle > 180.0f) angle -= 360.0f;
  while (angle < -180.0f) angle += 360.0f;
  return angle;
}

// ============================================================
// ULTRASONIC
// ============================================================

int readSonarCm(uint8_t trig, uint8_t echo) {
  digitalWrite(trig, LOW);
  delayMicroseconds(2);

  digitalWrite(trig, HIGH);
  delayMicroseconds(10);

  digitalWrite(trig, LOW);

  unsigned long duration =
    pulseIn(echo, HIGH, ECHO_TIMEOUT_US);

  if (duration == 0) return CLEAR_DISTANCE_CM;

  int distance =
    (int)(duration * 0.0343f / 2.0f);

  if (distance <= 0 || distance > CLEAR_DISTANCE_CM) {
    return CLEAR_DISTANCE_CM;
  }

  return distance;
}

void updateSonar() {
  if (turnActive) return;

  uint32_t now = millis();

  if (now - lastSensorMs < SONAR_STEP_MS) return;

  lastSensorMs = now;

  switch (sonarStep) {
    case 0:
    case 2: {
      int d = readSonarCm(CENTER_TRIG, CENTER_ECHO);
      centerDistanceCm = d;

      if (d <= FRONT_STOP_CM) {
        if (centerLowCount < 255) centerLowCount++;
      }
      else {
        centerLowCount = 0;
      }

      centerBlocked = (centerLowCount >= 2);
      sensorDataReady = true;
      break;
    }

    case 1:
      leftDistanceCm =
        readSonarCm(LEFT_TRIG, LEFT_ECHO);
      break;

    case 3:
      rightDistanceCm =
        readSonarCm(RIGHT_TRIG, RIGHT_ECHO);
      break;
  }

  sonarStep = (sonarStep + 1) & 3;

  if (requestedLeft > 0 || requestedRight > 0) {
    applyMotorCommands(requestedLeft, requestedRight);
  }
}

// ============================================================
// MPU6500 I2C
// ============================================================

bool mpuWrite(uint8_t reg, uint8_t value) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  Wire.write(value);

  return Wire.endTransmission() == 0;
}

bool mpuRead(uint8_t reg, uint8_t *buffer,
             uint8_t length) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);

  if (Wire.endTransmission(false) != 0) {
    return false;
  }

  uint8_t received =
    Wire.requestFrom(MPU_ADDR, length, (uint8_t)true);

  if (received != length) {
    while (Wire.available()) Wire.read();
    return false;
  }

  for (uint8_t i = 0; i < length; i++) {
    buffer[i] = Wire.read();
  }

  return true;
}

int16_t readInt16(uint8_t highByte, uint8_t lowByte) {
  return (int16_t)(((uint16_t)highByte << 8) | lowByte);
}

void beginI2C() {
  Wire.begin();
  Wire.setClock(100000);

#if defined(WIRE_HAS_TIMEOUT)
  Wire.setWireTimeout(3000, true);
#endif
}

bool configureMPU6500() {
  uint8_t identity = 0;

  if (!mpuRead(REG_WHO_AM_I, &identity, 1)) return false;
  if (identity != 0x70) return false;

  if (!mpuWrite(REG_PWR_MGMT_1, 0x00)) return false;

  delay(10);

  if (!mpuWrite(REG_SMPLRT_DIV, 4)) return false;
  if (!mpuWrite(REG_CONFIG, 0x02)) return false;
  if (!mpuWrite(REG_GYRO_CONFIG, 0x10)) return false;
  if (!mpuWrite(REG_ACCEL_CONFIG, 0x00)) return false;

  return true;
}

bool initializeMPU6500() {
  beginI2C();
  delay(100);

  if (!configureMPU6500()) return false;

  delay(50);
  return true;
}

void recoverIMU() {
  imuRecoverTotal++;

  Wire.end();
  beginI2C();

  configureMPU6500();
}

// ============================================================
// IMU RAW DATA
// ============================================================

bool readMPU6500() {
  uint8_t data[14];

  if (!mpuRead(REG_ACCEL_XOUT_H, data, 14)) return false;

  int16_t rawAX = readInt16(data[0], data[1]);
  int16_t rawAY = readInt16(data[2], data[3]);
  int16_t rawAZ = readInt16(data[4], data[5]);

  int16_t rawGX = readInt16(data[8], data[9]);
  int16_t rawGY = readInt16(data[10], data[11]);
  int16_t rawGZ = readInt16(data[12], data[13]);

  accelX = rawAX / 16384.0f;
  accelY = rawAY / 16384.0f;
  accelZ = rawAZ / 16384.0f;

  gyroX = rawGX / 32.8f - gyroBiasX;
  gyroY = rawGY / 32.8f - gyroBiasY;
  gyroZ = rawGZ / 32.8f - gyroBiasZ;

  return true;
}

// ============================================================
// GYROSCOPE CALIBRATION
// ============================================================

void calibrateGyroscope() {
  const int samples = 500;

  float sumX = 0, sumY = 0, sumZ = 0;
  int good = 0;

  uint8_t data[14];

  for (int i = 0; i < samples; i++) {
    if (mpuRead(REG_ACCEL_XOUT_H, data, 14)) {
      int16_t gx = readInt16(data[8], data[9]);
      int16_t gy = readInt16(data[10], data[11]);
      int16_t gz = readInt16(data[12], data[13]);

      sumX += gx / 32.8f;
      sumY += gy / 32.8f;
      sumZ += gz / 32.8f;

      good++;
    }

    delay(3);
  }

  if (good > 0) {
    gyroBiasX = sumX / good;
    gyroBiasY = sumY / good;
    gyroBiasZ = sumZ / good;
  }

  yawAngle = 0;
  gyroZ = 0;
  prevGyroZ = 0;
}

void rezeroGyroBias() {
  if (!imuReady) {
    Host.println("zERROR,IMU_NOT_READY");
    return;
  }

  if (turnActive || driveActive ||
      appliedLeft != 0 || appliedRight != 0) {
    Host.println("zERROR,MOVING");
    return;
  }

  const int samples = 200;

  float sumX = 0, sumY = 0, sumZ = 0;
  float zMin = 1e9f, zMax = -1e9f;
  int good = 0;

  uint8_t data[14];

  for (int i = 0; i < samples; i++) {
    if (mpuRead(REG_ACCEL_XOUT_H, data, 14)) {
      float gx = readInt16(data[8], data[9]) / 32.8f;
      float gy = readInt16(data[10], data[11]) / 32.8f;
      float gz = readInt16(data[12], data[13]) / 32.8f;

      sumX += gx;
      sumY += gy;
      sumZ += gz;

      if (gz < zMin) zMin = gz;
      if (gz > zMax) zMax = gz;

      good++;
    }

    delay(4);
  }

  if (good < samples / 2 ||
      (zMax - zMin) > GYRO_STILL_RANGE_DPS) {
    Host.println("zERROR,NOT_STILL");
  }
  else {
    gyroBiasX = sumX / good;
    gyroBiasY = sumY / good;
    gyroBiasZ = sumZ / good;

    Host.print("zDONE,");
    Host.println(gyroBiasZ, 3);
  }

  gyroZ = 0;
  prevGyroZ = 0;

  lastImuReadUs = micros();
  lastImuUpdateUs = micros();
  lastGoodImuUs = micros();
  lastSuccessfulImuMs = millis();
}

// ============================================================
// IMU UPDATE
// ============================================================

void updateIMU() {
  if (!imuReady) return;

  uint32_t nowUs = micros();

  if (nowUs - lastImuReadUs < IMU_READ_INTERVAL_US) return;

  lastImuReadUs = nowUs;

  if (!readMPU6500()) {
    imuFailCount++;
    imuFailTotal++;

    if (imuFailCount >= IMU_RECOVER_AFTER_FAILS) {
      recoverIMU();
      imuFailCount = 0;
    }

    return;
  }

  imuFailCount = 0;
  lastSuccessfulImuMs = millis();

  uint32_t gapUs = nowUs - lastGoodImuUs;

  if (gapUs > maxImuGapUs) maxImuGapUs = gapUs;

  lastGoodImuUs = nowUs;

  float dt = (nowUs - lastImuUpdateUs) / 1000000.0f;
  lastImuUpdateUs = nowUs;

  if (dt > 0 && dt < IMU_MAX_DT_S) {
    yawAngle +=
      0.5f * (gyroZ + prevGyroZ) * dt;
  }

  prevGyroZ = gyroZ;
  yawAngle = wrapAngle180(yawAngle);
}

// ============================================================
// DRIVE-STRAIGHT CONTROL
// ============================================================

float driveDistanceCm() {
  noInterrupts();

  uint32_t l = leftTotal - driveL0;
  uint32_t r = rightTotal - driveR0;

  interrupts();

  return ((l + r) * 0.5f) * CM_PER_TICK;
}

void finishDrive(const char *reason) {
  brakeMotors();
  delay(60);
  stopMotors();

  driveActive = false;
  requestedLeft = 0;
  requestedRight = 0;

  Host.print("dDONE,");
  Host.print(reason);
  Host.print(',');
  Host.print(driveDistanceCm(), 1);
  Host.print(',');
  Host.println(yawAngle, 2);
}

void startDrive(float cm) {
  if (!imuReady) {
    Host.println("dERROR,IMU_NOT_READY");
    return;
  }

  if (turnActive) {
    Host.println("dERROR,TURN_ACTIVE");
    return;
  }

  if (cm < 1.0f || cm > 5000.0f) {
    Host.println("dERROR,DISTANCE_RANGE_1_TO_5000");
    return;
  }

  noInterrupts();
  driveL0 = leftTotal;
  driveR0 = rightTotal;
  interrupts();

  driveTargetCm = cm;
  driveHoldYaw = yawAngle;
  driveStartedMs = millis();

  requestedLeft = 0;
  requestedRight = 0;

  driveActive = true;
  ensureMotorPowerOn();

  Host.print("dSTART,");
  Host.println(cm, 1);
}

void guideDrive(float cm, float targetYaw) {
  if (!imuReady) {
    Host.println("dERROR,IMU_NOT_READY");
    return;
  }

  if (turnActive) {
    Host.println("dERROR,TURN_ACTIVE");
    return;
  }

  if (cm < 1.0f || cm > 5000.0f) {
    Host.println("dERROR,DISTANCE_RANGE_1_TO_5000");
    return;
  }

  if (!driveActive) {
    noInterrupts();
    driveL0 = leftTotal;
    driveR0 = rightTotal;
    interrupts();

    driveTargetCm = cm;
    driveHoldYaw = wrapAngle180(targetYaw);
    driveStartedMs = millis();

    requestedLeft = 0;
    requestedRight = 0;

    driveActive = true;
    ensureMotorPowerOn();

    Host.print("dSTART,");
    Host.println(cm, 1);
  }
  else {
    driveTargetCm = driveDistanceCm() + cm;
    driveHoldYaw = wrapAngle180(targetYaw);
  }
}

void updateDrive() {
  if (!driveActive || turnActive) return;

  uint32_t now = millis();

  float dist = driveDistanceCm();
  float remaining = driveTargetCm - dist;

  // Stop early to compensate for braking/coasting distance.
  if (remaining <= DRIVE_STOP_LEAD_CM) {
    finishDrive("REACHED");
    return;
  }

  if (sensorDataReady && centerBlocked) {
    finishDrive("BLOCKED");
    return;
  }

  if (now - lastSuccessfulImuMs > DRIVE_IMU_STALE_MS) {
    finishDrive("IMU_STALE");
    return;
  }

  if (now - driveStartedMs > DRIVE_STALL_CHECK_MS &&
      dist < DRIVE_STALL_MIN_CM) {
    finishDrive("STALLED");
    return;
  }

  if (now - driveStartedMs > DRIVE_TIMEOUT_MS) {
    finishDrive("TIMEOUT");
    return;
  }

  int base = DRIVE_PWM_MAX;

  if (remaining < DRIVE_RAMP_DOWN_CM) {
    int down = DRIVE_PWM_MIN +
      (int)((DRIVE_PWM_MAX - DRIVE_PWM_MIN) *
      (remaining / DRIVE_RAMP_DOWN_CM));

    if (down < base) base = down;
  }

  // Kickstart from standstill so heavy chassis doesn't hum/stall before rolling
  if (dist < DRIVE_LAUNCH_CM && base < DRIVE_LAUNCH_PWM) {
    base = DRIVE_LAUNCH_PWM;
  }

  float err = wrapAngle180(yawAngle - driveHoldYaw);
  float corr = HEADING_KP * err + HEADING_KD * gyroZ;

  int left =
    base + (int)(LEFT_TURN_YAW_SIGN * corr);

  int right =
    base - (int)(LEFT_TURN_YAW_SIGN * corr);

  applyMotorCommands(left, right);
}

// ============================================================
// GYRO TURN CONTROL
// ============================================================

void finishTurn(const char *reason) {
  stopMotors();

  turnActive = false;
  turnPhase = TURN_IDLE;

  requestedLeft = 0;
  requestedRight = 0;

  float totalChange =
    wrapAngle180(yawAngle - turnStartYaw);

  Host.print("tDONE,");
  Host.print(reason);
  Host.print(',');
  Host.print(yawAngle, 2);
  Host.print(",DELTA,");
  Host.print(totalChange, 2);
  Host.print(",GAPMAX,");
  Host.print(maxImuGapUs / 1000UL);
  Host.print(",FAILS,");
  Host.print(imuFailTotal);
  Host.print(",RECOV,");
  Host.println(imuRecoverTotal);
}

void startTurn(int physicalDirection, float degrees) {
  if (!imuReady) {
    Host.println("tERROR,IMU_NOT_READY");
    return;
  }

  if (degrees < 1.0f || degrees > 179.0f) {
    Host.println("tERROR,ANGLE_RANGE_1_TO_179");
    return;
  }

  stopMotors();
  driveActive = false;

  requestedLeft = 0;
  requestedRight = 0;

  turnDirection =
    (physicalDirection >= 0) ? +1 : -1;

  turnStartYaw = yawAngle;
  turnTargetDeg = degrees;

  turnNudgeCount = 0;
  turnNudgeSign = 0;

  maxImuGapUs = 0;
  imuFailTotal = 0;
  imuRecoverTotal = 0;

  lastGoodImuUs = micros();

  turnStartedMs = millis();
  turnPhaseStartedMs = turnStartedMs;
  lastTurnDebugMs = turnStartedMs;

  turnPhase = TURN_ROTATING;
  turnActive = true;
  ensureMotorPowerOn();

  Host.print("tSTART,");
  Host.print((turnDirection > 0) ? "LEFT," : "RIGHT,");
  Host.print(turnTargetDeg, 1);
  Host.print(',');
  Host.println(turnStartYaw, 2);
}

void cancelTurn() {
  if (driveActive) {
    finishDrive("CANCELLED");
    return;
  }

  if (turnActive) {
    finishTurn("CANCELLED");
  }
  else {
    stopMotors();

    requestedLeft = 0;
    requestedRight = 0;

    Host.println("tSTOPPED");
  }
}

void updateTurnController() {
  if (!turnActive) return;

  uint32_t now = millis();

  if (!imuReady ||
      (now - lastSuccessfulImuMs > TURN_IMU_STALE_MS)) {
    if (turnPhase == TURN_ROTATING ||
        turnPhase == TURN_NUDGING) {
      brakeMotors();
      delay(TURN_BRAKE_MS);
    }

    finishTurn("IMU_STALE");
    return;
  }

  if (now - turnStartedMs > TURN_TIMEOUT_MS) {
    brakeMotors();
    delay(TURN_BRAKE_MS);
    finishTurn("TIMEOUT");
    return;
  }

  float yawChange =
    wrapAngle180(yawAngle - turnStartYaw);

  int expectedYawSign =
    (turnDirection > 0)
      ? LEFT_TURN_YAW_SIGN
      : -LEFT_TURN_YAW_SIGN;

  float rateDps = gyroZ * expectedYawSign;

  float ageS =
    (micros() - lastGoodImuUs) / 1000000.0f;

  if (ageS > IMU_MAX_EXTRAPOLATE_S) {
    ageS = IMU_MAX_EXTRAPOLATE_S;
  }

  if (ageS < 0.0f) ageS = 0.0f;

  float progressDeg =
    yawChange * expectedYawSign + rateDps * ageS;

  float remainingDeg = turnTargetDeg - progressDeg;

  if (turnPhase == TURN_BRAKING) {
    if (now - turnPhaseStartedMs >= TURN_BRAKE_MS) {
      stopMotors();

      turnPhase = TURN_SETTLING;
      turnPhaseStartedMs = now;

      if (turnNudgeCount == 0) {
        Host.println("tBRAKE_DONE");
      }
    }

    return;
  }

  if (turnPhase == TURN_NUDGING) {
    float remNudge = turnNudgeSign * remainingDeg;
    float rateNudge = turnNudgeSign * rateDps;

    float leadN =
      (rateNudge > 0)
        ? rateNudge * TURN_NUDGE_LEAD_S
        : 0.0f;

    if (remNudge - leadN <= 0.0f ||
        now - turnPhaseStartedMs >= TURN_NUDGE_MAX_MS) {
      brakeMotors();

      turnPhase = TURN_BRAKING;
      turnPhaseStartedMs = now;
    }

    return;
  }

  if (turnPhase == TURN_SETTLING) {
    if (now - turnPhaseStartedMs >= TURN_SETTLE_MS) {
      float error = remainingDeg;

      if (fabsf(error) > TURN_TOLERANCE_DEG &&
          turnNudgeCount < TURN_MAX_NUDGES) {
        turnNudgeSign = (error > 0) ? +1 : -1;

        int nudgeDirection =
          (error > 0) ? turnDirection : -turnDirection;

        applyTurnPivot(nudgeDirection, TURN_PWM_NUDGE);

        turnNudgeCount++;
        turnPhase = TURN_NUDGING;
        turnPhaseStartedMs = now;

        Host.print("tNUDGE,");
        Host.println(error, 2);
      }
      else {
        finishTurn("TARGET_REACHED");
      }
    }

    return;
  }

  if (turnPhase != TURN_ROTATING) return;

  // Low-rate controller telemetry: useful for tuning without flooding Bridge.
  if (now - lastTurnDebugMs >= 200) {
    lastTurnDebugMs = now;
    Host.print("tDBG,");
    Host.print(progressDeg, 2);
    Host.print(',');
    Host.print(remainingDeg, 2);
    Host.print(',');
    Host.print(rateDps, 1);
    Host.print(',');
    Host.println((int)(now - turnStartedMs));
  }

  float leadDeg =
    (rateDps > 0)
      ? rateDps * TURN_BRAKE_LEAD_S
      : 0.0f;

  if (remainingDeg <= TURN_MIN_BRAKE_DEG ||
      remainingDeg - leadDeg <= 0.0f) {
    brakeMotors();

    turnPhase = TURN_BRAKING;
    turnPhaseStartedMs = now;

    Host.print("tBRAKE,");
    Host.print(progressDeg, 2);
    Host.print(',');
    Host.print(remainingDeg, 2);
    Host.print(',');
    Host.println(rateDps, 1);

    return;
  }

  int pwm = TURN_PWM_FAST;

  if (remainingDeg <= TURN_SLOW_REMAINING_DEG) {
    pwm = TURN_PWM_SLOW;
  }
  else if (remainingDeg <= TURN_MEDIUM_REMAINING_DEG) {
    pwm = TURN_PWM_MEDIUM;
  }

  // Break static friction on heavy chassis if not yet rotating
  if (fabsf(rateDps) < 10.0f) {
    pwm = TURN_PWM_FAST;
  }

  applyTurnPivot(turnDirection, pwm);
}

// ============================================================
// DOOR LOCK
// ============================================================

void moveLock(bool lock) {
  if (!lock && (turnActive || driveActive ||
                appliedLeft != 0 || appliedRight != 0)) {
    Host.println("kERROR,ROVER_MOVING");
    return;
  }

  if (!lockAttached) {
    lockServo.attach(LOCK_SERVO_PIN);
    lockAttached = true;
  }

  lockServo.write(lock ? LOCK_ANGLE : UNLOCK_ANGLE);
  lockDetachAtMs = millis() + LOCK_MOVE_MS;

  Host.println(lock ? "kLOCKED" : "kUNLOCKED");
}

void updateLock() {
  if (lockAttached &&
      (int32_t)(millis() - lockDetachAtMs) >= 0) {
    lockServo.detach();
    lockAttached = false;
  }
}

// ============================================================
// COMMAND PARSING
// ============================================================

bool parsePair(const char *text, int &a, int &b) {
  char *comma = strchr(text, ',');

  if (!comma) return false;

  char first[16];

  size_t n = (size_t)(comma - text);

  if (n == 0 || n >= sizeof(first)) return false;

  memcpy(first, text, n);
  first[n] = '\0';

  char *end1 = nullptr;
  char *end2 = nullptr;

  long x = strtol(first, &end1, 10);
  long y = strtol(comma + 1, &end2, 10);

  if (*end1 != '\0' ||
      end2 == comma + 1 ||
      *end2 != '\0') {
    return false;
  }

  a = (int)constrain(x, -255, 255);
  b = (int)constrain(y, -255, 255);

  return true;
}

bool parseFloatPair(const char *text, float &a, float &b) {
  char *comma = strchr(text, ',');

  if (!comma) return false;

  char first[20];

  size_t n = (size_t)(comma - text);

  if (n == 0 || n >= sizeof(first)) return false;

  memcpy(first, text, n);
  first[n] = '\0';

  char *end1 = nullptr;
  char *end2 = nullptr;

  float x = strtof(first, &end1);
  float y = strtof(comma + 1, &end2);

  if (end1 == first || *end1 != '\0' ||
      end2 == comma + 1 || *end2 != '\0') {
    return false;
  }

  a = x;
  b = y;

  return true;
}

void handleCommand(char *cmd) {
  if (!cmd || cmd[0] == '\0') return;

  switch (cmd[0]) {
    case 'f':
    case 'F':
      Host.println("fDIY:s:wf:");
      break;

    case 'e':
    case 'E':
      reportEncoderTicks();
      break;

    case 'c':
    case 'C': {
      int l, r;

      if (parsePair(cmd + 1, l, r)) {
        if (turnActive) {
          turnActive = false;
          turnPhase = TURN_IDLE;
          stopMotors();
        }

        driveActive = false;

        requestedLeft = l;
        requestedRight = r;

        lastCommandMs = millis();

        applyMotorCommands(l, r);
      }

      break;
    }

    case 'w':
    case 'W': {
      long interval = strtol(cmd + 1, nullptr, 10);

      wheelReportIntervalMs =
        (uint32_t)max(0L, interval);

      lastWheelReportMs = millis();

      noInterrupts();
      leftPulseWindow = 0;
      rightPulseWindow = 0;
      interrupts();

      break;
    }

    case 'h':
    case 'H':
      commandTimeoutMs =
        (uint32_t)max(0L, strtol(cmd + 1, nullptr, 10));
      break;

    case 't':
    case 'T': {
      if (cmd[1] == 'L' || cmd[1] == 'l' ||
          cmd[1] == 'R' || cmd[1] == 'r') {
        char *end = nullptr;
        float degrees = strtof(cmd + 2, &end);

        if (end != cmd + 2 && *end == '\0') {
          int direction =
            (cmd[1] == 'L' || cmd[1] == 'l') ? +1 : -1;

          startTurn(direction, degrees);
        }
        else {
          Host.println("tERROR,USE_tL90_OR_tR90");
        }
      }
      else {
        Host.println("tERROR,USE_tL90_OR_tR90");
      }

      break;
    }

    case 'd':
    case 'D': {
      char *end = nullptr;

      if (cmd[1] == 'F' || cmd[1] == 'f') {
        float cm = strtof(cmd + 2, &end);

        if (end != cmd + 2 && *end == '\0') {
          startDrive(cm);
        }
        else {
          Host.println("dERROR,USE_dF500");
        }
      }
      else if (cmd[1] == 'H' || cmd[1] == 'h') {
        float deg = strtof(cmd + 2, &end);

        if (end != cmd + 2 && *end == '\0') {
          driveHoldYaw =
            wrapAngle180(driveHoldYaw + deg);
        }
        else {
          Host.println("dERROR,USE_dH2.5");
        }
      }
      else if (cmd[1] == 'G' || cmd[1] == 'g') {
        float cm = 0.0f;
        float targetYaw = 0.0f;

        if (parseFloatPair(cmd + 2, cm, targetYaw)) {
          guideDrive(cm, targetYaw);
        }
        else {
          Host.println("dERROR,USE_dG50.0,12.5");
        }
      }
      else {
        Host.println("dERROR,USE_dF500");
      }

      break;
    }

    case 'y':
    case 'Y': {
      char *end = nullptr;
      float newYaw = strtof(cmd + 1, &end);

      if (end != cmd + 1 && *end == '\0') {
        float delta = newYaw - yawAngle;

        yawAngle = wrapAngle180(newYaw);
        driveHoldYaw = wrapAngle180(driveHoldYaw + delta);
        turnStartYaw = wrapAngle180(turnStartYaw + delta);
      }

      break;
    }

    case 'z':
    case 'Z':
      rezeroGyroBias();
      break;

    case 'k':
    case 'K':
      if (cmd[1] == 'L' || cmd[1] == 'l') {
        moveLock(true);
      }
      else if (cmd[1] == 'U' || cmd[1] == 'u') {
        moveLock(false);
      }
      else {
        Host.println("kERROR,USE_kL_OR_kU");
      }

      break;

    case 'x':
    case 'X':
      cancelTurn();
      break;

    default:
      Host.print("ERROR,UNKNOWN_COMMAND,");
      Host.println(cmd);
      break;
  }
}

void rpcCmd(String s) {
  s.trim();

  if (s.length() == 0 || s.length() >= 48) return;

  char buf[48];
  s.toCharArray(buf, sizeof(buf));

  handleCommand(buf);
}

// ============================================================
// WATCHDOG
// ============================================================

void updateCommandWatchdog() {
  if (turnActive || driveActive) return;

  if (commandTimeoutMs > 0 &&
      millis() - lastCommandMs > commandTimeoutMs) {
    requestedLeft = 0;
    requestedRight = 0;

    if (appliedLeft != 0 || appliedRight != 0) {
      stopMotors();
    }
  }
}

// ============================================================
// TELEMETRY
// ============================================================

void reportTelemetry() {
  uint32_t now = millis();

  if (now - lastReportMs < 100) return;

  lastReportMs = now;

  uint8_t state =
    turnActive ? 1 : (driveActive ? 2 : 0);

  Host.print("o,");
  Host.print(driveActive ? driveDistanceCm() : 0.0f, 1);
  Host.print(',');
  Host.print(yawAngle, 2);
  Host.print(',');
  Host.print(leftDistanceCm);
  Host.print(',');
  Host.print(centerDistanceCm);
  Host.print(',');
  Host.print(rightDistanceCm);
  Host.print(',');
  Host.print(state);
  Host.print(',');
  Host.print(imuReady ? 1 : 0);
  Host.print(',');
  Host.println(motorPowerOn ? 1 : 0);
}

void reportWheelRPM() {
  if (wheelReportIntervalMs == 0) return;

  uint32_t now = millis();
  uint32_t elapsed = now - lastWheelReportMs;

  if (elapsed < wheelReportIntervalMs) return;

  lastWheelReportMs = now;

  noInterrupts();

  uint32_t leftTicks = leftPulseWindow;
  uint32_t rightTicks = rightPulseWindow;

  leftPulseWindow = 0;
  rightPulseWindow = 0;

  interrupts();

  float minutes = elapsed / 60000.0f;

  float leftRpm =
    (minutes > 0)
      ? (leftTicks / ENCODER_PULSES_PER_WHEEL_REV) / minutes
      : 0;

  float rightRpm =
    (minutes > 0)
      ? (rightTicks / ENCODER_PULSES_PER_WHEEL_REV) / minutes
      : 0;

  if (appliedLeft < 0) leftRpm = -leftRpm;
  if (appliedRight < 0) rightRpm = -rightRpm;

  Host.print('w');
  Host.print(leftRpm, 1);
  Host.print(',');
  Host.println(rightRpm, 1);
}

// ============================================================
// SETUP
// ============================================================

void setup() {
  Bridge.begin();
  Bridge.provide_safe("cmd", rpcCmd);

  Bridge.notify("evt", "SYSTEM,MCU_BRIDGE_READY");

  pinMode(CENTER_TRIG, OUTPUT);
  pinMode(CENTER_ECHO, INPUT);

  pinMode(LEFT_TRIG, OUTPUT);
  pinMode(LEFT_ECHO, INPUT);

  pinMode(RIGHT_TRIG, OUTPUT);
  pinMode(RIGHT_ECHO, INPUT);

  digitalWrite(CENTER_TRIG, LOW);
  digitalWrite(LEFT_TRIG, LOW);
  digitalWrite(RIGHT_TRIG, LOW);

  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);

  pinMode(ENA, OUTPUT);
  pinMode(ENB, OUTPUT);

  pinMode(MOTOR_RELAY_PIN, OUTPUT);
  setMotorRelay(false);

  pinMode(ENCODER_LEFT_PIN, INPUT);
  pinMode(ENCODER_RIGHT_PIN, INPUT);

  stopMotors();

  attachInterrupt(
    digitalPinToInterrupt(ENCODER_LEFT_PIN),
    leftEncoderISR,
    RISING
  );

  attachInterrupt(
    digitalPinToInterrupt(ENCODER_RIGHT_PIN),
    rightEncoderISR,
    RISING
  );

  lastCommandMs = millis();
  lastSensorMs = millis();
  lastReportMs = millis();
  lastWheelReportMs = millis();

  imuReady = initializeMPU6500();

  if (imuReady) {
    Host.println("iMPU6500_CALIBRATING");

    calibrateGyroscope();

    lastImuUpdateUs = micros();
    lastImuReadUs = micros();
    lastGoodImuUs = micros();
    lastSuccessfulImuMs = millis();

    Host.println("iMPU6500_READY");
  }
  else {
    Host.println("iMPU6500_NOT_FOUND");
  }
}

// ============================================================
// MAIN LOOP
// ============================================================

void loop() {
  updateIMU();
  updateSonar();
  updateIMU();

  updateTurnController();
  updateDrive();
  updateCommandWatchdog();
  updateMotorRelay();
  updateLock();

  reportTelemetry();
  reportWheelRPM();
}
