// =============================================================================
//  2-Wheel Self-Balancing Robot
//  Hardware: Arduino Uno + MPU6050 (I2C) + L298N + Yellow DC Geared Motors
//  Author:   Production-Ready Sketch (Mechatronics & Control Systems)
// =============================================================================
//
//  QUICK-TUNING GUIDE (read this before uploading):
//  ─────────────────────────────────────────────────
//  1. START with Kp=18, Ki=0, Kd=0.8 on the bench (held in hand).
//  2. Increase Kp until the robot oscillates, then BACK OFF ~20%.
//  3. Add Kd (start 0.5, up to ~2.0) to damp the oscillations.
//     → Kd is your primary anti-overcorrection tool.
//  4. Add Ki LAST and keep it tiny (0.01–0.10). It corrects slow drift
//     but winds up fast if too large.
//  5. If the robot still overcorrects: raise Kd OR lower Kp.
//  6. SETPOINT_ANGLE: trim ±0.5° until the robot stands without
//     continuously drifting forward or backward.
//
//  MOTOR DIRECTION:
//  ─────────────────────────────────────────────────
//  If the robot falls forward and the wheels drive BACKWARD (wrong!),
//  flip both FORWARD_A/BACKWARD_A and FORWARD_B/BACKWARD_B pin pairs,
//  OR negate the output: replace "motorOutput" with "-motorOutput"
//  in the driveMotors() call at the bottom of loop().
//
// =============================================================================

#include <Wire.h>

// ─── PIN DEFINITIONS ──────────────────────────────────────────────────────────
// Right Motor (Channel A on L298N)
const int ENA = 5;   // PWM speed pin
const int IN1 = 6;   // Direction pin 1
const int IN2 = 7;   // Direction pin 2

// Left Motor (Channel B on L298N)
const int ENB = 10;  // PWM speed pin
const int IN3 = 8;   // Direction pin 1
const int IN4 = 9;   // Direction pin 2

// ─── MPU6050 REGISTERS ────────────────────────────────────────────────────────
const int MPU_ADDR      = 0x68;
const int PWR_MGMT_1    = 0x6B;
const int ACCEL_XOUT_H  = 0x3B;
const int GYRO_XOUT_H   = 0x43;

// ─── PID CONSTANTS ────────────────────────────────────────────────────────────
// *** TUNE THESE FIRST — see guide above ***
float Kp = 18.0;   // Proportional: main driving force. Too high → oscillation.
float Ki = 0.05;   // Integral: removes steady-state lean. Too high → windup.
float Kd = 1.2;    // Derivative: dampens overshoot. RAISE THIS to fix overcorrection.

// ─── BALANCE SET-POINT ───────────────────────────────────────────────────────
// The angle (°) at which your robot physically stands upright.
// Your IMU reads –4.0° when vertical → start here and trim ±0.5°.
float SETPOINT_ANGLE = -4.0;

// ─── COMPLEMENTARY FILTER COEFFICIENT ───────────────────────────────────────
// 0.96 = 96% gyro, 4% accelerometer.  Increase toward 0.98 for smoother
// angle at the cost of slower drift correction.
const float ALPHA = 0.96;

// ─── MOTOR DEAD-BAND ─────────────────────────────────────────────────────────
// Minimum PWM needed to overcome gear stiction at ~11.1V.
// Raise to 120 if motors still stall; lower to 80 if response feels sluggish.
const int DEAD_BAND = 100;

// ─── INTEGRAL WINDUP GUARD ───────────────────────────────────────────────────
// Clamps the integral term so it cannot saturate the output.
const float INTEGRAL_LIMIT = 50.0;

// ─── SAMPLE TIME ─────────────────────────────────────────────────────────────
const unsigned long SAMPLE_TIME_MS = 10;   // 10 ms → 100 Hz control loop

// ─── SERIAL PRINT INTERVAL ───────────────────────────────────────────────────
const unsigned long PRINT_INTERVAL_MS = 20; // Print every 20 ms (50 Hz)

// ─── FALL-DETECTION LIMIT ────────────────────────────────────────────────────
// If the robot tilts beyond this angle the motors are cut to avoid damage.
const float FALL_ANGLE = 35.0;

// ─── GLOBAL STATE ─────────────────────────────────────────────────────────────
float currentAngle   = 0.0;
float previousError  = 0.0;
float integral       = 0.0;

unsigned long lastSampleTime = 0;
unsigned long lastPrintTime  = 0;

// Raw IMU calibration offsets (computed in setup)
float accelAngleOffset = 0.0;
float gyroRateOffset   = 0.0;

// =============================================================================
//  SETUP
// =============================================================================
void setup() {
  Serial.begin(115200);

  // Motor pins
  pinMode(ENA, OUTPUT); pinMode(IN1, OUTPUT); pinMode(IN2, OUTPUT);
  pinMode(ENB, OUTPUT); pinMode(IN3, OUTPUT); pinMode(IN4, OUTPUT);
  stopMotors();

  // Wake MPU6050
  Wire.begin();
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(PWR_MGMT_1);
  Wire.write(0x00);   // Clear sleep bit
  Wire.endTransmission(true);
  delay(100);

  // ── Gyro range: ±250 °/s (default) → 131 LSB per °/s
  // ── Accel range: ±2 g  (default) → 16384 LSB per g
  // These match the divisors used in readIMU().

  // Calibrate: collect 500 samples while the robot is STATIONARY & UPRIGHT
  Serial.println("Calibrating IMU — keep robot stationary...");
  calibrateIMU(500);
  Serial.println("Calibration complete.");
  Serial.println("Angle:0 Output:0");   // Seed Serial Plotter axes

  lastSampleTime = millis();
  lastPrintTime  = millis();
}

// =============================================================================
//  MAIN LOOP
// =============================================================================
void loop() {
  unsigned long now = millis();

  // ── Enforce fixed sample time ──────────────────────────────────────────────
  if (now - lastSampleTime < SAMPLE_TIME_MS) return;
  float dt = (now - lastSampleTime) / 1000.0f;   // seconds
  lastSampleTime = now;

  // Guard against absurdly large dt (e.g., first iteration or debug pause)
  if (dt <= 0.0f || dt > 0.5f) dt = SAMPLE_TIME_MS / 1000.0f;

  // ── Read IMU ───────────────────────────────────────────────────────────────
  float accelAngle, gyroRate;
  readIMU(accelAngle, gyroRate);

  // ── Complementary Filter ──────────────────────────────────────────────────
  // Fuses slow-but-accurate accel angle with fast-but-drifting gyro rate.
  currentAngle = ALPHA * (currentAngle + gyroRate * dt)
               + (1.0f - ALPHA) * accelAngle;

  // ── Fall detection — cut motors to protect gearboxes ──────────────────────
  if (fabs(currentAngle) > FALL_ANGLE) {
    stopMotors();
    integral = 0.0f;   // Reset integral so it doesn't wind up while fallen
    printData(currentAngle, 0);
    return;
  }

  // ── PID ───────────────────────────────────────────────────────────────────
  float error = currentAngle - SETPOINT_ANGLE;

  // Integral with anti-windup clamp
  integral += error * dt;
  integral  = constrain(integral, -INTEGRAL_LIMIT, INTEGRAL_LIMIT);

  // Derivative (on error, not measurement — acceptable for balancing)
  float derivative = (error - previousError) / dt;
  previousError = error;

  float output = (Kp * error) + (Ki * integral) + (Kd * derivative);

  // ── Drive Motors ──────────────────────────────────────────────────────────
  // Positive output → tilt forward  → wheels must drive FORWARD to catch fall.
  // If robot corrects the WRONG way, negate output: driveMotors(-output);
  driveMotors(output);

  // ── Serial Plotter Output ─────────────────────────────────────────────────
  if (now - lastPrintTime >= PRINT_INTERVAL_MS) {
    lastPrintTime = now;
    printData(currentAngle, output);
  }
}

// =============================================================================
//  READ IMU
//  Returns calibrated accelerometer-derived angle and gyro rate (°/s).
// =============================================================================
void readIMU(float &accelAngle, float &gyroRate) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(ACCEL_XOUT_H);
  Wire.endTransmission(false);
  Wire.requestFrom(MPU_ADDR, 14, true);   // 14 bytes: Accel XYZ, Temp, Gyro XYZ

  int16_t ax = (Wire.read() << 8) | Wire.read();
  int16_t ay = (Wire.read() << 8) | Wire.read();
  int16_t az = (Wire.read() << 8) | Wire.read();
  Wire.read(); Wire.read();               // skip temperature
  int16_t gx = (Wire.read() << 8) | Wire.read();
  // We only need gx for a robot that pitches around the X-axis.
  // Discard gy, gz:
  Wire.read(); Wire.read();
  Wire.read(); Wire.read();

  // Convert to physical units
  // Accel: LSB/g = 16384 for ±2 g range
  float ax_g = ax / 16384.0f;
  float az_g = az / 16384.0f;

  // Tilt angle from accelerometer (°)
  // atan2 gives the angle of the robot's longitudinal axis relative to gravity.
  // Adjust axis order if your MPU6050 orientation is different.
  accelAngle = atan2(ax_g, az_g) * RAD_TO_DEG - accelAngleOffset;

  // Gyro: LSB/(°/s) = 131 for ±250 °/s range
  gyroRate = (gx / 131.0f) - gyroRateOffset;
}

// =============================================================================
//  CALIBRATE IMU
//  Computes average offsets while the robot is held stationary and upright.
// =============================================================================
void calibrateIMU(int samples) {
  double sumAccelAngle = 0.0;
  double sumGyroRate   = 0.0;

  for (int i = 0; i < samples; i++) {
    float a, g;
    readIMU(a, g);
    sumAccelAngle += a;
    sumGyroRate   += g;
    delay(5);
  }

  accelAngleOffset = sumAccelAngle / samples;
  gyroRateOffset   = sumGyroRate   / samples;

  Serial.print("  AccelAngle offset: "); Serial.println(accelAngleOffset, 3);
  Serial.print("  GyroRate offset:   "); Serial.println(gyroRateOffset, 3);
}

// =============================================================================
//  DRIVE MOTORS
//
//  output > 0  → robot tilting forward  → drive FORWARD  (catch the fall)
//  output < 0  → robot tilting backward → drive BACKWARD (catch the fall)
//
//  Dead-band: if |output| < DEAD_BAND, the PWM is bumped to DEAD_BAND so the
//  motors actually spin rather than stalling silently against gear backlash.
//  Above DEAD_BAND the raw output is used (capped at 255).
// =============================================================================
void driveMotors(float output) {
  int pwm = (int)fabs(output);

  // Apply dead-band: map [1..255] → [DEAD_BAND..255]
  if (pwm > 0 && pwm < DEAD_BAND) {
    pwm = DEAD_BAND;
  }
  pwm = constrain(pwm, 0, 255);

  if (output > 0) {
    // Drive FORWARD
    // Right motor
    digitalWrite(IN1, HIGH);
    digitalWrite(IN2, LOW);
    analogWrite(ENA, pwm);
    // Left motor
    digitalWrite(IN3, HIGH);
    digitalWrite(IN4, LOW);
    analogWrite(ENB, pwm);
  }
  else if (output < 0) {
    // Drive BACKWARD
    // Right motor
    digitalWrite(IN1, LOW);
    digitalWrite(IN2, HIGH);
    analogWrite(ENA, pwm);
    // Left motor
    digitalWrite(IN3, LOW);
    digitalWrite(IN4, HIGH);
    analogWrite(ENB, pwm);
  }
  else {
    stopMotors();
  }
}

// =============================================================================
//  STOP MOTORS — coasts to a stop (both enable pins LOW)
// =============================================================================
void stopMotors() {
  analogWrite(ENA, 0);
  analogWrite(ENB, 0);
  digitalWrite(IN1, LOW); digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW); digitalWrite(IN4, LOW);
}

// =============================================================================
//  SERIAL PLOTTER OUTPUT
//  Format:  "Angle:<val> Output:<val>"
//  The Arduino Serial Plotter auto-parses "Label:value" pairs.
// =============================================================================
void printData(float angle, float output) {
  Serial.print("Angle:");
  Serial.print(angle, 2);
  Serial.print(" Output:");
  Serial.println(output, 2);
}
