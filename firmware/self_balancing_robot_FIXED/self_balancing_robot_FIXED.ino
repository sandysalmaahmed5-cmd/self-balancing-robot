// ============================================================
//  Self-Balancing Robot — FIXED VERSION
//  MPU-6050 confirmed on address 0x68 ✓
//  Arduino Uno ✓
// ============================================================

#include "PID_v1.h"
#include "LMotorController.h"
#include "I2Cdev.h"
#include "MPU6050_6Axis_MotionApps20.h"

#if I2CDEV_IMPLEMENTATION == I2CDEV_ARDUINO_WIRE
  #include "Wire.h"
#endif

// ── Pins ──────────────────────────────────────────────────
#define INT_PIN        2      // MPU interrupt → must be pin 2 on Uno
#define ENA_PIN        5
#define IN1_PIN        6
#define IN2_PIN        7
#define IN3_PIN        9
#define IN4_PIN        8
#define ENB_PIN       10

// ── Tuning ────────────────────────────────────────────────
#define MIN_ABS_SPEED  20     // below this PWM → stop (no stall buzz)
#define FALL_THRESHOLD 40.0   // degrees from 180 → cut motors (fallen)

#define KP   22.0
#define KI  140.0
#define KD    1.5

#define MOTOR_FACTOR_LEFT   0.6
#define MOTOR_FACTOR_RIGHT  0.6

// ── Debug: set to 1 to print pitch in Serial Monitor ──────
#define LOG_INPUT 1

// ── Objects ───────────────────────────────────────────────
MPU6050 mpu;   // default address 0x68 ✓

LMotorController motorController(
  ENA_PIN, IN1_PIN, IN2_PIN,
  ENB_PIN, IN3_PIN, IN4_PIN,
  MOTOR_FACTOR_LEFT, MOTOR_FACTOR_RIGHT
);

// ── MPU state ─────────────────────────────────────────────
bool     dmpReady = false;
uint8_t  mpuIntStatus;
uint8_t  devStatus;
uint16_t packetSize;
uint16_t fifoCount;
uint8_t  fifoBuffer[64];

Quaternion  q;
VectorFloat gravity;
float       ypr[3];

// ── PID ───────────────────────────────────────────────────
double pidSetpoint = 180.0;
double pidInput    = 0.0;
double pidOutput   = 0.0;

PID pid(&pidInput, &pidOutput, &pidSetpoint, KP, KI, KD, DIRECT);

// ── ISR ───────────────────────────────────────────────────
volatile bool mpuInterrupt = false;
void dmpDataReady() { mpuInterrupt = true; }

// ── Helpers ───────────────────────────────────────────────
void driveMotors(double out) {
  // Safety: fallen over → stop
  if (abs(pidInput - 180.0) > FALL_THRESHOLD) {
    motorController.move(0, 0);
    return;
  }
  // Dead-band
  if (abs(out) < MIN_ABS_SPEED) out = 0;
  motorController.move(out, MIN_ABS_SPEED);
}

// ==========================================================
void setup() {
  // ── I2C 400 kHz ──
  #if I2CDEV_IMPLEMENTATION == I2CDEV_ARDUINO_WIRE
    Wire.begin();
    TWBR = 12;   // 400 kHz @ 16 MHz Uno
  #endif

  Serial.begin(115200);
  while (!Serial);

  // ── MPU init ──
  Serial.println(F("Initializing MPU-6050..."));
  mpu.initialize();

  if (mpu.testConnection()) {
    Serial.println(F("MPU-6050 connection SUCCESS"));
  } else {
    Serial.println(F("MPU-6050 connection FAILED — check wiring!"));
    while (1);   // halt
  }

  // ── DMP init ──
  Serial.println(F("Initializing DMP..."));
  devStatus = mpu.dmpInitialize();

  // ★ Replace these with YOUR calibration values from IMU_Zero sketch
  mpu.setXGyroOffset(220);
  mpu.setYGyroOffset(76);
  mpu.setZGyroOffset(-85);
  mpu.setZAccelOffset(1788);

  if (devStatus == 0) {
    mpu.setDMPEnabled(true);

    // ✅ FIX: use digitalPinToInterrupt() — works on all Arduino boards
    attachInterrupt(digitalPinToInterrupt(INT_PIN), dmpDataReady, RISING);
    mpuIntStatus = mpu.getIntStatus();

    dmpReady   = true;
    packetSize = mpu.dmpGetFIFOPacketSize();

    // ── PID setup ──
    pid.SetMode(AUTOMATIC);
    pid.SetSampleTime(10);
    pid.SetOutputLimits(-255, 255);

    Serial.println(F("DMP ready! Robot will start balancing..."));
    Serial.println(F("Open Serial Plotter to watch pitch angle."));
  } else {
    Serial.print(F("DMP init FAILED (code "));
    Serial.print(devStatus);
    Serial.println(F(") — usually means I2C issue"));
  }
}

// ==========================================================
void loop() {
  if (!dmpReady) return;

  // ── Fast inner loop: run PID while waiting for DMP ──
  while (!mpuInterrupt && fifoCount < packetSize) {
    pid.Compute();
    driveMotors(pidOutput);
  }

  // ── New DMP data ──
  mpuInterrupt = false;
  mpuIntStatus = mpu.getIntStatus();
  fifoCount    = mpu.getFIFOCount();

  // FIFO overflow → flush & skip
  if ((mpuIntStatus & 0x10) || fifoCount == 1024) {
    mpu.resetFIFO();
    Serial.println(F("FIFO overflow!"));
    return;
  }

  if (mpuIntStatus & 0x02) {
    while (fifoCount < packetSize)
      fifoCount = mpu.getFIFOCount();

    mpu.getFIFOBytes(fifoBuffer, packetSize);
    fifoCount -= packetSize;

    mpu.dmpGetQuaternion(&q, fifoBuffer);
    mpu.dmpGetGravity(&gravity, &q);
    mpu.dmpGetYawPitchRoll(ypr, &q, &gravity);

    // Pitch in degrees (upright ≈ 180°)
    pidInput = ypr[1] * (180.0 / M_PI) + 180.0;

    #if LOG_INPUT
      Serial.print(F("Pitch:"));
      Serial.println(pidInput);
      // Open Serial Plotter → should show ~180 when upright
    #endif
  }
}
