
// mk9-as5600-shard.cpp
// ESP32-S3 | Cosmic3D MK9 | Cosmic Polar 400 Edition (R / Theta / Z)
// ide= on 

#include "FS.h"
#include "SD.h"
#include "SPI.h"
#include "SDLogger.h"
#include "MotionMath.h"
#include <Arduino.h>
#include <ArduinoMqttClient.h>
#include <ESP32Servo.h>
#include <MD5Builder.h>
#include <Preferences.h>
#include <WiFi.h>
#include <Wire.h>

#define AS5600_ADDRESS 0x36
#define AS5600_RAW_ANGLE_H 0x0C
#define AS5600_RAW_ANGLE_L 0x0D
#define AS5600_ANGLE_H 0x0E
#define AS5600_ANGLE_L 0x0F
#define AS5600_STATUS 0x0B
#define AS5600_AGC 0x1A
#define AS5600_MAGNITUDE_H 0x1B
#define AS5600_MAGNITUDE_L 0x1C
#define TCA9548A_ADDRESS 0x70
#define I2C_SDA 8
#define I2C_SCL 9
#define I2C_TIMEOUT_MS 30

// --- Gear Ratio ---
#define GEAR_RATIO 1

// --- Cosmic Polar 400 Mechanical Configuration ---
const float R_MOTOR_PULLEY_DIAMETER_MM = 19.0f;
const float R_BED_DIAMETER_MM = 19.0f;
const float R_AS5600_COUNTS_PER_MOTOR_REV = 4096.0f;

const float RADIAL_MIN_MM = 0.0f;
const float RADIAL_MAX_RADIUS_MM = 200.0f;

const int SERVO_ZERO_DEG        = 80;  // Machine zero: servo at 90° = arm at bed center (r=0)
const int SERVO_MIN_ANGLE_DEG   = 0;   // Physical servo lower hard limit
const int SERVO_MAX_ANGLE_DEG   = 180; // Physical servo upper hard limit
const int SERVO_ARM_MAX_SWING_DEG = 60; // Max arm swing each side: 90°±60° = [30°, 150°]
// Signed swing range:
//   r < 0  (backward swing) → servo 30°  (90° - 60°)
//   r = 0  (bed center)     → servo 90°  (zero / home)
//   r > 0  (forward swing)  → servo 150° (90° + 60°)

const float Z_COUNTS_PER_MM = 68.0f;

const float HOME_X = 0.0f;
const float HOME_Y = 0.0f;
const float HOME_Z = 0.0f;
const float STEPS_PER_MM_E = 100.0f;
const long MOTION_TOLERANCE_COUNTS = 5;

// --- Speed, Acceleration & Smooth Motion Parameters ---
// Bounded maximum speeds (PWM) for ~40-50% slower, smoother motion (was unconstrained 255):
const int R_MAX_PWM       = 140; // Max R-axis PWM (was 255: ~45% reduction)
const int Z_MAX_PWM       = 140; // Max Z-axis PWM (was 255: ~45% reduction)
const int E_MAX_PWM       = 225; // Max Extruder PWM (was 255: ~46% dynamic range reduction from [190,255] to [190,225])
const int Z_HOMING_PWM    = 75;  // Z Homing downward speed (was 100: ~25% reduction, reliable contact without slamming)

const int MOTOR_MAX_PWM[4] = {R_MAX_PWM, Z_MAX_PWM, 0, E_MAX_PWM};

// Maximum acceleration/deceleration rate (PWM units per second) for smooth transitions
const float MOTOR_ACCEL_PWM_PER_S[4] = {
    250.0f, // Motor 0 (R Bed): smooth ramp ~0.45s to max speed (was infinite step)
    250.0f, // Motor 1 (Z Axis): smooth ramp ~0.45s to max speed (was infinite step)
    0.0f,   // Motor 2 (Theta MG945 Servo): controlled via THETA_MAX_SPEED_DEG_PER_S
    300.0f  // Motor 3 (Extruder E): gentle acceleration (was infinite step)
};

// Theta MG945 Servo speed limiter (degrees per second)
const float THETA_MAX_SPEED_DEG_PER_S = 45.0f; // Controlled smooth swing (was instantaneous jump ~300°/s)

// Dwell after a line has settled (corner pause). There is no longer any
// dwell INSIDE a line: lines are executed as one continuous trajectory.
const unsigned long INTER_LINE_DWELL_MS    = 50;

// --- Coordinated R-Theta motion planner (STATE_MOTION_TRACK) ---
// Each print line is one trajectory: every control tick computes the
// Cartesian point for the current time, converts it with polar IK, and
// updates the R PID setpoint and the Theta servo from that same point.
const float PLOT_FEED_MM_PER_S = 20.0f;     // nominal pen speed along a line
const float PLOT_ACCEL_MM_PER_S2 = 100.0f;   // path accel/decel (trapezoid)
const float PLOT_MIN_FEED_MM_PER_S = 0.5f;  // floor when joint limits bind
// R tracking speed limit in MOTOR counts/s. NOT MEASURED: placeholder chosen
// well below what PWM 140 should reach. Calibrate from the per-line "pkErrR"
// in the [LINE] log (large following error => lower it; ~5 counts => raise).
const float R_TRACK_MAX_COUNTS_PER_S = 500.0f;
// Planner limit for the servo; kept below THETA_MAX_SPEED_DEG_PER_S so the
// slew limiter is only a safety backstop (its engagement is counted/logged).
const float THETA_TRACK_MAX_DEG_PER_S = 36.0f;
const float Z_TRACK_MAX_MM_PER_S = 5.0f;
// Within this radius of the bed centre the bed angle is held (rotation there
// barely moves the pen). A line starting inside it first pre-rotates the bed
// to the line heading while the pen stays at the centre.
const float TRACK_CENTER_HOLD_RADIUS_MM = 0.5f;
const float TRACK_SCAN_STEP_MM = 0.25f;   // joint-rate scan resolution
const int TRACK_SCAN_MAX_SAMPLES = 800;
// Safety: abort if R falls this far behind its moving setpoint (1 motor rev).
const long R_FOLLOW_ERROR_ABORT_COUNTS = 4096;
const float THETA_SETTLE_TOL_DEG = 0.05f;
// Servo pulse range passed to attach(); also used for writeMicroseconds().
const int SERVO_PULSE_MIN_US = 500;
const int SERVO_PULSE_MAX_US = 2400;

// --- Motion safety & timing (ported from the working JEST_PID_2M sketch) ---
// Abort a move whose axes stay out of tolerance this long (reference: 15 s).
const unsigned long MOTION_TIMEOUT_MS = 15000;
// Rate limit for in-motion serial status (reference prints every 500 ms; the
// old code printed ~150 chars on EVERY PID iteration, throttling the loop).
const unsigned long MOTION_STATUS_INTERVAL_MS = 250;
// PID dt clamp: protects I/D from stale timestamps or a stalled loop.
const float PID_DT_MIN_S = 0.0002f;
const float PID_DT_MAX_S = 0.050f;
// Consecutive AS5600 read failures tolerated before motion is aborted.
const uint8_t ENCODER_MAX_CONSECUTIVE_FAILS = 5;
// Below this radius the polar angle is undefined; hold the bed angle.
const float BED_ANGLE_HOLD_RADIUS_MM = 0.01f;

const float MANUAL_JOG_MM = 10.0f;

// --- Pin Allocations ---
#define THETA_SERVO_PIN 40
#define Z_LIMIT_PIN 38 // Vertical Z limit switch

Servo servoTheta;
int currentServoAngle = SERVO_MIN_ANGLE_DEG;
static float currentServoAngleFloat = (float)SERVO_MIN_ANGLE_DEG;

/*
 * Micro SD Card SPI Pinout (ESP32-S3):
 * ------------------------------------
 * pin 1 - not used / DAT2   |  Micro SD card     |
 * pin 2 - CS (SS)   -> GPIO 10                   /
 * pin 3 - DI (MOSI) -> GPIO 11                  |__
 * pin 4 - VDD (3.3V)                            |
 * pin 5 - SCK (SCLK)-> GPIO 12  | 8 7 6 5 4 3 2 1   /
 * pin 6 - VSS (GND)             | ▄ ▄ ▄ ▄ ▄ ▄ ▄ ▄  /
 * pin 7 - DO (MISO) -> GPIO 13  | ▀ ▀ █ ▀ █ ▀ ▀ ▀ |
 * pin 8 - not used / DAT1       |_________________|
 *
 * Pin assignments on ESP32-S3:
 * CS   = GPIO 10
 * MOSI = GPIO 11
 * SCK  = GPIO 12
 * MISO = GPIO 13
 */

// --- SD Card ---
#define REASSIGN_PINS
int sck = 12;
int miso = 13;
int mosi = 11;
int cs = 10;
bool sdCardMounted = false;

// --- Heater & Thermistor ---
#define THERMISTOR_PIN 2
#define HEATER_PIN 21
#define MAX_TEMP 280
#define HYSTERESIS 2.0f
#define SETPOINT 0 // Updated at runtime via MQTT: hotendtemp/VALUE
#define SERIES_RESISTOR 4700.0f
#define BETA 3950.0f

#define BED_THERMISTOR_PIN 1
#define BED_HEATER_PIN 47
#define BED_MAX_TEMP 130
#define BED_HYSTERESIS 2.0f
#define BED_SETPOINT 0 // Updated at runtime via MQTT: bedtemp/VALUE
#define BED_SERIES_RESISTOR 4700.0f
#define BED_BETA 3950.0f

#define ADC_MAX 4095.0f
#define T0 25.0f
#define T0_K (T0 + 273.15f)
#define HEATER_POLL_MS 500

bool hotendHeaterOn = false;
bool bedHeaterOn = false;
volatile float hotendSetpoint = SETPOINT;
volatile float bedSetpoint = BED_SETPOINT;

// --- WiFi & MQTT ---
const char *MQTT_BROKER = "broker.emqx.io";

#define TOPIC_START_file_start_stop "file_transfer/start"
#define TOPIC_STOP "file_transfer/data"
#define TOPIC_xyz_move "motor/xyz_move"
#define TOPIC_ACK "file_transfer/ack" // outbound only
#define MOTOR_START "motor/start"
#define MOTOR_STOP "motor/stop"

bool messageReceived = false;

// --- Cartesian State ---
float currentX = HOME_X;
float currentY = HOME_Y;
float currentZ = HOME_Z;
String topicBuffer = "";
String payloadBuffer = "";

WiFiClient wifiClient;
MqttClient mqttClient(wifiClient);

// --- NVS ---
Preferences prefs;
long lastReceivedChunk = -1;
unsigned long lastAttemptTime = 0;
const unsigned long reconnectDelay = 5000;
bool printedLostMsg = false;
bool fileReceiving = false;
String fileName = "";
int totalChunks = 0;
String expectedChecksum = "";

// --- Motor Pins ---
// Motor 0: R (Bed Rotation) DC Motor
// Motor 1: Z (Vertical Height) DC Motor
// Motor 2: Reserved for MG945 PWM Servo (no DC H-Bridge driver)
// Motor 3: E (Extruder) DC/Stepper Driver
#define motorPinA1 16 // R Motor Pin 1
#define motorPinA2 15 // R Motor Pin 2
#define motorPinB1 14 // Z Motor Pin 1
#define motorPinB2 7  // Z Motor Pin 2
#define motorPinc1 5  // E Motor Pin 1
#define motorPinc2 6  // E Motor Pin 2
#define motorPind1 4  // Auxiliary Pin 1
#define motorPind2 3  // Auxiliary Pin 2

// --- Encoder & Motion State ---
// Index 0: R (Bed), Index 1: Z (Height), Index 2: Theta (Servo), Index 3: E
// (Extruder)
volatile long encoderCount[4] = {0, 0, 0, 0};
volatile int rotation[4] = {0, 0, 0, 0};
volatile long setpoint[4] = {0, 0, 0, 0};
volatile uint16_t rawEncoderAngle[4] = {0, 0, 0, 0};
long lastAngle[4] = {0, 0, 0, 0};
long totalRotations[4] = {0, 0, 0, 0};
static long rawAccumulator[4] = {0, 0, 0, 0};
static float currentAppliedPwm[4] = {0.0f, 0.0f, 0.0f, 0.0f};

// --- PID Tuning Parameters ---
// Motor 0 (R Bed): Closed-loop DC PID
// Motor 1 (Z Axis): Closed-loop DC PID
// Motor 2 (Theta Servo): Direct PWM control (no PID)
// Motor 3 (Extruder E): Closed-loop DC/Stepper PID
float Kp[4] = {4.0f, 2.0f, 0.0f, 0.25f};
float Ki[4] = {0.18f, 0.05f, 0.05f, 0.0f};
float Kd[4] = {0.35f, 0.5f, 0.5f, 0.05f};
long prevError[4] = {0, 0, 0, 0};
// Integral starts at zero (was 100.0 on every axis, a built-in windup bias of
// Ki*100 PWM on the first command after boot).
float integral[4] = {0.0f, 0.0f, 0.0f, 0.0f};
const float INTEGRAL_LIMIT = 1000.0f; // unchanged production clamp
// Integral active zone per axis (counts). R uses the reference sketch's
// anti-windup zone (integrate only within +/-100 counts of target).
// 0 = always integrate = legacy behaviour, kept for Z and E so the working Z
// axis is not retuned.
const long INTEGRAL_ACTIVE_ZONE[4] = {100, 0, 0, 0};
unsigned long lastTimePID = 0; // micros() timestamp of the previous PID step

// --- Encoder feedback validity (per axis) ---
bool encoderPresent[4] = {false, false, false, false};     // read OK at init
bool encoderAngleValid[4] = {false, false, false, false};  // baseline valid
uint8_t encoderFailCount[4] = {0, 0, 0, 0};
bool encoderFault[4] = {false, false, false, false}; // latched until re-read

// --- Motion supervision ---
unsigned long motionTargetStartMs = 0; // when the current target was issued
bool directAxisMove = false; // serial "R <deg>" / "Z <mm>" test move active
float currentE = 0.0f;       // last commanded E (start point of next line)

// --- SD File Handle ---
File file;
int totalLines = 0;
int myconut = 0;

// AS5600 Multiplexer Channel Mapping (axis index -> TCA9548A channel):
// Axis 0 (R, pins 16/15) -> Channel 1   (same motor/encoder as JEST_PID_2M
//                                         motor B and BEDMANUALJOG BED_MOTOR)
// Axis 1 (Z, pins 14/7)  -> Channel 0
// Axis 2 (Theta servo)   -> Channel 2 (unused, no encoder)
// Axis 3 (E, pins 5/6)   -> Channel 3
const uint8_t motorToChannel[4] = {1, 0, 2, 3};
bool as5600Ready = false;
bool mk9CoreReady = false;

// --- State Machine ---
enum SystemState {
  STATE_IDLE,
  STATE_HOMING_SEEK,
  STATE_HOMING_ZERO,
  STATE_HOMING_STANDOFF,
  STATE_MOTION_OPEN,
  STATE_MOTION_READ_LINE,
  STATE_MOTION_PID,
  STATE_MOTION_TRACK, // coordinated R-Theta line trajectory
  STATE_MOTION_DWELL,
  STATE_MOTION_DONE,
  STATE_MOTION_PAUSED,
  STATE_MANUAL_XYZ
};

volatile SystemState sysState = STATE_IDLE;
bool r_home = false, z_home = false, theta_home = false;
long setpointHome[4] = {0, -680, 0,
                        0}; // Index 1: Z Standoff (-680 counts = 10 mm UP)
unsigned long dwellStart = 0;

bool manualMovePending = false;
float manualMoveDeltaX = 0.0f;
float manualMoveDeltaY = 0.0f;
float manualMoveDeltaZ = 0.0f;
long manualTarget[4] = {0, 0, 0, 0};
int manualServoTarget = SERVO_MIN_ANGLE_DEG;
SystemState pausedPrintState = STATE_IDLE;

// --- Cartesian Segmenter Struct ---
// (Defined in cosmic3d-led-test-esp-32_S3.ino to avoid forward declaration
// errors during Arduino compilation)

// --- Active coordinated line (STATE_MOTION_TRACK) ---
enum TrackPhase { TRK_PREROTATE, TRK_TRACK, TRK_SETTLE };
struct TrackedLine {
  float x0, y0, z0, e0;  // start (commanded position when planned)
  float x1, y1, z1, e1;  // end (line target)
  float dx, dy, dz, de;
  float length;          // XYZ path length, mm
  MoveProfile prof;      // s(t) along the line
  LineRates rates;       // worst-case joint rates found by the scan
  float vPlanned;        // path speed after joint limits, mm/s
  TrackPhase phase;
  unsigned long startUs; // t = 0 of s(t)
  float servoEndDeg;     // exact servo target at the line end
  long peakErrR, peakErrZ;
  uint32_t ticks, servoClampTicks;
  unsigned long maxTickUs;
};
TrackedLine trk;

bool isActivePrintState(int state) {
  return state == STATE_MOTION_OPEN || state == STATE_MOTION_READ_LINE ||
         state == STATE_MOTION_PID || state == STATE_MOTION_TRACK ||
         state == STATE_MOTION_DWELL;
}

bool isPrinterActive() { return isActivePrintState(sysState); }

// =============================================================================
// POLAR CONVERSION KINEMATICS & HELPERS
// =============================================================================

// Single conversion point bed-degrees -> R motor encoder counts. The encoder
// is on the motor shaft (GEAR_RATIO == 1), so the pulley ratio is applied
// here exactly once and never again in the encoder path.
long bedAngleToMotorCounts(float bedAngleDeg) {
  return bedDegToMotorCounts((double)bedAngleDeg, (double)R_BED_DIAMETER_MM,
                             (double)R_MOTOR_PULLEY_DIAMETER_MM,
                             (double)R_AS5600_COUNTS_PER_MOTOR_REV);
}

// radialMm accepts SIGNED values:
//   +radialMm → forward swing  (servo 90° → 150°)
//   -radialMm → backward swing (servo 90° →  30°)
// Useful when bed rotation can be avoided by swinging the arm the other way.
int radialMmToServoAngle(float radialMm) {
  // Clamp to physical reach: -200mm to +200mm
  radialMm = constrain(radialMm, -RADIAL_MAX_RADIUS_MM, RADIAL_MAX_RADIUS_MM);
  // Exact kinematic formula: alpha = 2*asin(|r| / (2*R)), signed by direction
  float absR = fabs(radialMm);
  float armSwingDeg = (absR > 0.001f)
    ? degrees(2.0f * asin(absR / (2.0f * RADIAL_MAX_RADIUS_MM)))
    : 0.0f;
  // Apply sign: negative radial = backward swing = subtract from zero
  if (radialMm < 0.0f) armSwingDeg = -armSwingDeg;
  int angle = SERVO_ZERO_DEG + (int)lroundf(armSwingDeg);
  return constrain(angle, SERVO_MIN_ANGLE_DEG, SERVO_MAX_ANGLE_DEG);
}

long zMmToEncoderCounts(float zMm) {
  return (long)lroundf(zMm * Z_COUNTS_PER_MM);
}

// Last pulse sent by writeServoDegF(); -1 = unknown (an integer write()
// happened), forcing the next fractional write to be sent.
static int currentServoPulseUs = -1;

void setThetaServoAngle(int angle) {
  currentServoAngle =
      constrain(angle, SERVO_MIN_ANGLE_DEG, SERVO_MAX_ANGLE_DEG);
  currentServoAngleFloat = (float)currentServoAngle;
  servoTheta.write(currentServoAngle);
  currentServoPulseUs = -1;
}

// Fractional-degree servo command. servo.write(int) only has 1 deg steps,
// which on this swing arm is ~3.5 mm of radius per step; microseconds give
// ~0.1 deg (~0.35 mm). Only sends a pulse when it actually changes.
void writeServoDegF(float deg) {
  deg = constrain(deg, (float)SERVO_MIN_ANGLE_DEG, (float)SERVO_MAX_ANGLE_DEG);
  currentServoAngleFloat = deg;
  currentServoAngle = (int)lroundf(deg);
  int us = servoDegToPulseUs(deg, SERVO_PULSE_MIN_US, SERVO_PULSE_MAX_US);
  if (us != currentServoPulseUs) {
    currentServoPulseUs = us;
    servoTheta.writeMicroseconds(us);
  }
}

// Tracking-mode servo update: follows the planner's fractional target, with
// THETA_MAX_SPEED_DEG_PER_S kept as a safety slew clamp. Never blocks.
// Returns true when the clamp limited this step (the planner keeps the
// servo below the clamp, so this should stay at zero; it is logged).
bool trackThetaServo(float targetDeg, float dt) {
  float maxDelta = THETA_MAX_SPEED_DEG_PER_S * dt;
  if (maxDelta <= 0.0f)
    maxDelta = 0.05f;
  float diff = targetDeg - currentServoAngleFloat;
  if (fabsf(diff) <= maxDelta) {
    writeServoDegF(targetDeg);
    return false;
  }
  writeServoDegF(currentServoAngleFloat + (diff > 0.0f ? maxDelta : -maxDelta));
  return true;
}

// Controlled, smooth servo slew rate limiter to prevent jerking and maintain synchronization
bool updateThetaServo(int targetAngle, float dt) {
  targetAngle = constrain(targetAngle, SERVO_MIN_ANGLE_DEG, SERVO_MAX_ANGLE_DEG);
  float maxDelta = THETA_MAX_SPEED_DEG_PER_S * dt;
  if (maxDelta <= 0.0f) maxDelta = 0.5f;

  float diff = (float)targetAngle - currentServoAngleFloat;
  if (fabsf(diff) <= maxDelta) {
    currentServoAngleFloat = (float)targetAngle;
  } else if (diff > 0.0f) {
    currentServoAngleFloat += maxDelta;
  } else {
    currentServoAngleFloat -= maxDelta;
  }

  int angleInt = (int)lroundf(currentServoAngleFloat);
  angleInt = constrain(angleInt, SERVO_MIN_ANGLE_DEG, SERVO_MAX_ANGLE_DEG);

  if (angleInt != currentServoAngle) {
    currentServoAngle = angleInt;
    servoTheta.write(currentServoAngle);
    currentServoPulseUs = -1;
  }

  return (currentServoAngle == targetAngle);
}

static float lastBedAngleDeg = 0.0f;
static float accumulatedBedAngleDeg = 0.0f;

bool calculatePolarIK(float nozzleX, float nozzleY, float nozzleZ,
                      long &targetR_counts, int &targetTheta_servoAngle,
                      long &targetZ_counts) {

  float radialR = sqrtf(nozzleX * nozzleX + nozzleY * nozzleY);
  if (radialR > RADIAL_MAX_RADIUS_MM) {
    Serial.printf("[KINEMATICS] Radial distance %.2f mm exceeds maximum radius "
                  "%.2f mm.\n",
                  radialR, RADIAL_MAX_RADIUS_MM);
    return false;
  }

  if (!isfinite(radialR) || !isfinite(nozzleZ)) {
    return false;
  }

  // Continuous multi-turn angle accumulation via shortest angular step.
  // At the bed centre the polar angle is undefined (atan2(0,0) = 0 used to
  // snap the bed back to 0 deg); the previous bed angle is held instead.
  advanceBedAngle(nozzleX, nozzleY, BED_ANGLE_HOLD_RADIUS_MM, lastBedAngleDeg,
                  accumulatedBedAngleDeg);

  targetR_counts = bedAngleToMotorCounts(accumulatedBedAngleDeg);
  targetTheta_servoAngle = radialMmToServoAngle(radialR);
  targetZ_counts = zMmToEncoderCounts(nozzleZ);
  Serial.printf("[IK] r=%.2f mm bed=%.3f deg -> R=%ld counts\n", radialR,
                accumulatedBedAngleDeg, targetR_counts);

  return isfinite(accumulatedBedAngleDeg);
}

// Same polar IK as calculatePolarIK() (same bed-angle accumulation, same
// swing-arm servo formula, same Z scaling) but silent, with a fractional
// servo angle, and advancing the bed-angle state passed in (the live globals
// when executing, copies when planning). Called every control tick.
bool polarTargetsFor(float x, float y, float z, float holdRadiusMm,
                     float &lastRawDeg, float &accDeg, long &rCounts,
                     float &servoDeg, long &zCounts) {
  float r = sqrtf(x * x + y * y);
  if (!isfinite(r) || !isfinite(z))
    return false;
  if (r > RADIAL_MAX_RADIUS_MM + 0.001f)
    return false;
  advanceBedAngle(x, y, holdRadiusMm, lastRawDeg, accDeg);
  rCounts = bedAngleToMotorCounts(accDeg);
  servoDeg = radialMmToServoDegF(r, RADIAL_MAX_RADIUS_MM, (float)SERVO_ZERO_DEG,
                                 (float)SERVO_MIN_ANGLE_DEG,
                                 (float)SERVO_MAX_ANGLE_DEG);
  zCounts = zMmToEncoderCounts(z);
  return isfinite(accDeg);
}

// Bumpless PID (re)start for one axis: clears the integral and seeds the
// derivative history with the current error so the first D term is zero
// instead of Kd*error/dt (a full-PWM kick at the start of every segment).
void resetAxisPID(int i, long target) {
  integral[i] = 0.0f;
  prevError[i] = target - encoderCount[i];
  currentAppliedPwm[i] = 0.0f;
}

// Called whenever new targets are issued to the DC axes.
void beginNewTargets(const long targets[4]) {
  for (int i = 0; i < 4; i++) {
    if (i == 2)
      continue; // Theta servo has no PID
    resetAxisPID(i, targets[i]);
  }
  lastTimePID = micros();
  motionTargetStartMs = millis();
}

// Elapsed PID time in seconds (micros resolution, clamped).
float pidElapsedSeconds() {
  unsigned long nowUs = micros();
  float dt = (float)(nowUs - lastTimePID) / 1000000.0f;
  lastTimePID = nowUs;
  if (dt < PID_DT_MIN_S)
    dt = PID_DT_MIN_S;
  if (dt > PID_DT_MAX_S)
    dt = PID_DT_MAX_S;
  return dt;
}

void resetManualXYZTarget() {
  manualTarget[0] = encoderCount[0];   // R DC motor
  manualTarget[1] = encoderCount[1];   // Z DC motor
  manualTarget[2] = currentServoAngle; // Theta Servo
  manualTarget[3] = encoderCount[3];   // E motor
  beginNewTargets(manualTarget);
}

void queueManualMove(float dx, float dy, float dz) {
  manualMoveDeltaX = dx;
  manualMoveDeltaY = dy;
  manualMoveDeltaZ = dz;
  manualMovePending = true;
}

void applyPendingManualMove() {
  if (!manualMovePending)
    return;

  float nextX = currentX + manualMoveDeltaX;
  float nextY = currentY + manualMoveDeltaY;
  float nextZ = currentZ + manualMoveDeltaZ;

  long targetR_counts = 0, targetZ_counts = 0;
  int targetTheta_servoAngle = SERVO_MIN_ANGLE_DEG;

  if (calculatePolarIK(nextX, nextY, nextZ, targetR_counts,
                       targetTheta_servoAngle, targetZ_counts)) {
    currentX = nextX;
    currentY = nextY;
    currentZ = nextZ;
    manualTarget[0] = targetR_counts;
    manualTarget[1] = targetZ_counts;
    manualServoTarget = targetTheta_servoAngle;

    Serial.printf("[MANUAL] XYZ: %.2f %.2f %.2f → Targets (R-counts:%ld "
                  "Theta-deg:%d Z-counts:%ld)\n",
                  currentX, currentY, currentZ, targetR_counts,
                  targetTheta_servoAngle, targetZ_counts);

    beginNewTargets(manualTarget);
  } else {
    Serial.println(
        "[MANUAL] Polar kinematics calculation failed, move discarded.");
  }

  manualMovePending = false;
  manualMoveDeltaX = 0.0f;
  manualMoveDeltaY = 0.0f;
  manualMoveDeltaZ = 0.0f;
}

// =============================================================================
// NVS
// =============================================================================
void saveState() {
  prefs.putString("fileName", fileName);
  prefs.putInt("totalChunks", totalChunks);
  prefs.putInt("lastChunk", lastReceivedChunk);
  prefs.putString("checksum", expectedChecksum);
  Serial.println("[NVS] State saved.");
}

void restoreState() {
  fileName = prefs.getString("fileName", "");
  totalChunks = prefs.getInt("totalChunks", 0);
  lastReceivedChunk = prefs.getInt("lastChunk", -1);
  expectedChecksum = prefs.getString("checksum", "");
  Serial.println("[NVS] State restored.");
  Serial.print("[NVS]   fileName: ");
  Serial.println(fileName);
  Serial.print("[NVS]   totalChunks: ");
  Serial.println(totalChunks);
  Serial.print("[NVS]   lastChunk: ");
  Serial.println(lastReceivedChunk);
}

void loadState() {
  lastReceivedChunk = prefs.getLong("lastChunk", -1);
  Serial.print("[NVS] Last chunk: ");
  Serial.println(lastReceivedChunk);
}

// =============================================================================
// SD CARD HELPERS & INITIALIZATION
// =============================================================================
void listDir(fs::FS &fs, const char *dirname, uint8_t levels) {
  Serial.printf("[SD] Listing directory: %s\n", dirname);

  File root = fs.open(dirname);
  if (!root) {
    Serial.println("[SD] Failed to open directory");
    return;
  }
  if (!root.isDirectory()) {
    Serial.println("[SD] Not a directory");
    return;
  }

  File file = root.openNextFile();
  while (file) {
    if (file.isDirectory()) {
      Serial.print("  DIR : ");
      Serial.println(file.name());
      if (levels) {
        listDir(fs, file.path(), levels - 1);
      }
    } else {
      Serial.print("  FILE: ");
      Serial.print(file.name());
      Serial.print("  SIZE: ");
      Serial.println(file.size());
    }
    file = root.openNextFile();
  }
}

void createDir(fs::FS &fs, const char *path) {
  Serial.printf("[SD] Creating Dir: %s\n", path);
  if (fs.mkdir(path)) {
    Serial.println("[SD] Dir created");
  } else {
    Serial.println("[SD] mkdir failed");
  }
}

void removeDir(fs::FS &fs, const char *path) {
  Serial.printf("[SD] Removing Dir: %s\n", path);
  if (fs.rmdir(path)) {
    Serial.println("[SD] Dir removed");
  } else {
    Serial.println("[SD] rmdir failed");
  }
}

void readFile(fs::FS &fs, const char *path) {
  Serial.printf("[SD] Reading file: %s\n", path);

  File file = fs.open(path);
  if (!file) {
    Serial.println("[SD] Failed to open file for reading");
    return;
  }

  Serial.print("[SD] Read from file: ");
  while (file.available()) {
    Serial.write(file.read());
  }
  Serial.println();
  file.close();
}

void writeFile(fs::FS &fs, const char *path, const char *message) {
  File f = fs.open(path, FILE_WRITE);
  if (!f) {
    Serial.println("[SD] Write open failed.");
    return;
  }
  f.print(message) ? Serial.println("[SD] Written.")
                   : Serial.println("[SD] Write failed.");
  f.close();
}

void appendFile(fs::FS &fs, const char *path, const char *message) {
  Serial.printf("[SD] Appending to file: %s\n", path);

  File file = fs.open(path, FILE_APPEND);
  if (!file) {
    Serial.println("[SD] Failed to open file for appending");
    return;
  }
  if (file.print(message)) {
    Serial.println("[SD] Message appended✅");
  } else {
    Serial.println("[SD] Append failed");
  }
  file.close();
}

void renameFile(fs::FS &fs, const char *path1, const char *path2) {
  Serial.printf("[SD] Renaming file %s to %s\n", path1, path2);
  if (fs.rename(path1, path2)) {
    Serial.println("[SD] File renamed");
  } else {
    Serial.println("[SD] Rename failed");
  }
}

void deleteFile(fs::FS &fs, const char *path) {
  Serial.printf("[SD] Deleting file: %s\n", path);
  if (fs.remove(path)) {
    Serial.println("[SD] File deleted");
  } else {
    Serial.println("[SD] Delete failed");
  }
}

void testFileIO(fs::FS &fs, const char *path) {
  File file = fs.open(path);
  static uint8_t buf[512];
  size_t len = 0;
  uint32_t start = millis();
  uint32_t end = start;
  if (file) {
    len = file.size();
    size_t flen = len;
    start = millis();
    while (len) {
      size_t toRead = len;
      if (toRead > 512) {
        toRead = 512;
      }
      file.read(buf, toRead);
      len -= toRead;
    }
    end = millis() - start;
    Serial.printf("[SD] %lu bytes read for %" PRIu32 " ms\n",
                  (unsigned long)flen, end);
    file.close();
  } else {
    Serial.println("[SD] Failed to open file for reading test");
  }

  file = fs.open(path, FILE_WRITE);
  if (!file) {
    Serial.println("[SD] Failed to open file for writing test");
    return;
  }

  size_t i;
  start = millis();
  for (i = 0; i < 2048; i++) {
    file.write(buf, 512);
  }
  end = millis() - start;
  Serial.printf("[SD] %u bytes written for %" PRIu32 " ms\n", 2048 * 512, end);
  file.close();
}

int countLinesInFile(fs::FS &fs, const char *path) {
  File tempFile = fs.open(path);
  if (!tempFile) {
    Serial.println("[SD] Line count open failed.");
    return -1;
  }
  int lineCount = 0;
  while (tempFile.available()) {
    if (tempFile.read() == '\n')
      lineCount++;
  }
  if (tempFile.size() > 0 && tempFile.peek() != '\n')
    lineCount++;
  tempFile.close();
  Serial.printf("[SD] Lines in %s: %d\n", path, lineCount);
  return lineCount;
}

bool initSD() {
#ifdef REASSIGN_PINS
  SPI.begin(sck, miso, mosi, cs);
  if (!SD.begin(cs)) {
#else
  if (!SD.begin()) {
#endif
    Serial.println("Card Mount Failed");
    SD.end();
    sdCardMounted = false;
    return false;
  }
  uint8_t cardType = SD.cardType();

  if (cardType == CARD_NONE) {
    Serial.println("No SD card attached");
    SD.end();
    sdCardMounted = false;
    return false;
  }

  Serial.print("SD Card Type: ");
  if (cardType == CARD_MMC) {
    Serial.println("MMC");
  } else if (cardType == CARD_SD) {
    Serial.println("SDSC");
  } else if (cardType == CARD_SDHC) {
    Serial.println("SDHC");
  } else {
    Serial.println("UNKNOWN");
  }

  uint64_t cardSize = SD.cardSize() / (1024 * 1024);
  Serial.print("SD Card Size: ");
  Serial.print(cardSize);
  Serial.println("MB");

  // totalBytes()/usedBytes() call f_getfree(), which walks the entire FAT when
  // the card's FSINFO free count is invalid — minutes on a multi-GB card over
  // SPI. Keep it out of boot; query on demand with the "SD?" serial command.
  Serial.println("[SD] Free-space scan skipped at boot (send \"SD?\" to query)");

  sdCardMounted = true;
  return true;
}

void printSDUsage() {
  if (!sdCardMounted) {
    Serial.println("[SD] Card not mounted.");
    return;
  }
  Serial.println("[SD] Scanning FAT for free space (may be slow)...");
  Serial.flush();
  unsigned long t0 = millis();
  uint64_t totalMB = SD.totalBytes() / (1024 * 1024);
  uint64_t usedMB = SD.usedBytes() / (1024 * 1024);
  Serial.printf("[SD] Total space: %lluMB | Used space: %lluMB (scan %lu ms)\n",
                totalMB, usedMB, millis() - t0);
}

String readNextLine() {
  String s = "";
  if (sdCardMutex && xSemaphoreTake(sdCardMutex, pdMS_TO_TICKS(100)) == pdTRUE) {
    if (file && file.available()) {
      s = file.readStringUntil('\n');
    }
    xSemaphoreGive(sdCardMutex);
  } else if (file && file.available()) {
    s = file.readStringUntil('\n');
  }
  return s;
}

bool parseCartesianLine(String line, float &x, float &y, float &z, float &e) {
  line.trim();
  if (line.length() == 0)
    return false;

  line.replace(",", " ");
  line.replace(";", " ");

  float val1, val2, val3, val4, val5;
  int parsedCount =
      sscanf(line.c_str(), "%f %f %f %f %f", &val1, &val2, &val3, &val4, &val5);

  if (parsedCount == 5) {
    x = val1;
    y = val2;
    z = val3;
    e = val5;
    return true;
  } else if (parsedCount == 4) {
    x = val1;
    y = val2;
    z = val3;
    e = val4;
    return true;
  }
  return false;
}

// =============================================================================
// THERMISTOR — Steinhart-Hart B-parameter. Returns °C, -1 on fault.
// =============================================================================
float readThermistorC(int pin, float seriesResistor, float beta) {
  long sum = 0;
  const int samples = 32;
  for (int i = 0; i < samples; i++) {
    sum += analogRead(pin);
    delayMicroseconds(100);
  }
  float adcValue = (float)sum / samples;

  if (adcValue <= 5.0f || adcValue >= 4090.0f)
    return -1.0f;
  float resistance = seriesResistor * (ADC_MAX / adcValue - 1.0f);
  float steinhart = log(resistance / 100000.0f);
  steinhart /= beta;
  steinhart += 1.0f / (T0 + 273.15f);
  return (1.0f / steinhart) - 273.15f;
}

// =============================================================================
// I2C / AS5600 LOW-LEVEL
// =============================================================================
bool selectI2CChannel(uint8_t channel) {
  if (channel > 7)
    return false;
  Wire.beginTransmission(TCA9548A_ADDRESS);
  Wire.write(1 << channel);
  uint8_t err = Wire.endTransmission();
  if (err != 0) {
    Serial.printf("[I2C] TCA9548A select ch %u failed (err=%u)\n", channel,
                  err);
    return false;
  }
  return true;
}

void disableAllI2CChannels() {
  Wire.beginTransmission(TCA9548A_ADDRESS);
  Wire.write(0);
  Wire.endTransmission();
}

uint16_t readAS5600Register16(uint8_t reg) {
  Wire.beginTransmission(AS5600_ADDRESS);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0)
    return 0;

  size_t n =
      Wire.requestFrom((uint8_t)AS5600_ADDRESS, (uint8_t)2, (uint8_t) true);
  if (n >= 2 && Wire.available() >= 2) {
    uint16_t high = Wire.read();
    uint16_t low = Wire.read();
    return (high << 8) | low;
  }
  return 0;
}

uint8_t readAS5600Register8(uint8_t reg) {
  Wire.beginTransmission(AS5600_ADDRESS);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0)
    return 0;

  size_t n =
      Wire.requestFrom((uint8_t)AS5600_ADDRESS, (uint8_t)1, (uint8_t) true);
  if (n >= 1 && Wire.available())
    return Wire.read();
  return 0;
}

uint16_t readRawAngle() { return readAS5600Register16(AS5600_RAW_ANGLE_H); }

// Raw angle with an explicit success flag (as readAS5600RawAngle() in the
// working reference). readRawAngle() returns 0 on failure, which is
// indistinguishable from a real angle of 0 and must not feed the PID.
bool readRawAngleChecked(uint16_t &angle) {
  Wire.beginTransmission(AS5600_ADDRESS);
  Wire.write(AS5600_RAW_ANGLE_H);
  if (Wire.endTransmission(false) != 0)
    return false;
  size_t n =
      Wire.requestFrom((uint8_t)AS5600_ADDRESS, (uint8_t)2, (uint8_t) true);
  if (n < 2 || Wire.available() < 2)
    return false;
  uint16_t high = Wire.read();
  uint16_t low = Wire.read();
  angle = ((high << 8) | low) & 0x0FFF;
  return true;
}
uint16_t readAngle() { return readAS5600Register16(AS5600_ANGLE_H); }
uint8_t readStatus() { return readAS5600Register8(AS5600_STATUS); }
uint8_t readAGC() { return readAS5600Register8(AS5600_AGC); }
uint16_t readMagnitude() { return readAS5600Register16(AS5600_MAGNITUDE_H); }

bool probeI2CDevice(uint8_t address) {
  Wire.beginTransmission(address);
  return Wire.endTransmission() == 0;
}

bool isMagnetDetected() {
  uint8_t status = readStatus();
  return (status & 0x20) && !(status & 0x18);
}

// =============================================================================
// ENCODER UPDATE
// Accumulates raw delta, divides by GEAR_RATIO into encoderCount[].
// Remainder preserved in rawAccumulator[] between calls.
// A failed I2C read is skipped (lastAngle untouched); after
// ENCODER_MAX_CONSECUTIVE_FAILS in a row the axis is flagged encoderFault[]
// and re-baselined on the next good read. Axes whose encoder was not found at
// init are left untouched, exactly as before.
// =============================================================================
void updateEncoderFromAS5600(int motorIndex) {
  if (motorIndex == 2)
    return; // Motor 2 is Theta MG945 Servo (no AS5600)
  if (!as5600Ready)
    return;
  if (!encoderPresent[motorIndex])
    return;

  uint16_t currentAngle = 0;
  bool readOk = selectI2CChannel(motorToChannel[motorIndex]);
  if (readOk) {
    delayMicroseconds(100);
    readOk = readRawAngleChecked(currentAngle);
  }

  long diff = 0;
  int rotationStep = 0;
  int result = encoderTrackSample(
      readOk, currentAngle, lastAngle[motorIndex],
      encoderAngleValid[motorIndex], encoderFailCount[motorIndex],
      ENCODER_MAX_CONSECUTIVE_FAILS, diff, rotationStep);

  if (result == ENC_SAMPLE_FAULT) {
    if (!encoderFault[motorIndex]) {
      Serial.printf("[ENC] Axis %d: %u consecutive AS5600 read failures - "
                    "feedback lost.\n",
                    motorIndex, encoderFailCount[motorIndex]);
    }
    encoderFault[motorIndex] = true;
    disableAllI2CChannels();
    return;
  }
  if (result == ENC_SAMPLE_FAILED) {
    disableAllI2CChannels();
    return;
  }

  rawEncoderAngle[motorIndex] = currentAngle;
  if (result == ENC_SAMPLE_BASELINE) {
    if (encoderFault[motorIndex]) {
      Serial.printf("[ENC] Axis %d: feedback restored (re-baselined; "
                    "position may have shifted - re-home advised).\n",
                    motorIndex);
    }
    encoderFault[motorIndex] = false;
    disableAllI2CChannels();
    return;
  }

  totalRotations[motorIndex] += rotationStep;

  if (motorIndex == 1) {
    diff = -diff;
  }

  rawAccumulator[motorIndex] += diff;
  long motorCounts = rawAccumulator[motorIndex] / GEAR_RATIO;

  if (motorCounts != 0) {
    encoderCount[motorIndex] += motorCounts;
    rawAccumulator[motorIndex] -= motorCounts * GEAR_RATIO;
  }

  // lastAngle[] already advanced by encoderTrackSample().
  disableAllI2CChannels();
}

// (Re)establish an axis' encoder baseline from a fresh read. Used at init and
// at homing so a failed read can never become a phantom 0-angle baseline.
bool baselineEncoder(int i) {
  encoderAngleValid[i] = false;
  encoderFailCount[i] = 0;
  if (!as5600Ready || !selectI2CChannel(motorToChannel[i]))
    return false;
  delay(5);
  uint16_t angle = 0;
  if (!readRawAngleChecked(angle))
    return false;
  lastAngle[i] = angle;
  rawEncoderAngle[i] = angle;
  encoderAngleValid[i] = true;
  encoderPresent[i] = true;
  encoderFault[i] = false;
  return true;
}

// True if R or Z (always closed-loop) has no valid feedback, or E's encoder
// was found at init and has since lost feedback. Motion is refused/aborted
// rather than driving a DC motor open-loop.
bool controlledEncoderFault(bool includeE) {
  // Mux lost/degraded at init: updateEncoderFromAS5600() returns early for
  // every axis, so counts would freeze while the motors run.
  if (!as5600Ready)
    return true;
  for (int i = 0; i < 2; i++) {
    if (!encoderPresent[i] || encoderFault[i])
      return true;
  }
  return includeE && encoderPresent[3] && encoderFault[3];
}

// =============================================================================
// AS5600 INIT
// =============================================================================
void initAS5600() {
  Wire.begin(I2C_SDA, I2C_SCL);
  Wire.setClock(400000);
  Wire.setTimeOut(I2C_TIMEOUT_MS);
  Serial.println("[AS5600] Initializing TCA9548A & AS5600 Encoders...");

  if (!probeI2CDevice(TCA9548A_ADDRESS)) {
    Serial.println(
        "[AS5600] TCA9548A not detected at 0x70. Encoder subsystem disabled.");
    as5600Ready = false;
    return;
  }

  as5600Ready = true;

  Serial.println("[I2C SCAN] Scanning TCA9548A channels for AS5600 (0x36)...");
  for (uint8_t ch = 0; ch < 8; ch++) {
    if (selectI2CChannel(ch)) {
      delay(5);
      if (probeI2CDevice(AS5600_ADDRESS)) {
        Serial.printf("[I2C SCAN] Found AS5600 encoder on channel %u\n", ch);
      }
    }
  }
  disableAllI2CChannels();

  for (int i = 0; i < 4; i++) {
    if (i == 2)
      continue; // Skip Motor 2 (Theta MG945 Servo)
    if (!selectI2CChannel(motorToChannel[i])) {
      as5600Ready = false;
      Serial.printf("[AS5600] Axis %d (Ch %d) unavailable.\n", i,
                    motorToChannel[i]);
      continue;
    }
    delay(5);

    uint16_t angle = 0;
    bool angleOk = readRawAngleChecked(angle);
    uint8_t status = readStatus();
    uint16_t magnitude = readMagnitude();
    uint8_t agc = readAGC();
    bool magOK = isMagnetDetected();

    Serial.printf("[AS5600] Axis %d (Ch %d): Angle=%u%s Status=0x%02X Mag=%u "
                  "AGC=%u Magnet=%s\n",
                  i, motorToChannel[i], angle, angleOk ? "" : " (READ FAILED)",
                  status, magnitude, agc, magOK ? "✓ OK" : "✗ MISSING!");

    encoderPresent[i] = angleOk;
    encoderAngleValid[i] = angleOk;
    encoderFailCount[i] = 0;
    encoderFault[i] = false;
    rawEncoderAngle[i] = angle;
    lastAngle[i] = angle;
    encoderCount[i] = 0;
    rawAccumulator[i] = 0;
    totalRotations[i] = 0;
    if (!angleOk && i != 3) {
      Serial.printf("[AS5600] WARNING: Axis %d has no valid feedback; "
                    "closed-loop moves will be refused.\n",
                    i);
    }
  }

  disableAllI2CChannels();
  Serial.println(as5600Ready ? "[AS5600] Init complete."
                             : "[AS5600] Init degraded.");
}

// =============================================================================
// ENCODER DIAGNOSTICS
// =============================================================================
void checkAllEncoders() {
  if (!as5600Ready) {
    Serial.println("[DIAG] AS5600 unavailable (TCA9548A/encoder offline).");
    return;
  }

  Serial.println("\n[DIAG] ===== Cosmic Polar 400 Diagnostics =====");
  for (int i = 0; i < 4; i++) {
    if (i == 2) {
      Serial.printf("[DIAG] Theta Axis (Servo) | Angle: %d deg | Pin: %d\n",
                    currentServoAngle, THETA_SERVO_PIN);
      continue;
    }
    if (!selectI2CChannel(motorToChannel[i])) {
      Serial.printf("[DIAG] Axis %d | Channel select failed\n", i);
      continue;
    }
    delayMicroseconds(500);

    uint16_t angle = readRawAngle();
    rawEncoderAngle[i] = angle;
    uint8_t status = readStatus();
    uint16_t magnitude = readMagnitude();
    uint8_t agc = readAGC();
    bool magOK = isMagnetDetected();

    Serial.printf("[DIAG] Axis %d | Angle=%u | Count=%ld | Setpoint=%ld | "
                  "Mag=%u | AGC=%u | %s\n",
                  i, angle, encoderCount[i], setpoint[i], magnitude, agc,
                  magOK ? "✓ OK" : "✗ MISSING!");
  }
  disableAllI2CChannels();
  Serial.println("[DIAG] ========================================\n");
}

// =============================================================================
// MQTT RECONNECT
// =============================================================================
void mqttReconnect() {
  Serial.print("[MQTT] Reconnecting to ");
  Serial.println(MQTT_BROKER);
  if (mqttClient.connect(MQTT_BROKER, 1883)) {
    Serial.println("[MQTT] Connected ✅");
    mqttClient.subscribe(TOPIC_START_file_start_stop);
    mqttClient.subscribe(TOPIC_STOP);
    mqttClient.subscribe(TOPIC_xyz_move);
    mqttClient.subscribe(MOTOR_START);
    mqttClient.subscribe(MOTOR_STOP);
  } else {
    Serial.print("[MQTT] Failed, error=");
    Serial.println(mqttClient.connectError());
  }
}

void sendmessage(String publishtopic, String messagetosend) {
  if (!mqttClient.connected())
    return;
  mqttClient.beginMessage(publishtopic);
  mqttClient.print(messagetosend);
  mqttClient.endMessage();
}

// =============================================================================
// HEATER CONTROL
// =============================================================================
void runHeaterControl() {
  float hotendTemp = readThermistorC(THERMISTOR_PIN, SERIES_RESISTOR, BETA);

  if (hotendTemp < 0 || hotendTemp > MAX_TEMP) {
    if (hotendHeaterOn) {
      digitalWrite(HEATER_PIN, LOW);
      hotendHeaterOn = false;
      Serial.printf("[HEAT] HOTEND FAULT (%.1f°C) → OFF ❌\n", hotendTemp);
    }
  } else {
    if (hotendTemp < (hotendSetpoint - HYSTERESIS) && !hotendHeaterOn) {
      digitalWrite(HEATER_PIN, HIGH);
      hotendHeaterOn = true;
      Serial.printf("[HEAT] Hotend %.1f°C → ON 🔥 (sp %.1f°C)\n", hotendTemp,
                    hotendSetpoint);
    } else if (hotendTemp > (hotendSetpoint + HYSTERESIS) && hotendHeaterOn) {
      digitalWrite(HEATER_PIN, LOW);
      hotendHeaterOn = false;
      Serial.printf("[HEAT] Hotend %.1f°C → OFF (sp %.1f°C)\n", hotendTemp,
                    hotendSetpoint);
    }
  }

  float bedTemp =
      readThermistorC(BED_THERMISTOR_PIN, BED_SERIES_RESISTOR, BED_BETA);

  if (bedTemp < 0 || bedTemp > BED_MAX_TEMP) {
    if (bedHeaterOn) {
      digitalWrite(BED_HEATER_PIN, LOW);
      bedHeaterOn = false;
      Serial.printf("[HEAT] BED FAULT (%.1f°C) → OFF ❌\n", bedTemp);
    }
  } else {
    if (bedTemp < (bedSetpoint - BED_HYSTERESIS) && !bedHeaterOn) {
      digitalWrite(BED_HEATER_PIN, HIGH);
      bedHeaterOn = true;
      Serial.printf("[HEAT] Bed %.1f°C → ON 🛏 (sp %.1f°C)\n", bedTemp,
                    bedSetpoint);
    } else if (bedTemp > (bedSetpoint + BED_HYSTERESIS) && bedHeaterOn) {
      digitalWrite(BED_HEATER_PIN, LOW);
      bedHeaterOn = false;
      Serial.printf("[HEAT] Bed %.1f°C → OFF (sp %.1f°C)\n", bedTemp,
                    bedSetpoint);
    }
  }
}

// =============================================================================
// PID HELPER
// =============================================================================
static int lastMotorPwm[4] = {0, 0, 0, 0};
static int lastMotorDir[4] = {0, 0, 0, 0};

float calculatePID(int i, long targetPosition, float dt) {
  if (i == 2)
    return 0.0f; // Motor 2 is MG945 Servo (no DC PID)

  long error = targetPosition - encoderCount[i];
  PIDTerms t = pidStep(error, dt, Kp[i], Ki[i], Kd[i], integral[i],
                       prevError[i], INTEGRAL_ACTIVE_ZONE[i], INTEGRAL_LIMIT);

  // Record PID diagnostics for R (i=0) and Z (i=1)
  sdLoggerLogPID(i, (float)targetPosition, (float)encoderCount[i], t.out, t.p,
                 t.i, t.d);

  return t.out;
}

// =============================================================================
// MOTOR DRIVE
// =============================================================================
#define PWM_MIN_FLOOR 65
#define PWM_MIN_FLOOR_M4 190

void driveMotor(int i, float output, float dt = 0.005f) {
  if (i == 2) {
    // Theta MG945 Servo position control handled separately via
    // updateThetaServo()
    return;
  }

  int pin1 = 0, pin2 = 0;
  if (i == 0) {
    pin1 = motorPinA1;
    pin2 = motorPinA2;
  } else if (i == 1) {
    pin1 = motorPinB1;
    pin2 = motorPinB2;
  } else if (i == 3) {
    pin1 = motorPinc1;
    pin2 = motorPinc2;
  }

  if (output == 0.0f) {
    currentAppliedPwm[i] = 0.0f;
    lastMotorDir[i] = 0;
    lastMotorPwm[i] = 0;
    analogWrite(pin1, 0);
    analogWrite(pin2, 0);
    return;
  }

  int floor = (i == 3) ? PWM_MIN_FLOOR_M4 : PWM_MIN_FLOOR;
  int maxPwm = MOTOR_MAX_PWM[i];
  int targetPwm = pwmMagnitude(output, floor, maxPwm);

  int newDir = (output > 0) ? 1 : -1;

  // Reversal protection: if direction reverses, reset applied PWM to floor
  if (lastMotorDir[i] != 0 && newDir != lastMotorDir[i]) {
    currentAppliedPwm[i] = 0.0f;
  }

  // Smooth acceleration / deceleration ramp
  if (currentAppliedPwm[i] < (float)floor) {
    currentAppliedPwm[i] = (float)floor;
  }

  float maxDeltaPwm = MOTOR_ACCEL_PWM_PER_S[i] * dt;
  if (maxDeltaPwm <= 0.0f || maxDeltaPwm > 255.0f) {
    maxDeltaPwm = 255.0f;
  }

  if ((float)targetPwm > currentAppliedPwm[i]) {
    currentAppliedPwm[i] += maxDeltaPwm;
    if (currentAppliedPwm[i] > (float)targetPwm) {
      currentAppliedPwm[i] = (float)targetPwm;
    }
  } else if ((float)targetPwm < currentAppliedPwm[i]) {
    currentAppliedPwm[i] -= maxDeltaPwm;
    if (currentAppliedPwm[i] < (float)targetPwm) {
      currentAppliedPwm[i] = (float)targetPwm;
    }
  }

  int pwm = (int)lroundf(currentAppliedPwm[i]);
  if (pwm > maxPwm) pwm = maxPwm;
  if (pwm < floor && pwm > 0) pwm = floor;

  lastMotorDir[i] = newDir;
  lastMotorPwm[i] = pwm;

  if (newDir > 0) {
    analogWrite(pin1, pwm);
    analogWrite(pin2, 0);
  } else {
    analogWrite(pin1, 0);
    analogWrite(pin2, pwm);
  }
}

// Stops every DC output without printing (safe to call every loop).
void stopAllMotorsSilent() {
  for (int m = 0; m < 4; m++) {
    lastMotorPwm[m] = 0;
    lastMotorDir[m] = 0;
    currentAppliedPwm[m] = 0.0f;
  }
  analogWrite(motorPinA1, 0);
  analogWrite(motorPinA2, 0);
  analogWrite(motorPinB1, 0);
  analogWrite(motorPinB2, 0);
  analogWrite(motorPinc1, 0);
  analogWrite(motorPinc2, 0);
  // Use digitalWrite for auxiliary pins to avoid exhausting ESP32-S3 LEDC
  // channels
  digitalWrite(motorPind1, LOW);
  digitalWrite(motorPind2, LOW);
}

void stopAllMotors() {
  stopAllMotorsSilent();
  Serial.println("[MOTOR] All DC motors stopped.");
}

// Per-axis position servo, as executeMotionControl() in the working
// reference: an axis inside tolerance is stopped and its PID state cleared
// while the other axes keep moving. (Previously every axis was driven until
// ALL axes were in tolerance, so the 65-PWM floor kept kicking an axis that
// had already arrived out of its +/-5 count window.)
// Returns true if the axis is within tolerance.
bool servoAxisToTarget(int i, long target, float dt) {
  long error = target - encoderCount[i];
  if (labs(error) <= MOTION_TOLERANCE_COUNTS) {
    driveMotor(i, 0.0f, dt);
    resetAxisPID(i, target);
    return true;
  }
  driveMotor(i, calculatePID(i, target, dt), dt);
  return false;
}

// Tracking-mode axis update for a CONTINUOUSLY MOVING setpoint (same PID,
// same gains, same driveMotor). Difference from servoAxisToTarget(): inside
// the tolerance band the motor is released but the integral is NOT cleared,
// because the integral carries the steady drive needed to follow a moving
// target; clearing it every time the axis catches up causes stick-slip.
// prevError is re-seeded so the next PID step has no derivative kick.
// Returns the signed following error (counts).
long trackAxis(int i, long target, float dt) {
  long error = target - encoderCount[i];
  if (labs(error) <= MOTION_TOLERANCE_COUNTS) {
    driveMotor(i, 0.0f, dt);
    prevError[i] = error;
  } else {
    driveMotor(i, calculatePID(i, target, dt), dt);
  }
  return error;
}

// Plans the straight line from the current commanded position to the target.
// Interpolation is Cartesian: the line is parameterised by arc length s and
// a trapezoidal s(t); the path speed is lowered until neither the bed nor the
// servo exceeds its tracking limit anywhere on the line. Does not move
// anything except (when the line starts at the bed centre) committing the
// pre-rotation heading to the bed-angle accumulator.
bool planTrackedLine(float tx, float ty, float tz, float te) {
  if (!isfinite(tx) || !isfinite(ty) || !isfinite(tz) || !isfinite(te) ||
      sqrtf(tx * tx + ty * ty) > RADIAL_MAX_RADIUS_MM) {
    Serial.printf("[PLAN] Target (%.2f, %.2f) outside reach (%.0f mm).\n", tx,
                  ty, RADIAL_MAX_RADIUS_MM);
    return false;
  }
  trk.x0 = currentX;
  trk.y0 = currentY;
  trk.z0 = currentZ;
  trk.e0 = currentE;
  trk.x1 = tx;
  trk.y1 = ty;
  trk.z1 = tz;
  trk.e1 = te;
  trk.dx = tx - trk.x0;
  trk.dy = ty - trk.y0;
  trk.dz = tz - trk.z0;
  trk.de = te - trk.e0;
  trk.length = sqrtf(trk.dx * trk.dx + trk.dy * trk.dy + trk.dz * trk.dz);

  // Pre-rotation: with the pen at the bed centre the line heading is
  // undefined, and reaching it needs a bed rotation that does not move the
  // pen on the paper. Do that rotation first instead of during the line.
  float lastRaw = lastBedAngleDeg;
  float acc = accumulatedBedAngleDeg;
  bool preRotate = false;
  float r0 = sqrtf(trk.x0 * trk.x0 + trk.y0 * trk.y0);
  float lenXY = sqrtf(trk.dx * trk.dx + trk.dy * trk.dy);
  if (r0 < TRACK_CENTER_HOLD_RADIUS_MM && lenXY > 1e-4f) {
    const float stepMm = 0.05f;
    for (float s = stepMm;; s += stepMm) {
      float u = (s >= lenXY) ? 1.0f : s / lenXY;
      float px = trk.x0 + u * trk.dx;
      float py = trk.y0 + u * trk.dy;
      if (sqrtf(px * px + py * py) >= TRACK_CENTER_HOLD_RADIUS_MM) {
        advanceBedAngle(px, py, TRACK_CENTER_HOLD_RADIUS_MM, lastRaw, acc);
        preRotate = fabsf(acc - accumulatedBedAngleDeg) > 0.01f;
        break;
      }
      if (u >= 1.0f)
        break;
    }
  }

  // Joint-rate scan (on copies of the bed-angle state) and speed limiting.
  trk.rates = scanLineRates(trk.x0, trk.y0, trk.dx, trk.dy, trk.length,
                            TRACK_CENTER_HOLD_RADIUS_MM, lastRaw, acc,
                            RADIAL_MAX_RADIUS_MM, (float)SERVO_ZERO_DEG,
                            (float)SERVO_MIN_ANGLE_DEG,
                            (float)SERVO_MAX_ANGLE_DEG, TRACK_SCAN_STEP_MM,
                            TRACK_SCAN_MAX_SAMPLES);
  const float countsPerBedDeg = (R_BED_DIAMETER_MM / R_MOTOR_PULLEY_DIAMETER_MM) *
                                R_AS5600_COUNTS_PER_MOTOR_REV / 360.0f;
  float bedMaxDegPerS = R_TRACK_MAX_COUNTS_PER_S / countsPerBedDeg;
  float zFrac = (trk.length > 1e-6f) ? fabsf(trk.dz) / trk.length : 0.0f;
  trk.vPlanned = limitLineSpeed(PLOT_FEED_MM_PER_S, PLOT_MIN_FEED_MM_PER_S,
                                trk.rates, bedMaxDegPerS,
                                THETA_TRACK_MAX_DEG_PER_S, zFrac,
                                Z_TRACK_MAX_MM_PER_S);
  trk.prof = planTrapezoid(trk.length, trk.vPlanned, PLOT_ACCEL_MM_PER_S2);

  long rEnd = 0, zEnd = 0;
  float la = lastRaw, aa = acc;
  float sEnd = currentServoAngleFloat;
  polarTargetsFor(tx, ty, tz, TRACK_CENTER_HOLD_RADIUS_MM, la, aa, rEnd, sEnd,
                  zEnd);
  trk.servoEndDeg = sEnd;

  if (preRotate) {
    lastBedAngleDeg = lastRaw;
    accumulatedBedAngleDeg = acc;
  }
  trk.phase = preRotate ? TRK_PREROTATE : TRK_TRACK;
  trk.peakErrR = 0;
  trk.peakErrZ = 0;
  trk.ticks = 0;
  trk.servoClampTicks = 0;
  trk.maxTickUs = 0;

  bool floorBound =
      trk.vPlanned <= PLOT_MIN_FEED_MM_PER_S + 1e-6f &&
      (trk.rates.bedDegPerMm * trk.vPlanned > bedMaxDegPerS ||
       trk.rates.servoDegPerMm * trk.vPlanned > THETA_TRACK_MAX_DEG_PER_S);
  Serial.printf("[PLAN] line %d: (%.2f,%.2f)->(%.2f,%.2f) L=%.2fmm v=%.2fmm/s "
                "T=%.2fs bed=%.2fdeg/mm servo=%.3fdeg/mm rmin=%.2fmm%s%s\n",
                myconut, trk.x0, trk.y0, tx, ty, trk.length, trk.vPlanned,
                trk.prof.total, trk.rates.bedDegPerMm,
                trk.rates.servoDegPerMm, trk.rates.minRadiusMm,
                preRotate ? " [pre-rotate]" : "",
                floorBound ? " [WARN passes near centre: axes may lag]" : "");
  return true;
}

// Issues the s = 0 targets for the planned line and enters STATE_MOTION_TRACK.
// PID state is reset ONCE per line here, never per tick.
void startTrackedLine() {
  long rC = setpoint[0], zC = setpoint[1];
  float sDeg = currentServoAngleFloat;
  polarTargetsFor(trk.x0, trk.y0, trk.z0, TRACK_CENTER_HOLD_RADIUS_MM,
                  lastBedAngleDeg, accumulatedBedAngleDeg, rC, sDeg, zC);
  long targets[4] = {rC, zC, (long)lroundf(sDeg),
                     (long)lroundf(trk.e0 * STEPS_PER_MM_E)};
  for (int i = 0; i < 4; i++)
    setpoint[i] = targets[i];
  beginNewTargets(targets);
  trk.startUs = micros();
  sysState = STATE_MOTION_TRACK;
}

// True while any DC motor is energised or a motion sequence owns the
// motors. Blocking work (WiFi/MQTT reconnects, long diagnostics) must not run
// while this is true, otherwise the last PWM is held open-loop for seconds.
bool isMotionBusy() {
  if (isPrinterActive())
    return true;
  if (sysState == STATE_HOMING_SEEK || sysState == STATE_HOMING_ZERO ||
      sysState == STATE_HOMING_STANDOFF)
    return true;
  for (int m = 0; m < 4; m++) {
    if (lastMotorPwm[m] != 0)
      return true;
  }
  return false;
}

// Serial test move ("R <deg>" / "Z <mm>"). Previously this only overwrote
// one setpoint and jumped into STATE_MOTION_PID with stale PID state
// (integral, prevError, a lastTimePID that could be minutes old) and stale
// setpoints on the other axes (e.g. setpoint[1] = 0 after homing to Z = 680,
// so "R 90" also drove Z 10 mm down). It also left through the print DWELL
// path instead of stopping.
void startDirectAxisMove(int axis, long target) {
  if ((isPrinterActive() && !directAxisMove) ||
      pausedPrintState != STATE_IDLE) {
    Serial.println("[TEST] Refused: a print is active or paused (send STOP "
                   "first).");
    return;
  }
  // Fresh reads first: they also clear a latched fault once feedback is back.
  updateEncoderFromAS5600(0);
  updateEncoderFromAS5600(1);
  updateEncoderFromAS5600(3);
  if (controlledEncoderFault(false)) {
    Serial.println("[TEST] Refused: R/Z encoder feedback not valid.");
    return;
  }
  bool chaining = directAxisMove && sysState == STATE_MOTION_PID;
  long targets[4];
  for (int i = 0; i < 4; i++) {
    // Hold the other axes where they are unless a test move is in progress.
    targets[i] = chaining ? setpoint[i] : encoderCount[i];
  }
  targets[2] = currentServoAngle;
  targets[axis] = target;
  for (int i = 0; i < 4; i++)
    setpoint[i] = targets[i];
  beginNewTargets(targets);
  directAxisMove = true;
  sysState = STATE_MOTION_PID;
}

// Safety stop used by timeout / feedback-loss supervision.
void abortMotion(const char *reason) {
  stopAllMotors();
  if (file)
    file.close();
  Serial.printf("[SAFETY] Motion aborted: %s\n", reason);
  Serial.printf("[SAFETY] R T:%ld E:%ld | Z T:%ld E:%ld | E T:%ld E:%ld\n",
                setpoint[0], encoderCount[0], setpoint[1], encoderCount[1],
                setpoint[3], encoderCount[3]);
  sdLoggerLogEvent("MOTION_ABORT", reason);
  directAxisMove = false;
  manualMovePending = false;
  pausedPrintState = STATE_IDLE;
  sysState = STATE_IDLE;
}

void captureAndLogMotion(const char *stateStr) {
  if (!sdLoggerIsActive())
    return;

  // Convert R counts to degrees
  float rTargetDeg = ((float)setpoint[0] / R_AS5600_COUNTS_PER_MOTOR_REV) *
                     (R_MOTOR_PULLEY_DIAMETER_MM / R_BED_DIAMETER_MM) * 360.0f;
  float rActualDeg = ((float)encoderCount[0] / R_AS5600_COUNTS_PER_MOTOR_REV) *
                     (R_MOTOR_PULLEY_DIAMETER_MM / R_BED_DIAMETER_MM) * 360.0f;
  long rErrorCounts = setpoint[0] - encoderCount[0];

  // Theta axis
  float thetaTargetMm = sqrtf(currentX * currentX + currentY * currentY);
  int thetaServoDeg = currentServoAngle;

  // Z axis
  float zTargetMm = (float)setpoint[1] / Z_COUNTS_PER_MM;
  float zActualMm = (float)encoderCount[1] / Z_COUNTS_PER_MM;
  float zErrorMm = zTargetMm - zActualMm;

  sdLoggerLogMotion(
      rTargetDeg, rActualDeg, rErrorCounts,
      rawEncoderAngle[0], encoderCount[0], lastMotorPwm[0], lastMotorDir[0],
      thetaTargetMm, thetaServoDeg,
      zTargetMm, zActualMm, zErrorMm,
      encoderCount[1], lastMotorPwm[1], lastMotorDir[1],
      stateStr
  );
}

// =============================================================================
// SETUP & LOOP INTEGRATION
// =============================================================================
// Prints a setup checkpoint with elapsed time and flushes, so any stall is
// attributed to the step that is actually running.
static void setupStep(const char *msg, unsigned long t0) {
  Serial.printf("[SETUP] %s (%lu ms)\n", msg, millis() - t0);
  Serial.flush();
}

static void setupBegin(const char *msg) {
  Serial.printf("[SETUP] %s\n", msg);
  Serial.flush();
}

void mk9Setup() {
  Serial.begin(115200);
  delay(500);
  unsigned long setupStart = millis();
  unsigned long t0 = setupStart;
  Serial.println("\n\n=== Cosmic Polar 400 Firmware Controller Starting ===");

  pinMode(motorPinA1, OUTPUT);
  pinMode(motorPinA2, OUTPUT);
  pinMode(motorPinB1, OUTPUT);
  pinMode(motorPinB2, OUTPUT);
  pinMode(motorPinc1, OUTPUT);
  pinMode(motorPinc2, OUTPUT);
  pinMode(motorPind1, OUTPUT);
  pinMode(motorPind2, OUTPUT);
  stopAllMotors();

  pinMode(Z_LIMIT_PIN, INPUT_PULLUP);

  pinMode(HEATER_PIN, OUTPUT);
  digitalWrite(HEATER_PIN, LOW);
  pinMode(BED_HEATER_PIN, OUTPUT);
  digitalWrite(BED_HEATER_PIN, LOW);

  // Initialize MG945 Servo for Theta Axis
 
  // Allocate Timer 3 only to avoid colliding with analogWrite LEDC timers (Timer 0)
  ESP32PWM::allocateTimer(0);
  ESP32PWM::allocateTimer(1);
  ESP32PWM::allocateTimer(2);
  ESP32PWM::allocateTimer(3);

  servoTheta.setPeriodHertz(50);
  servoTheta.attach(THETA_SERVO_PIN, SERVO_PULSE_MIN_US, SERVO_PULSE_MAX_US);
  setThetaServoAngle(SERVO_ZERO_DEG);
  Serial.printf("[SERVO] MG945 Theta Servo attached to GPIO %d (Zero: %d deg)\n",
                THETA_SERVO_PIN, SERVO_ZERO_DEG);

  // Initialize SD Card via SPI
  setupBegin("Initializing SD...");
  t0 = millis();
  bool sdOk = initSD();
  setupStep(sdOk ? "SD initialized." : "SD unavailable, continuing.", t0);
  if (sdOk) {
    sdLoggerInit();
  }

  setupBegin("Loading saved state...");
  t0 = millis();
  prefs.begin("mk9_state", false);
  loadState();
  setupStep("Saved state loaded.", t0);

  setupBegin("Initializing AS5600...");
  t0 = millis();
  initAS5600();
  setupStep(as5600Ready ? "AS5600 initialized."
                        : "AS5600 degraded/unavailable, continuing.",
            t0);

  mqttClient.setId("cosmic3d-mk9-as5600");
  mqttClient.setConnectionTimeout(2000);

  mqttClient.onMessage([](int messageSize) {
    topicBuffer = mqttClient.messageTopic();
    payloadBuffer = "";
    while (mqttClient.available())
      payloadBuffer += (char)mqttClient.read();
    messageReceived = true;
    Serial.printf("[MQTT] ← %s  (%d bytes)\n", topicBuffer.c_str(),
                  (int)payloadBuffer.length());
  });

  if (WiFi.status() == WL_CONNECTED) {
    Serial.print("[MQTT] Connecting to ");
    Serial.println(MQTT_BROKER);
    if (!mqttClient.connect(MQTT_BROKER, 1883)) {
      Serial.print("[MQTT] Failed, error=");
      Serial.println(mqttClient.connectError());
    } else {
      Serial.println("[MQTT] Connected ✅");
      mqttClient.subscribe(TOPIC_START_file_start_stop);
      mqttClient.subscribe(TOPIC_STOP);
      mqttClient.subscribe(TOPIC_xyz_move);
      mqttClient.subscribe(MOTOR_START);
      mqttClient.subscribe(MOTOR_STOP);
    }
  } else {
    Serial.println("[MQTT] WiFi unavailable during init, deferred.");
  }

  setupStep("Cosmic Polar 400 Core Ready.", setupStart);
  mk9CoreReady = true;
}

void mk9Loop() {
  if (!mk9CoreReady) {
    delay(10);
    return;
  }

  // --- MQTT Maintenance ---
  if (!mqttClient.connected()) {
    // mqttReconnect() blocks up to the 2 s connection timeout: never while a
    // motor is energised (manual jog / homing were previously not protected).
    if (WiFi.status() == WL_CONNECTED && !isMotionBusy()) {
      unsigned long now = millis();
      if (now - lastAttemptTime > reconnectDelay) {
        lastAttemptTime = now;
        mqttReconnect();
      }
    }
  } else {
    mqttClient.poll();
  }

  // --- Heater Control ---
  static unsigned long lastHeaterPoll = 0;
  if (millis() - lastHeaterPoll >= HEATER_POLL_MS) {
    lastHeaterPoll = millis();
    runHeaterControl();
  }

  // --- Encoder Diagnostics Poll ---
  // (Skipped while moving: it is tens of ms of I2C + serial output during
  // which the motors would coast at their last PWM.)
  static unsigned long lastDiagnostic = 0;
  if (!isMotionBusy() && millis() - lastDiagnostic > 30000) {
    lastDiagnostic = millis();
    checkAllEncoders();
  }

  // --- Process Interactive Serial Commands (for Axis Testing) ---
  if (Serial.available() > 0) {
    String serCmd = Serial.readStringUntil('\n');
    serCmd.trim();
    serCmd.toUpperCase();

    if (serCmd == "HOME") {
      Serial.println("[CMD] Homing Cosmic Polar 400...");
      sdLoggerLogEvent("CMD_HOME");
      r_home = false;
      z_home = false;
      theta_home = false;
      sysState = STATE_HOMING_SEEK;
    } else if (serCmd.startsWith("R ")) {
      float bedDeg = serCmd.substring(2).toFloat();
      long rCounts = bedAngleToMotorCounts(bedDeg);
      Serial.printf("[TEST] R Bed Target: %.2f deg → %ld counts\n", bedDeg,
                    rCounts);
      sdLoggerLogEvent("CMD_MOVE_R", serCmd.c_str());
      startDirectAxisMove(0, rCounts);
    } else if (serCmd.startsWith("THETA ")) {
      float radialMm = serCmd.substring(6).toFloat();
      int sAngle = radialMmToServoAngle(radialMm);
      setThetaServoAngle(sAngle);
      Serial.printf("[TEST] Theta Target: %.2f mm → Servo %d deg\n", radialMm,
                    sAngle);
      sdLoggerLogEvent("CMD_MOVE_THETA", serCmd.c_str());
    } else if (serCmd.startsWith("Z ")) {
      float zMm = serCmd.substring(2).toFloat();
      long zCounts = zMmToEncoderCounts(zMm);
      Serial.printf("[TEST] Z Target: %.2f mm → %ld counts\n", zMm, zCounts);
      sdLoggerLogEvent("CMD_MOVE_Z", serCmd.c_str());
      startDirectAxisMove(1, zCounts);
    } else if (serCmd == "POS?") {
      checkAllEncoders();
    } else if (serCmd == "SD?") {
      if (isPrinterActive()) {
        Serial.println("[SD] Busy printing; usage query refused.");
      } else {
        printSDUsage();
      }
    } else if (serCmd == "LOG START") {
      sdLoggerStartSession();
    } else if (serCmd == "LOG STOP") {
      sdLoggerClose();
    } else if (serCmd == "LOG STATUS") {
      sdLoggerPrintStatus();
    } else if (serCmd == "LOG FLUSH") {
      sdLoggerFlush();
    }
  }

  // --- Process MQTT Messages ---
  if (messageReceived) {
    messageReceived = false;
    Serial.printf("[LOOP] Topic: %s\n", topicBuffer.c_str());

    if (topicBuffer == MOTOR_STOP) {
      if (payloadBuffer == "STOP") {
        Serial.println("[MOTION] Emergency Stop.");
        stopAllMotors();
        if (file)
          file.close();
        sysState = STATE_IDLE;
        pausedPrintState = STATE_IDLE;
        manualMovePending = false;
        directAxisMove = false;
      } else if (payloadBuffer == "PAUSE") {
        if (isActivePrintState(sysState)) {
          Serial.println("[MOTION] Pausing print safely...");
          pausedPrintState = sysState;
          sysState = STATE_MOTION_PAUSED;
        }
      }
    } else if (topicBuffer == TOPIC_START_file_start_stop) {
      if (payloadBuffer.indexOf('|') != -1) {
        int pipe1 = payloadBuffer.indexOf('|');
        int pipe2 = payloadBuffer.indexOf('|', pipe1 + 1);
        int pipe3 = payloadBuffer.indexOf('|', pipe2 + 1);

        if (pipe1 != -1 && pipe2 != -1) {
          if (pipe1 == 0 && pipe3 != -1) {
            fileName = payloadBuffer.substring(pipe1 + 1, pipe2);
            totalChunks = payloadBuffer.substring(pipe2 + 1, pipe3).toInt();
            expectedChecksum = payloadBuffer.substring(pipe3 + 1);
          } else {
            fileName = payloadBuffer.substring(0, pipe1);
            totalChunks = payloadBuffer.substring(pipe1 + 1, pipe2).toInt();
            expectedChecksum = payloadBuffer.substring(pipe2 + 1);
          }
          fileName.trim();
          expectedChecksum.trim();
          if (!fileName.startsWith("/")) {
            fileName = "/" + fileName;
          }

          lastReceivedChunk = -1;
          fileReceiving = true;
          if (SD.exists(fileName.c_str()))
            SD.remove(fileName.c_str());
          saveState();
          Serial.printf("[XFER] Start: file=%s chunks=%d checksum=%s\n",
                        fileName.c_str(), totalChunks,
                        expectedChecksum.c_str());
          mqttClient.beginMessage(TOPIC_ACK);
          mqttClient.print("READY");
          mqttClient.endMessage();
        }
      } else if (payloadBuffer.indexOf('/') != -1) {
        int sep = payloadBuffer.indexOf('/');
        String command = payloadBuffer.substring(0, sep);
        int value = payloadBuffer.substring(sep + 1).toInt();

        if (command == "hotendtemp") {
          hotendSetpoint = (float)value;
          Serial.printf("[HEAT] Hotend setpoint → %.1f°C\n", hotendSetpoint);
        } else if (command == "bedtemp") {
          bedSetpoint = (float)value;
          Serial.printf("[HEAT] Bed setpoint → %.1f°C\n", bedSetpoint);
        }
      } else {
        String command = payloadBuffer;
        command.trim();

        if (command == "home" && sysState == STATE_IDLE) {
          Serial.println("[HOME] Polar Homing all axes...");
          r_home = false;
          z_home = false;
          theta_home = false;
          sysState = STATE_HOMING_SEEK;
        } else if (command == "stop") {
          Serial.println("[CMD] Stop.");
          stopAllMotors();
          if (file)
            file.close();
          directAxisMove = false;
          sysState = STATE_IDLE;
        } else if (command == "end_of_file_transfer") {
          Serial.println("[CMD] End of file transfer command received.");
          MD5Builder md5;
          File f = SD.open(fileName.c_str());
          if (f) {
            md5.begin();
            md5.addStream(f, f.size());
            md5.calculate();
            String computed = md5.toString();
            f.close();
            Serial.printf("[XFER] Expected: %s\n", expectedChecksum.c_str());
            Serial.printf("[XFER] Computed: %s\n", computed.c_str());
            if (computed.equalsIgnoreCase(expectedChecksum)) {
              Serial.println("[XFER] ✅ Verified.");
              mqttClient.beginMessage(TOPIC_ACK);
              mqttClient.print("SUCCESS");
              mqttClient.endMessage();
            } else {
              Serial.println("[XFER] ❌ Checksum MISMATCH.");
              mqttClient.beginMessage(TOPIC_ACK);
              mqttClient.print("FAIL_CHECKSUM");
              mqttClient.endMessage();
            }
          } else {
            Serial.println("[XFER] Could not open file for MD5.");
            mqttClient.beginMessage(TOPIC_ACK);
            mqttClient.print("FAIL_CHECKSUM");
            mqttClient.endMessage();
          }
          fileReceiving = false;
          saveState();
        }
      }
    } else if (topicBuffer == TOPIC_STOP && fileReceiving) {
      int pipe1 = payloadBuffer.indexOf('|');
      int pipe2 = payloadBuffer.indexOf('|', pipe1 + 1);

      if (pipe1 != -1 && pipe2 != -1) {
        int chunkID = payloadBuffer.substring(pipe1 + 1, pipe2).toInt();
        if (chunkID <= lastReceivedChunk) {
          Serial.printf("[XFER] Duplicate chunk %d, ignored.\n", chunkID);
        } else if (chunkID != lastReceivedChunk + 1) {
          mqttClient.beginMessage(TOPIC_ACK);
          mqttClient.print("RESEND|");
          mqttClient.print(lastReceivedChunk + 1);
          mqttClient.endMessage();
        } else {
          appendFile(SD, fileName.c_str(),
                     payloadBuffer.substring(pipe2 + 1).c_str());
          lastReceivedChunk = chunkID;
          saveState();
          mqttClient.beginMessage(TOPIC_ACK);
          mqttClient.print("ACK|");
          mqttClient.print(chunkID);
          mqttClient.endMessage();
        }
      }
    } else if (topicBuffer == TOPIC_xyz_move) {
      String cmd = payloadBuffer;
      cmd.trim();
      cmd.toUpperCase();

      char firstChar = cmd.length() > 0 ? cmd.charAt(0) : '\0';
      float dx = 0.0f, dy = 0.0f, dz = 0.0f;
      bool valid = false;

      if (firstChar == 'X' || firstChar == 'Y' || firstChar == 'Z') {
        if (cmd.length() >= 2) {
          char axis = firstChar;
          char sign = cmd.charAt(1);
          if (sign == '+' || sign == '-') {
            float amount = cmd.substring(2).toFloat();
            if (amount == 0.0f)
              amount = 1.0f;
            if (sign == '-')
              amount = -amount;

            if (axis == 'X')
              dx = amount;
            else if (axis == 'Y')
              dy = amount;
            else if (axis == 'Z')
              dz = amount;
            valid = true;
          }
        }
      } else {
        if (cmd == "X+") {
          dx = MANUAL_JOG_MM;
          valid = true;
        } else if (cmd == "X-") {
          dx = -MANUAL_JOG_MM;
          valid = true;
        } else if (cmd == "Y+") {
          dy = MANUAL_JOG_MM;
          valid = true;
        } else if (cmd == "Y-") {
          dy = -MANUAL_JOG_MM;
          valid = true;
        } else if (cmd == "Z+") {
          dz = MANUAL_JOG_MM;
          valid = true;
        } else if (cmd == "Z-") {
          dz = -MANUAL_JOG_MM;
          valid = true;
        }
      }

      if (valid) {
        if (isActivePrintState(sysState)) {
          queueManualMove(dx, dy, dz);
          pausedPrintState = sysState;
          sysState = STATE_MOTION_PAUSED;
        } else if (sysState == STATE_MOTION_PAUSED ||
                   sysState == STATE_MANUAL_XYZ || sysState == STATE_IDLE) {
          if (sysState != STATE_MANUAL_XYZ) {
            resetManualXYZTarget();
            sysState = STATE_MANUAL_XYZ;
          }
          queueManualMove(dx, dy, dz);
        }
      }
    } else if (topicBuffer == MOTOR_START) {
      if (payloadBuffer == "RESUME" &&
          (sysState == STATE_MOTION_PAUSED || sysState == STATE_MANUAL_XYZ)) {
        if (pausedPrintState == STATE_MOTION_TRACK) {
          // The trajectory is time-based, so it cannot simply resume (s(t)
          // would jump by the pause length). Re-plan the rest of the line
          // from the current commanded position (which also covers manual
          // jogs made during the pause).
          pausedPrintState = STATE_IDLE;
          // The heading of an interrupted pre-rotation is already committed
          // to the bed-angle accumulator, so the re-plan sees no rotation
          // left; keep pre-rotating so the bed finishes turning first.
          bool wasPreRotating = (trk.phase == TRK_PREROTATE);
          if (planTrackedLine(trk.x1, trk.y1, trk.z1, trk.e1)) {
            if (wasPreRotating)
              trk.phase = TRK_PREROTATE;
            startTrackedLine();
          } else {
            abortMotion("resume: could not re-plan interrupted line");
          }
        } else if (pausedPrintState != STATE_IDLE) {
          // Re-arm PID history and the move timeout: both are stale after a
          // pause (a pause > 15 s would otherwise abort immediately).
          long targets[4] = {setpoint[0], setpoint[1], setpoint[2],
                             setpoint[3]};
          beginNewTargets(targets);
          sysState = pausedPrintState;
          pausedPrintState = STATE_IDLE;
        } else {
          stopAllMotors();
          sysState = STATE_IDLE;
        }
      } else if (sysState == STATE_IDLE) {
        for (int i = 0; i < 4; i++) {
          updateEncoderFromAS5600(i);
          totalRotations[i] = 0;
        }
        if (controlledEncoderFault(true)) {
          Serial.println("[MOTION] Print refused: encoder feedback not valid.");
        } else {
          directAxisMove = false;
          sysState = STATE_MOTION_OPEN;
        }
      }
    }
  }

  delay(1);

  // ===========================================================================
  // STATE MACHINE — NON-BLOCKING COOPERATIVE EXECUTION
  // ===========================================================================
  switch (sysState) {

  case STATE_IDLE:
    break;

  case STATE_MOTION_PAUSED: {
    stopAllMotorsSilent(); // was stopAllMotors(): one serial line per loop
    if (manualMovePending) {
      resetManualXYZTarget();
      applyPendingManualMove();
      sysState = STATE_MANUAL_XYZ;
    }
    break;
  }

  case STATE_MANUAL_XYZ: {
    float dt = pidElapsedSeconds();

    updateEncoderFromAS5600(0); // R DC Motor
    updateEncoderFromAS5600(1); // Z DC Motor
    updateEncoderFromAS5600(3); // E Motor

    if (controlledEncoderFault(false)) {
      abortMotion("R/Z encoder feedback lost during manual move");
      break;
    }

    if (manualMovePending)
      applyPendingManualMove();

    bool thetaReached = updateThetaServo(manualServoTarget, dt);

    bool rReached = servoAxisToTarget(0, manualTarget[0], dt);
    bool zReached = servoAxisToTarget(1, manualTarget[1], dt);

    if (rReached && zReached && thetaReached) {
      stopAllMotorsSilent(); // was stopAllMotors(): printed every loop
      motionTargetStartMs = millis(); // holding: restart the timeout window
    } else if (millis() - motionTargetStartMs > MOTION_TIMEOUT_MS) {
      abortMotion("manual move timeout (target not reached in 15 s)");
    }
    break;
  }

  // --- POLAR HOMING ARCHITECTURE ---
  case STATE_HOMING_SEEK: {
    // R Bed Rotation Homing (Bypassed: no physical switch, current position set
    // as 0 deg)
    if (!r_home) {
      r_home = true;
      encoderCount[0] = 0;
      rawAccumulator[0] = 0;
      lastBedAngleDeg = 0.0f;
      accumulatedBedAngleDeg = 0.0f;
      Serial.println("[HOME] R Bed reference sensor bypassed (current position "
                     "set as 0 deg).");
    }
    // Z Height Homing (drives DOWN towards Z_LIMIT_PIN at bed)
    if (!z_home) {
      analogWrite(motorPinB2, Z_HOMING_PWM);
      analogWrite(motorPinB1, 0);
      if (digitalRead(Z_LIMIT_PIN) == LOW) {
        analogWrite(motorPinB2, 0);
        z_home = true;
        encoderCount[1] = 0;
        rawAccumulator[1] = 0;
        Serial.println("[HOME] Z Limit switch reached.");
      }
    }
    // Theta Servo Homing
    if (!theta_home) {
      setThetaServoAngle(SERVO_MIN_ANGLE_DEG);
      theta_home = true;
      Serial.println("[HOME] Theta MG945 Servo homed to 0 deg.");
    }

    if (r_home && z_home && theta_home) {
      sysState = STATE_HOMING_ZERO;
    }
    break;
  }

  case STATE_HOMING_ZERO: {
    for (int i = 0; i < 4; i++) {
      if (i == 2)
        continue;
      // A failed read previously became a phantom baseline of 0, so the
      // first PID sample saw a jump of up to +/-2048 counts.
      if (!baselineEncoder(i) && i != 3) {
        Serial.printf("[HOME] Axis %d encoder read failed at zeroing.\n", i);
      }
      encoderCount[i] = 0;
      rawAccumulator[i] = 0;
      totalRotations[i] = 0;
      delay(1);
    }
    disableAllI2CChannels();

    if (controlledEncoderFault(false)) {
      abortMotion("homing: R/Z encoder feedback not valid");
      break;
    }

    setpointHome[0] = 0;
    setpointHome[1] = zMmToEncoderCounts(10.0f); // 10 mm standoff
    setpointHome[2] = 80;
    setpointHome[3] = 0;

    servoTheta.write(90);

    setThetaServoAngle(SERVO_MAX_ANGLE_DEG);
    vTaskDelay(pdMS_TO_TICKS(300));
    setThetaServoAngle(90);

    beginNewTargets(setpointHome);
    Serial.println("[HOME] Moving Z to standoff (10 mm)...");
    sysState = STATE_HOMING_STANDOFF;
    break;
  }

  case STATE_HOMING_STANDOFF: {
    float dt = pidElapsedSeconds();

    updateEncoderFromAS5600(0);
    updateEncoderFromAS5600(1);
    servoTheta.write(80);

    if (controlledEncoderFault(false)) {
      abortMotion("homing: R/Z encoder feedback lost");
      break;
    }

    long zError = setpointHome[1] - encoderCount[1];
    if (abs(zError) <= MOTION_TOLERANCE_COUNTS) {
      stopAllMotors();
      currentX = HOME_X;
      currentY = HOME_Y;
      currentZ = 10.0f;
      currentE = 0.0f;
      // The loop above physically holds the servo with servoTheta.write(80)
      // but the tracked angle was left at 90 from HOMING_ZERO, so the first
      // line started with a 10 deg servo slew while the bed was already
      // moving. Sync the bookkeeping to the real position (no new motion).
      setThetaServoAngle(SERVO_ZERO_DEG);
      // Make the shared setpoints describe the homed position. They used to
      // stay at their old values (Z = 0), so the next serial "R" test move
      // also drove Z back down to 0 counts.
      setpoint[0] = encoderCount[0];
      setpoint[1] = setpointHome[1];
      setpoint[2] = currentServoAngle;
      setpoint[3] = encoderCount[3];
      Serial.println("[HOME] Polar homing sequence complete ✅");
      sdLoggerLogEvent("HOMING_COMPLETE");
      captureAndLogMotion("IDLE");
      sysState = STATE_IDLE;
    } else if (millis() - motionTargetStartMs > MOTION_TIMEOUT_MS) {
      abortMotion("homing: Z standoff not reached in 15 s");
    } else {
      driveMotor(1, calculatePID(1, setpointHome[1], dt), dt);
    }
    break;
  }

  case STATE_MOTION_OPEN: {
    listDir(SD, "/", 0);
    file = SD.open(fileName.c_str());
    if (!file) {
      Serial.printf("[MOTION] Failed to open file: %s\n", fileName.c_str());
      sysState = STATE_IDLE;
      break;
    }
    totalLines = countLinesInFile(SD, fileName.c_str());
    myconut = 0;

    // Start logger session for print execution
    if (!sdLoggerIsActive()) {
      sdLoggerStartSession();
    }
    sdLoggerLogEvent("PRINT_START", fileName.c_str());

    dwellStart = millis();
    sysState = STATE_MOTION_DWELL;
    break;
  }

  case STATE_MOTION_READ_LINE: {
    String motionLine = readNextLine();
    motionLine.trim();

    float targetX = 0.0f, targetY = 0.0f, targetZ = 0.0f, targetE = 0.0f;
    if (!parseCartesianLine(motionLine, targetX, targetY, targetZ, targetE)) {
      myconut++;
      dwellStart = millis();
      sysState = STATE_MOTION_DWELL;
      break;
    }

    myconut++;
    // One coordinated trajectory per line (replaces 1 mm point-to-point
    // segments that each waited for every axis, stopped, and dwelled 25 ms).
    // E starts from the last commanded E (planTrackedLine: trk.e0 = currentE).
    if (!planTrackedLine(targetX, targetY, targetZ, targetE)) {
      Serial.println("[MOTION] Line planning failed. Stopping.");
      stopAllMotors();
      if (file)
        file.close();
      sysState = STATE_IDLE;
      break;
    }
    sdLoggerLogGcode(myconut, motionLine.c_str(), targetX, targetY, targetZ, 0,
                     currentServoAngle, 0);
    startTrackedLine();
    break;
  }

  case STATE_MOTION_DWELL: {
    // Corner pause after a line has settled (and the first pause after OPEN).
    if (millis() - dwellStart >= INTER_LINE_DWELL_MS) {
      sysState = (myconut >= totalLines) ? STATE_MOTION_DONE
                                         : STATE_MOTION_READ_LINE;
    }
    break;
  }

  // --- COORDINATED R-THETA LINE EXECUTION ---
  // Motion planner and axis controllers share ONE timeline: each tick reads
  // the encoders, evaluates s(t), converts that single Cartesian point to
  // R/Z/E/Theta targets, then runs the R PID and updates the servo in the
  // same pass. Nothing here blocks and no axis waits for another.
  case STATE_MOTION_TRACK: {
    unsigned long tickStartUs = micros();
    float dt = pidElapsedSeconds();

    updateEncoderFromAS5600(0); // R Motor
    updateEncoderFromAS5600(1); // Z Motor
    updateEncoderFromAS5600(3); // E Motor

    if (controlledEncoderFault(true)) {
      abortMotion("encoder feedback lost during coordinated motion");
      break;
    }

    if (trk.phase == TRK_PREROTATE) {
      // Pen at the bed centre: turn the bed to the line heading first.
      bool rOk = servoAxisToTarget(0, setpoint[0], dt);
      bool zOk = servoAxisToTarget(1, setpoint[1], dt);
      bool eOk = servoAxisToTarget(3, setpoint[3], dt);
      // Theta servo is left where it is (pen stays at the centre).
      if (rOk && zOk && eOk) {
        long targets[4] = {setpoint[0], setpoint[1], setpoint[2], setpoint[3]};
        beginNewTargets(targets);
        trk.startUs = micros();
        trk.phase = TRK_TRACK;
      } else if (millis() - motionTargetStartMs > MOTION_TIMEOUT_MS) {
        abortMotion("pre-rotation timeout (bed heading not reached in 15 s)");
      }
      break;
    }

    if (trk.phase == TRK_TRACK) {
      float t = (float)(micros() - trk.startUs) * 1e-6f;
      bool lineEnd = t >= trk.prof.total;
      if (lineEnd)
        t = trk.prof.total;
      float s = trapezoidDistance(trk.prof, t);
      float u = (trk.length > 1e-6f) ? s / trk.length : 1.0f;
      if (lineEnd)
        u = 1.0f;
      float px = trk.x0 + u * trk.dx;
      float py = trk.y0 + u * trk.dy;
      float pz = trk.z0 + u * trk.dz;
      float pe = trk.e0 + u * trk.de;

      long rC = 0, zC = 0;
      float sDeg = currentServoAngleFloat;
      if (!polarTargetsFor(px, py, pz, TRACK_CENTER_HOLD_RADIUS_MM,
                           lastBedAngleDeg, accumulatedBedAngleDeg, rC, sDeg,
                           zC)) {
        abortMotion("polar IK failed mid-line");
        break;
      }
      long eC = (long)lroundf(pe * STEPS_PER_MM_E);
      setpoint[0] = rC;
      setpoint[1] = zC;
      setpoint[2] = (long)lroundf(sDeg);
      setpoint[3] = eC;
      currentX = px;
      currentY = py;
      currentZ = pz;
      currentE = pe;

      // Same tick, same point: R PID, Z/E PID and Theta servo together.
      long errR = trackAxis(0, rC, dt);
      long errZ = trackAxis(1, zC, dt);
      trackAxis(3, eC, dt);
      if (trackThetaServo(sDeg, dt))
        trk.servoClampTicks++;

      if (labs(errR) > trk.peakErrR)
        trk.peakErrR = labs(errR);
      if (labs(errZ) > trk.peakErrZ)
        trk.peakErrZ = labs(errZ);
      trk.ticks++;
      unsigned long tickUs = micros() - tickStartUs;
      if (tickUs > trk.maxTickUs)
        trk.maxTickUs = tickUs;

      if (labs(errR) > R_FOLLOW_ERROR_ABORT_COUNTS) {
        abortMotion("R following error too large (bed not tracking)");
        break;
      }

      static unsigned long lastTrackLogMs = 0;
      if (millis() - lastTrackLogMs >= 20) {
        lastTrackLogMs = millis();
        captureAndLogMotion("TRACK");
      }

      if (lineEnd) {
        currentX = trk.x1;
        currentY = trk.y1;
        currentZ = trk.z1;
        currentE = trk.e1;
        motionTargetStartMs = millis(); // settle timeout window
        trk.phase = TRK_SETTLE;
      }
      break;
    }

    // TRK_SETTLE: final targets fixed; per-axis tolerance stop as before.
    bool rReached = servoAxisToTarget(0, setpoint[0], dt);
    bool zReached = servoAxisToTarget(1, setpoint[1], dt);
    bool eReached = servoAxisToTarget(3, setpoint[3], dt);
    trackThetaServo(trk.servoEndDeg, dt);
    bool thetaReached =
        fabsf(currentServoAngleFloat - trk.servoEndDeg) <= THETA_SETTLE_TOL_DEG;

    if (rReached && zReached && eReached && thetaReached) {
      stopAllMotorsSilent();
      captureAndLogMotion("DWELL");
      Serial.printf("[LINE] %d done: L=%.2fmm v=%.2fmm/s T=%.2fs | "
                    "pkErrR=%ld pkErrZ=%ld counts | servoClamp=%lu "
                    "ticks=%lu maxTick=%luus\n",
                    myconut, trk.length, trk.vPlanned, trk.prof.total,
                    trk.peakErrR, trk.peakErrZ,
                    (unsigned long)trk.servoClampTicks,
                    (unsigned long)trk.ticks, trk.maxTickUs);
      dwellStart = millis();
      sysState = STATE_MOTION_DWELL;
    } else if (millis() - motionTargetStartMs > MOTION_TIMEOUT_MS) {
      abortMotion("line settle timeout (target not reached in 15 s)");
    }
    break;
  }

  case STATE_MOTION_PID: {
    unsigned long currentTime = millis();
    float dt = pidElapsedSeconds();

    updateEncoderFromAS5600(0); // R Motor
    updateEncoderFromAS5600(1); // Z Motor
    updateEncoderFromAS5600(3); // E Motor

    if (controlledEncoderFault(true)) {
      abortMotion("encoder feedback lost during motion");
      break;
    }

    // Per-axis control: an axis inside tolerance is stopped immediately.
    bool rReached = servoAxisToTarget(0, setpoint[0], dt);
    bool zReached = servoAxisToTarget(1, setpoint[1], dt);
    bool eReached = servoAxisToTarget(3, setpoint[3], dt);
    bool thetaReached = updateThetaServo((int)setpoint[2], dt);

    // Status output rate-limited (was ~150 chars every iteration, which at
    // 115200 baud throttled this loop to roughly 70 Hz).
    static unsigned long lastMotionStatusMs = 0;
    if (currentTime - lastMotionStatusMs >= MOTION_STATUS_INTERVAL_MS) {
      lastMotionStatusMs = currentTime;
      Serial.printf("[MOTION] R T:%ld E:%ld | Z T:%ld E:%ld | E T:%ld E:%ld | "
                    "Theta:%d/%ld | reached R:%d Z:%d E:%d Th:%d\n",
                    setpoint[0], encoderCount[0], setpoint[1],
                    encoderCount[1], setpoint[3], encoderCount[3],
                    currentServoAngle, setpoint[2], rReached, zReached, eReached,
                    thetaReached);
    }

    if (rReached && zReached && eReached && thetaReached) {
      // Motors must be OFF before the dwell. Previously the last
      // non-zero PWM (>= 65 floor) stayed applied through DWELL, so R coasted
      // past every target.
      stopAllMotorsSilent();
      captureAndLogMotion("DWELL");
      if (directAxisMove) {
        directAxisMove = false;
        Serial.printf("[TEST] Target reached. R:%ld/%ld Z:%ld/%ld counts\n",
                      encoderCount[0], setpoint[0], encoderCount[1],
                      setpoint[1]);
        sysState = STATE_IDLE;
      } else {
        dwellStart = millis();
        sysState = STATE_MOTION_DWELL;
      }
    } else if (millis() - motionTargetStartMs > MOTION_TIMEOUT_MS) {
      abortMotion("timeout (target not reached in 15 s)");
    } else {
      // Periodic motion logging at 50 Hz (20ms interval)
      static unsigned long lastLogMotionMs = 0;
      if (currentTime - lastLogMotionMs >= 20) {
        lastLogMotionMs = currentTime;
        captureAndLogMotion("MOVING");
      }
    }
    break;
  }

  case STATE_MOTION_DONE: {
    stopAllMotors();
    if (file)
      file.close();
    Serial.println("[MOTION] Print complete.");
    checkAllEncoders();

    captureAndLogMotion("IDLE");
    sdLoggerLogEvent("PRINT_DONE", fileName.c_str());
    sdLoggerFlush();

    sysState = STATE_IDLE;
    break;
  }
  }

  // SD logger records are written by its background task on core 0
  // (sdLoggerWorkerTask). The extra sdLoggerProcess() call that used to run
  // here put SD writes/flushes inside the core-1 motion loop and raced the
  // task on the logger's static batch buffer.
}