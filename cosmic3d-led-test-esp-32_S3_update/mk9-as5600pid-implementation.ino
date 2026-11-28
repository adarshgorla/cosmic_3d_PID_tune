
// mk9-as5600-shard.cpp
// ESP32-S3 | Cosmic3D MK9 | Cosmic Polar 400 Edition (R / Theta / Z)
// ide= on 

#include "FS.h"
#include "SD.h"
#include "SPI.h"
#include "SDLogger.h"
#include "MotionMath.h"
#include "ThetaStepper.h"
#include <Arduino.h>
#include <ArduinoMqttClient.h>
#include <MD5Builder.h>
#include <esp_timer.h>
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

// =============================================================================
// THETA AXIS (swing arm): 28BYJ-48 5 V stepper + ULN2003A, half-step mode.
// ALL Theta calibration lives in this block.
// =============================================================================
// ULN2003A inputs. Chosen from GPIOs not used anywhere else in this firmware
// (motors 3-7,14-16, I2C 8/9, SD 10-13, thermistors 1/2, heaters 21/47,
// Z limit 38, RGB 48, BOOT 0) and avoiding USB (19/20), flash/PSRAM
// (26-32, and 33-37 on octal-PSRAM parts), strapping (0/3/45/46) and UART0
// (43/44). 40 was the servo signal pin. Checked against the ESP32-S3
// datasheet v2.2 (Table 2-1 pin settings, Table 2-2 power-up glitches,
// Table 3-5 JTAG source):
//  * 17, 18, 40, 41: no pull resistor at or after reset, so the ULN2003A
//    inputs (2.7k series + internal shunts) sit OFF until thetaInit().
//  * NOT 39: its after-reset weak pull-up (45k typ, enabled while
//    EFUSE_DIS_PAD_JTAG = 0, the factory default) feeds ~40-50 uA into the
//    ULN2003A input during boot, at its 50 uA guaranteed-off limit.
//  * 40/41 are pad-JTAG pins (MTDO/MTDI). With factory eFuses JTAG is routed
//    to USB Serial/JTAG and GPIO3 is ignored, so they are plain GPIOs. If
//    EFUSE_DIS_USB_JTAG or EFUSE_STRAP_JTAG_SEL is ever burnt, re-check.
//  * 17 has a 60 us LOW glitch at power-up (= coil off, harmless); 18 also a
//    60 us HIGH glitch (far too short to move the rotor; Theta boots
//    unreferenced anyway).
//  * 17/18 default to 10 mA drive (others 20 mA); a ULN2003A input needs
//    ~1 mA, and VOH >= 0.8*VDD (2.64 V) exceeds the ~2.4 V the ULN2003A needs
//    for 200 mA (the 28BYJ-48 5 V coil draws ~100 mA).
#define THETA_IN1_PIN 17
#define THETA_IN2_PIN 18
#define THETA_IN3_PIN 41
#define THETA_IN4_PIN 40

// Half-steps per revolution of the 28BYJ-48 gearbox OUTPUT shaft: 64
// half-steps per rotor turn x the real gearbox ratio
// (32/9)(22/11)(26/9)(31/10) = 63.684 -> 4075.77, NOT the nominal 64*64=4096.
// Individual motors differ; correct with THETA_CALIBRATION_FACTOR.
const float THETA_MOTOR_STEPS_PER_OUTPUT_REV = 4075.7728f;
// External stage, DEFINED AS: 28BYJ-48 gearbox-output revolutions per ONE
// revolution of the Theta arm. 2.0 = 2:1 REDUCTION (motor output turns twice
// per arm turn). NOT verified on the machine: if "THETA JOG 10" moves the arm
// 20 deg the stage is a 1:2 step-up and this must be 0.5.
const float THETA_EXTERNAL_GEAR_RATIO = 2.0f;
// Measured correction = commanded arm angle / measured arm angle over a long
// move (e.g. jog +50 deg, measure). 1.0 = uncalibrated.
const float THETA_CALIBRATION_FACTOR = 1.0f;
const float THETA_STEPS_PER_OUTPUT_REV = THETA_MOTOR_STEPS_PER_OUTPUT_REV *
                                         THETA_EXTERNAL_GEAR_RATIO *
                                         THETA_CALIBRATION_FACTOR; // ~8151.5
const float THETA_STEPS_PER_DEG = THETA_STEPS_PER_OUTPUT_REV / 360.0f; // ~22.64
// +1 / -1: which way the coil sequence turns for a POSITIVE arm angle (a
// single external gear pair reverses direction). Positive arm angle = the
// swing that moves the pen out to positive radius.
const int THETA_DIR_SIGN = 1;

// Speed / acceleration in half-steps of the motor. The 28BYJ-48 is rated
// >= 500 Hz start/stop and >= 900 Hz running at 5 V; these stay well inside.
const float THETA_MAX_SPEED = 600.0f;     // steps/s (~26.5 arm deg/s)
const float THETA_ACCELERATION = 1500.0f; // steps/s^2
const float THETA_START_SPEED = 200.0f;   // steps/s, may start/stop unramped
// The line planner keeps the arm below this fraction of THETA_MAX_SPEED, so
// the step generator's own limit is only a backstop (engagement is logged).
const float THETA_TRACK_SPEED_FRACTION = 0.8f;

// Swing-arm geometry: arm length L (pivot -> pen) with the pivot L from the
// bed centre, so the pen crosses the centre at arm angle 0.
// r = 2L sin(alpha/2); the old firmware used 2*RADIAL_MAX_RADIUS_MM, i.e.
// L = 200 mm. Measure the real arm and update.
const float SWING_ARM_LENGTH_MM = 200.0f;
// Sideways-displacement correction sign k in  bed = theta - k*alpha/2.
// +1 / -1 depends on how the arm swing is mounted relative to positive bed
// rotation: verify with the radial-line test (see report). 0 = old model.
const float SWING_ARM_BED_COMP_SIGN = 1.0f;
// Soft travel limits of the arm (deg from the centre position). +/-60 deg is
// the old servo's usable 20..140 deg window around its 80 deg zero, and
// reaches r = 2*200*sin(30 deg) = 200 mm = RADIAL_MAX_RADIUS_MM.
const float THETA_ARM_MIN_DEG = -60.0f;
const float THETA_ARM_MAX_DEG = 60.0f;
// Largest single relative jog accepted while the arm is NOT referenced (no
// soft limits are known then, so every move is small and operator-watched).
const float THETA_UNREF_JOG_MAX_DEG = 10.0f;

const uint32_t THETA_TIMER_PERIOD_US = 200;     // step scheduler tick
const uint32_t THETA_TRACK_HORIZON_US = 20000;  // max feed-forward extrapolation
const float THETA_TRACK_LOOKAHEAD_S = 0.010f;   // feed-forward velocity window
const unsigned long THETA_MOVE_TIMEOUT_MS = 15000;
const unsigned long THETA_STATUS_INTERVAL_MS = 250;

// --- Coordinated-motion synchronisation (STATE_MOTION_TRACK) ---
// The trajectory clock is slowed when an axis falls behind its moving target,
// so Theta (open-loop, fast) can never run ahead of a lagging R (closed loop)
// and vice versa. Below SOFT the clock runs at full speed, at HARD it stops.
const bool TRACK_SYNC_ENABLE = true;
const long R_SYNC_SOFT_ERR_COUNTS = 15;
const long R_SYNC_HARD_ERR_COUNTS = 60;
const long THETA_SYNC_SOFT_ERR_STEPS = 4;
const long THETA_SYNC_HARD_ERR_STEPS = 20;
// A line may take this many times its planned duration (+ MOTION_TIMEOUT_MS)
// before it is aborted as stalled.
const float TRACK_MAX_TIME_STRETCH = 4.0f;

// --- Z homing safety ---
const unsigned long Z_HOMING_TIMEOUT_MS = 30000; // limit switch must trip in this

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
    0.0f,   // Motor 2 (Theta stepper): see THETA_ACCELERATION
    300.0f  // Motor 3 (Extruder E): gentle acceleration (was infinite step)
};

// Dwell after a line has settled (corner pause). There is no longer any
// dwell INSIDE a line: lines are executed as one continuous trajectory.
const unsigned long INTER_LINE_DWELL_MS    = 50;

// --- Coordinated R-Theta motion planner (STATE_MOTION_TRACK) ---
// Each print line is one trajectory: every control tick computes the
// Cartesian point for the current time, converts it with polar IK, and
// updates the R PID setpoint and the Theta stepper from that same point.
const float PLOT_FEED_MM_PER_S = 20.0f;     // nominal pen speed along a line
const float PLOT_ACCEL_MM_PER_S2 = 100.0f;   // path accel/decel (trapezoid)
const float PLOT_MIN_FEED_MM_PER_S = 0.5f;  // floor when joint limits bind
// R tracking speed limit in MOTOR counts/s. NOT MEASURED: placeholder chosen
// well below what PWM 140 should reach. Calibrate from the per-line "pkErrR"
// in the [LINE] log (large following error => lower it; ~5 counts => raise).
const float R_TRACK_MAX_COUNTS_PER_S = 500.0f;
// Planner limit for the Theta arm (deg/s), derived from the stepper limits.
const float THETA_TRACK_MAX_DEG_PER_S =
    THETA_TRACK_SPEED_FRACTION * THETA_MAX_SPEED / THETA_STEPS_PER_DEG;
const float Z_TRACK_MAX_MM_PER_S = 5.0f;
// Within this radius of the bed centre the bed angle is held (rotation there
// barely moves the pen). A line starting inside it first pre-rotates the bed
// to the line heading while the pen stays at the centre.
const float TRACK_CENTER_HOLD_RADIUS_MM = 0.5f;
const float TRACK_SCAN_STEP_MM = 0.25f;   // joint-rate scan resolution
const int TRACK_SCAN_MAX_SAMPLES = 800;
// Safety: abort if R falls this far behind its moving setpoint (1 motor rev).
const long R_FOLLOW_ERROR_ABORT_COUNTS = 4096;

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
// (Theta stepper pins: THETA_IN1_PIN..THETA_IN4_PIN above.)
// There is NO Theta home/limit switch: Theta boots unreferenced.
#define Z_LIMIT_PIN 38 // Vertical Z limit switch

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
// Motor 2: Theta swing arm = 28BYJ-48 stepper via ULN2003A (no DC driver)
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
// Index 0: R (Bed), Index 1: Z (Height), Index 2: Theta (stepper), Index 3: E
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
// Motor 2 (Theta stepper): open-loop step generator (no PID)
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
// Axis 2 (Theta stepper) -> Channel 2 (unused, no encoder)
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
  STATE_HOMING_THETA, // referenced arm returns to its zero (pen lifted)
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
bool r_home = false, z_home = false;
unsigned long homingStartMs = 0; // Z homing timeout reference
// Index 1: Z standoff, set at homing to zMmToEncoderCounts(10 mm) = +680.
// Index 2: Theta arm zero (steps).
long setpointHome[4] = {0, 680, 0, 0};
unsigned long dwellStart = 0;

bool manualMovePending = false;
float manualMoveDeltaX = 0.0f;
float manualMoveDeltaY = 0.0f;
float manualMoveDeltaZ = 0.0f;
long manualTarget[4] = {0, 0, 0, 0};
long manualThetaTarget = 0; // Theta stepper target (steps) for manual XYZ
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
  unsigned long startMs; // wall-clock start (stall timeout)
  unsigned long lastUs;  // previous tick, for the trajectory clock
  float tTraj;           // trajectory time (s); slowed by the sync logic
  long thetaEndSteps;    // exact Theta step target at the line end
  float armEndDeg;       // arm angle at the line end
  long peakErrR, peakErrZ;
  long peakLagTheta;     // worst |Theta target - Theta position|, steps
  uint32_t ticks;
  uint32_t thetaRateLimitedAtStart; // generator counter snapshot
  uint32_t syncSlowTicks;           // ticks with the clock slowed
  float minTimeScale;               // slowest clock scale used (1 = never)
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

long zMmToEncoderCounts(float zMm) {
  return (long)lroundf(zMm * Z_COUNTS_PER_MM);
}

// =============================================================================
// THETA STEPPER DRIVER (28BYJ-48 + ULN2003A, replaces the MG945 servo)
// =============================================================================
// Steps are produced by a periodic esp_timer callback (THETA_TIMER_PERIOD_US)
// that runs thetaGenTick() from ThetaStepper.h. The control loop never steps
// the motor and never waits for it: it only sets an absolute target (MOVE)
// or a moving target as position + velocity (TRACK). A slow loop pass (I2C,
// heater ADC, MQTT) therefore cannot stall the arm, and stepping can never
// delay the R/Z PID. After thetaInit() only the timer callback writes the
// ULN2003A pins. Shared generator state is guarded by thetaMux.
//
// NOTE: functions here deliberately use only primitive parameter types: the
// Arduino builder inserts auto-prototypes above this file's #includes.
static ThetaGen thetaGen;
static ThetaGenConfig thetaCfg;
static portMUX_TYPE thetaMux = portMUX_INITIALIZER_UNLOCKED;
static uint8_t thetaPhase = 0; // index into THETA_HALFSTEP_SEQ
static volatile bool thetaEnergized = false;
static volatile bool thetaEnergizeRequest = false;
static volatile bool thetaReleaseRequest = false;
static esp_timer_handle_t thetaTimer = nullptr;
static bool thetaTimerRunning = false;
// Set only by the operator's THETA ZERO. The stepper is open loop: this flag
// means "steps counted from a declared reference", NEVER "position verified".
bool thetaReferenced = false;
static float thetaCmdTargetMm = 0.0f; // last commanded radius (logs)
static unsigned long thetaMoveStartMs = 0;
static bool thetaMoveWatch = false; // a MOVE is supervised/logged
static unsigned long thetaLastStatusMs = 0;

long thetaArmDegToSteps(float armDeg) {
  return (long)lroundf(armDeg * THETA_STEPS_PER_DEG);
}

float thetaStepsToArmDeg(long steps) {
  return (float)steps / THETA_STEPS_PER_DEG;
}

// Signed pen radius (mm) -> arm angle (deg); negative = backward swing.
float thetaArmDegForRadius(float radiusMm) {
  return swingArmAngleDegForRadius(radiusMm, SWING_ARM_LENGTH_MM);
}

static void thetaWriteCoils(uint8_t pattern) {
  digitalWrite(THETA_IN1_PIN, (pattern & 0x1) ? HIGH : LOW);
  digitalWrite(THETA_IN2_PIN, (pattern & 0x2) ? HIGH : LOW);
  digitalWrite(THETA_IN3_PIN, (pattern & 0x4) ? HIGH : LOW);
  digitalWrite(THETA_IN4_PIN, (pattern & 0x8) ? HIGH : LOW);
}

static void thetaTimerCb(void *arg) {
  (void)arg;
  uint32_t nowUs = (uint32_t)micros();
  int pattern = -1; // -1 = leave the coils as they are
  portENTER_CRITICAL(&thetaMux);
  if (thetaReleaseRequest) {
    thetaReleaseRequest = false;
    thetaEnergizeRequest = false;
    thetaGen.mode = THETA_GEN_IDLE;
    thetaGen.dir = 0;
    thetaGen.speed = 0.0f;
    thetaGen.target = thetaGen.pos;
    thetaEnergized = false;
    pattern = 0;
  } else {
    int8_t s =
        thetaGenTick(thetaGen, thetaCfg, nowUs, THETA_TIMER_PERIOD_US / 2);
    if (s != 0) {
      thetaPhase = thetaNextPhase(thetaPhase, s * THETA_DIR_SIGN);
      pattern = THETA_HALFSTEP_SEQ[thetaPhase];
      thetaEnergized = true;
    } else if (thetaEnergizeRequest) {
      pattern = THETA_HALFSTEP_SEQ[thetaPhase];
      thetaEnergized = true;
    }
    thetaEnergizeRequest = false;
  }
  portEXIT_CRITICAL(&thetaMux);
  if (pattern >= 0)
    thetaWriteCoils((uint8_t)pattern);
}

// Soft limits are only meaningful (and only enforced) once referenced.
static void thetaApplyLimits() {
  portENTER_CRITICAL(&thetaMux);
  thetaCfg.minPos = (int32_t)thetaArmDegToSteps(THETA_ARM_MIN_DEG);
  thetaCfg.maxPos = (int32_t)thetaArmDegToSteps(THETA_ARM_MAX_DEG);
  thetaCfg.limitsActive = thetaReferenced;
  portEXIT_CRITICAL(&thetaMux);
}

void thetaInit() {
  pinMode(THETA_IN1_PIN, OUTPUT);
  pinMode(THETA_IN2_PIN, OUTPUT);
  pinMode(THETA_IN3_PIN, OUTPUT);
  pinMode(THETA_IN4_PIN, OUTPUT);
  thetaWriteCoils(0); // coils off until the first commanded move

  thetaGenInit(thetaGen);
  thetaCfg.maxSpeed = THETA_MAX_SPEED;
  thetaCfg.accel = THETA_ACCELERATION;
  thetaCfg.startSpeed = THETA_START_SPEED;
  thetaCfg.trackHorizonUs = THETA_TRACK_HORIZON_US;
  thetaReferenced = false;
  thetaApplyLimits();

  esp_timer_create_args_t args = {};
  args.callback = &thetaTimerCb;
  args.arg = nullptr;
  args.dispatch_method = ESP_TIMER_TASK;
  args.name = "theta_step";
  args.skip_unhandled_events = true; // no step bursts after a late tick
  esp_err_t err = esp_timer_create(&args, &thetaTimer);
  if (err == ESP_OK)
    err = esp_timer_start_periodic(thetaTimer, THETA_TIMER_PERIOD_US);
  thetaTimerRunning = (err == ESP_OK);

  Serial.printf("[THETA] 28BYJ-48/ULN2003A on IN1..IN4 = GPIO %d,%d,%d,%d | "
                "%.4f steps/output rev x gear %.3f x cal %.4f = %.2f "
                "steps/arm rev (%.4f steps/deg)\n",
                THETA_IN1_PIN, THETA_IN2_PIN, THETA_IN3_PIN, THETA_IN4_PIN,
                THETA_MOTOR_STEPS_PER_OUTPUT_REV, THETA_EXTERNAL_GEAR_RATIO,
                THETA_CALIBRATION_FACTOR, THETA_STEPS_PER_OUTPUT_REV,
                THETA_STEPS_PER_DEG);
  Serial.printf("[THETA] Limits %.1f..%.1f deg (%ld..%ld steps) | max %.0f "
                "steps/s (%.1f deg/s), accel %.0f steps/s^2 | arm L=%.1fmm "
                "comp k=%.0f\n",
                THETA_ARM_MIN_DEG, THETA_ARM_MAX_DEG,
                thetaArmDegToSteps(THETA_ARM_MIN_DEG),
                thetaArmDegToSteps(THETA_ARM_MAX_DEG), THETA_MAX_SPEED,
                THETA_MAX_SPEED / THETA_STEPS_PER_DEG, THETA_ACCELERATION,
                SWING_ARM_LENGTH_MM, SWING_ARM_BED_COMP_SIGN);
  float reach = swingArmRadiusForAngle(THETA_ARM_MAX_DEG, SWING_ARM_LENGTH_MM);
  if (reach + 0.01f < RADIAL_MAX_RADIUS_MM) {
    Serial.printf("[THETA] WARNING: arm reach %.1f mm < RADIAL_MAX_RADIUS_MM "
                  "%.1f mm; outer moves will hit the soft limit.\n",
                  reach, RADIAL_MAX_RADIUS_MM);
  }
  if (!thetaTimerRunning) {
    Serial.printf("[THETA] ERROR: step timer failed (%d). Theta disabled.\n",
                  (int)err);
  }
  Serial.println("[THETA] Position NOT referenced. Printing is disabled until "
                 "the arm is zeroed: jog with \"THETA JOG <deg>\" until the "
                 "pen is over the bed centre, then send \"THETA ZERO\".");
}

long thetaPosition() {
  portENTER_CRITICAL(&thetaMux);
  long p = thetaGen.pos;
  portEXIT_CRITICAL(&thetaMux);
  return p;
}

// Consistent copy of the generator state for logs/decisions.
void thetaGetStatus(long &pos, long &target, int &mode, int &dir, float &rate,
                    unsigned long &rateLimited, unsigned long &limitHits) {
  portENTER_CRITICAL(&thetaMux);
  pos = thetaGen.pos;
  mode = thetaGen.mode;
  dir = thetaGen.dir;
  rate = thetaGen.lastRate;
  rateLimited = thetaGen.rateLimited;
  limitHits = thetaGen.limitHits;
  if (thetaGen.mode == THETA_GEN_TRACK)
    target = (long)lroundf(thetaGen.trackBase);
  else
    target = thetaGen.target;
  portEXIT_CRITICAL(&thetaMux);
}

unsigned long thetaRateLimitedCount() {
  portENTER_CRITICAL(&thetaMux);
  unsigned long n = thetaGen.rateLimited;
  portEXIT_CRITICAL(&thetaMux);
  return n;
}

// True while the generator still has steps to make.
bool thetaIsMoving() {
  bool moving;
  portENTER_CRITICAL(&thetaMux);
  if (thetaGen.mode == THETA_GEN_MOVE)
    moving = (thetaGen.pos != thetaGen.target) || thetaGen.dir != 0;
  else if (thetaGen.mode == THETA_GEN_TRACK)
    moving = (thetaGen.trackVel != 0.0f) ||
             (thetaGen.pos != (int32_t)lroundf(thetaGen.trackBase));
  else
    moving = false;
  portEXIT_CRITICAL(&thetaMux);
  return moving;
}

bool thetaAtTarget(long steps) {
  return !thetaIsMoving() && thetaPosition() == steps;
}

static const char *thetaModeName(int mode) {
  return mode == THETA_GEN_MOVE ? "MOVE"
                                : (mode == THETA_GEN_TRACK ? "TRACK" : "IDLE");
}

void thetaLogStatus(const char *tag) {
  long pos, target;
  int mode, dir;
  float rate;
  unsigned long rateLimited, limitHits;
  thetaGetStatus(pos, target, mode, dir, rate, rateLimited, limitHits);
  Serial.printf("[THETA] %s | tgt %.2f mm | arm %.3f -> %.3f deg | steps "
                "%ld -> %ld (rem %ld) | rate %.0f steps/s | %s | ref=%s "
                "coils=%s limHits=%lu\n",
                tag, thetaCmdTargetMm, thetaStepsToArmDeg(pos),
                thetaStepsToArmDeg(target), pos, target, target - pos,
                (mode != THETA_GEN_IDLE && dir != 0) ? rate : 0.0f,
                thetaModeName(mode), thetaReferenced ? "YES" : "NO",
                thetaEnergized ? "ON" : "OFF", limitHits);
}

// Start a point-to-point move to an absolute step target (internal; callers
// enforce the reference rules).
static void thetaCommandMove(long steps) {
  portENTER_CRITICAL(&thetaMux);
  if (thetaGen.mode != THETA_GEN_MOVE) {
    thetaGen.mode = THETA_GEN_MOVE;
    thetaGen.dir = 0;
    thetaGen.speed = 0.0f;
  }
  thetaGen.target = (int32_t)steps;
  portEXIT_CRITICAL(&thetaMux);
  thetaMoveStartMs = millis();
  thetaMoveWatch = true;
  thetaLastStatusMs = 0;
}

// Absolute move used by manual XYZ, homing and "THETA <mm>". Requires a
// reference; the target is clamped to the soft limits (and the clamp logged).
bool thetaMoveTo(long steps, float radiusMmForLog) {
  if (!thetaTimerRunning) {
    Serial.println("[THETA] Refused: step timer not running.");
    return false;
  }
  if (!thetaReferenced) {
    Serial.println("[THETA] Refused: arm not referenced (THETA ZERO first).");
    return false;
  }
  long lo = thetaArmDegToSteps(THETA_ARM_MIN_DEG);
  long hi = thetaArmDegToSteps(THETA_ARM_MAX_DEG);
  if (steps < lo || steps > hi) {
    Serial.printf("[THETA] Target %ld steps (%.2f deg) outside soft limits; "
                  "clamped.\n",
                  steps, thetaStepsToArmDeg(steps));
    steps = (steps < lo) ? lo : hi;
  }
  thetaCmdTargetMm = radiusMmForLog;
  thetaCommandMove(steps);
  return true;
}

// Relative jog (calibration). Allowed unreferenced, but then limited to
// THETA_UNREF_JOG_MAX_DEG per command because no soft limit is known.
bool thetaJogRelative(float deltaDeg) {
  if (!thetaTimerRunning) {
    Serial.println("[THETA] Refused: step timer not running.");
    return false;
  }
  if (!isfinite(deltaDeg) || deltaDeg == 0.0f) {
    Serial.println("[THETA] Jog: give a non-zero angle in degrees.");
    return false;
  }
  if (!thetaReferenced && fabsf(deltaDeg) > THETA_UNREF_JOG_MAX_DEG) {
    Serial.printf("[THETA] Refused: unreferenced jogs are limited to +/-%.1f "
                  "deg per command.\n",
                  THETA_UNREF_JOG_MAX_DEG);
    return false;
  }
  long target = thetaPosition() + thetaArmDegToSteps(deltaDeg);
  if (thetaReferenced)
    return thetaMoveTo(target, swingArmRadiusForAngle(
                                   thetaStepsToArmDeg(target),
                                   SWING_ARM_LENGTH_MM));
  thetaCmdTargetMm = 0.0f; // unknown while unreferenced
  thetaCommandMove(target);
  return true;
}

// Moving target for coordinated motion: position (steps) now plus
// feed-forward velocity (steps/s). Called every control tick.
void thetaTrack(float baseSteps, float velStepsPerS) {
  uint32_t nowUs = (uint32_t)micros();
  portENTER_CRITICAL(&thetaMux);
  if (thetaGen.mode != THETA_GEN_TRACK) {
    thetaGen.mode = THETA_GEN_TRACK;
    thetaGen.dir = 0;
  }
  thetaGen.trackBase = baseSteps;
  thetaGen.trackVel = velStepsPerS;
  thetaGen.trackBaseUs = nowUs;
  portEXIT_CRITICAL(&thetaMux);
  thetaMoveWatch = false;
}

// Stop stepping immediately and hold the current position (coils stay
// energised so the counted position is preserved).
void thetaStop() {
  portENTER_CRITICAL(&thetaMux);
  thetaGen.mode = THETA_GEN_MOVE;
  thetaGen.target = thetaGen.pos;
  thetaGen.dir = 0;
  thetaGen.speed = 0.0f;
  thetaGen.trackVel = 0.0f;
  thetaGen.trackBase = (float)thetaGen.pos;
  portEXIT_CRITICAL(&thetaMux);
  thetaMoveWatch = false;
}

// De-energise the coils. The arm can then be moved by hand, so the
// reference is dropped.
void thetaRelease() {
  thetaStop();
  if (thetaTimerRunning) {
    portENTER_CRITICAL(&thetaMux);
    thetaReleaseRequest = true; // applied by the timer (sole coil writer)
    portEXIT_CRITICAL(&thetaMux);
  } else {
    thetaWriteCoils(0);
    thetaEnergized = false;
  }
  if (thetaReferenced)
    Serial.println("[THETA] Coils released: reference LOST (re-zero needed).");
  thetaReferenced = false;
  thetaApplyLimits();
}

// Declare the current arm position as arm angle 0 (pen over bed centre).
// Coils are energised first so the declared zero is a held detent.
bool thetaSetZero() {
  if (!thetaTimerRunning) {
    Serial.println("[THETA] Refused: step timer not running.");
    return false;
  }
  if (thetaIsMoving()) {
    Serial.println("[THETA] Refused: arm still moving.");
    return false;
  }
  portENTER_CRITICAL(&thetaMux);
  thetaGen.pos = 0;
  thetaGen.target = 0;
  thetaGen.trackBase = 0.0f;
  thetaGen.trackVel = 0.0f;
  thetaGen.mode = THETA_GEN_MOVE;
  thetaGen.dir = 0;
  thetaGen.speed = 0.0f;
  thetaEnergizeRequest = true; // timer energises the current phase
  portEXIT_CRITICAL(&thetaMux);
  thetaReferenced = true;
  thetaApplyLimits();
  thetaCmdTargetMm = 0.0f;
  return true;
}

// Loop-side supervision of point-to-point moves: periodic status, a
// completion message and a timeout. (TRACK moves are supervised by the line
// state machine.) Never blocks.
void thetaService() {
  if (!thetaMoveWatch)
    return;
  long pos, target;
  int mode, dir;
  float rate;
  unsigned long rateLimited, limitHits;
  thetaGetStatus(pos, target, mode, dir, rate, rateLimited, limitHits);
  if (mode != THETA_GEN_MOVE) {
    thetaMoveWatch = false;
    return;
  }
  unsigned long now = millis();
  if (pos == target && dir == 0) {
    thetaMoveWatch = false;
    thetaLogStatus("move complete");
  } else if (now - thetaMoveStartMs > THETA_MOVE_TIMEOUT_MS) {
    thetaStop();
    Serial.printf("[THETA] ERROR: move timeout after %lu ms (pos %ld, target "
                  "%ld). Stopped.\n",
                  now - thetaMoveStartMs, pos, target);
    sdLoggerLogEvent("THETA_TIMEOUT");
  } else if (now - thetaLastStatusMs >= THETA_STATUS_INTERVAL_MS) {
    thetaLastStatusMs = now;
    thetaLogStatus("moving");
  }
}

static float lastBedAngleDeg = 0.0f;
static float accumulatedBedAngleDeg = 0.0f;

// Polar IK (verbose; manual moves). Includes the swing-arm sideways
// correction: bed = theta - k * alpha / 2 (see MotionMath.h).
bool calculatePolarIK(float nozzleX, float nozzleY, float nozzleZ,
                      long &targetR_counts, long &targetTheta_steps,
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

  float armDeg = thetaArmDegForRadius(radialR);
  float bedDeg =
      swingArmBedDeg(accumulatedBedAngleDeg, armDeg, SWING_ARM_BED_COMP_SIGN);
  targetR_counts = bedAngleToMotorCounts(bedDeg);
  targetTheta_steps = thetaArmDegToSteps(armDeg);
  targetZ_counts = zMmToEncoderCounts(nozzleZ);
  Serial.printf("[IK] r=%.2f mm theta=%.3f deg arm=%.3f deg bed=%.3f deg -> "
                "R=%ld counts Theta=%ld steps\n",
                radialR, accumulatedBedAngleDeg, armDeg, bedDeg,
                targetR_counts, targetTheta_steps);

  return isfinite(bedDeg) && isfinite(armDeg);
}

// Same polar IK as calculatePolarIK() (same bed-angle accumulation, same
// swing-arm correction, same Z scaling) but silent, with a fractional arm
// angle, and advancing the bed-angle state passed in (the live globals when
// executing, copies when planning). Called every control tick.
bool polarTargetsFor(float x, float y, float z, float holdRadiusMm,
                     float &lastRawDeg, float &accDeg, long &rCounts,
                     float &armDeg, long &zCounts) {
  float r = sqrtf(x * x + y * y);
  if (!isfinite(r) || !isfinite(z))
    return false;
  if (r > RADIAL_MAX_RADIUS_MM + 0.001f)
    return false;
  advanceBedAngle(x, y, holdRadiusMm, lastRawDeg, accDeg);
  armDeg = thetaArmDegForRadius(r);
  float bedDeg = swingArmBedDeg(accDeg, armDeg, SWING_ARM_BED_COMP_SIGN);
  rCounts = bedAngleToMotorCounts(bedDeg);
  zCounts = zMmToEncoderCounts(z);
  return isfinite(bedDeg) && isfinite(armDeg);
}

// After a Theta-only move (bed not moved) the pen is no longer at
// currentX/Y. Recompute its bed-frame position with the forward kinematics
// and re-seed the bed-angle accumulator so the next IK has no bed jump.
void thetaSyncCartesianFromArm(float oldArmDeg, float newArmDeg) {
  float bedDeg = swingArmBedDeg(accumulatedBedAngleDeg, oldArmDeg,
                                SWING_ARM_BED_COMP_SIGN);
  float x = 0.0f, y = 0.0f;
  swingArmForward(bedDeg, newArmDeg, SWING_ARM_LENGTH_MM,
                  SWING_ARM_BED_COMP_SIGN, x, y);
  currentX = x;
  currentY = y;
  if (sqrtf(x * x + y * y) >= TRACK_CENTER_HOLD_RADIUS_MM) {
    float theta = bedDeg + swingArmBedOffsetDeg(newArmDeg,
                                                SWING_ARM_BED_COMP_SIGN);
    if (newArmDeg < 0.0f)
      theta += 180.0f; // backward swing: pen on the opposite ray
    accumulatedBedAngleDeg = theta;
    float raw = fmodf(theta, 360.0f);
    if (raw < 0.0f)
      raw += 360.0f;
    lastBedAngleDeg = raw;
  }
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
      continue; // Theta stepper has no PID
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
  manualTarget[2] = thetaPosition();   // Theta stepper (steps)
  manualTarget[3] = encoderCount[3];   // E motor
  // Hold Theta where it is until a jog is applied (previously the servo
  // target kept a stale value and could slew to 0 deg on a rejected jog).
  manualThetaTarget = manualTarget[2];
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
  long targetTheta_steps = thetaPosition();

  if (calculatePolarIK(nextX, nextY, nextZ, targetR_counts,
                       targetTheta_steps, targetZ_counts) &&
      thetaMoveTo(targetTheta_steps, sqrtf(nextX * nextX + nextY * nextY))) {
    currentX = nextX;
    currentY = nextY;
    currentZ = nextZ;
    manualTarget[0] = targetR_counts;
    manualTarget[1] = targetZ_counts;
    manualTarget[2] = targetTheta_steps;
    manualThetaTarget = targetTheta_steps;

    Serial.printf("[MANUAL] XYZ: %.2f %.2f %.2f → Targets (R-counts:%ld "
                  "Theta-steps:%ld (%.3f deg) Z-counts:%ld)\n",
                  currentX, currentY, currentZ, targetR_counts,
                  targetTheta_steps, thetaStepsToArmDeg(targetTheta_steps),
                  targetZ_counts);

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
    return; // Motor 2 is the Theta stepper (no AS5600)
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
      continue; // Skip Motor 2 (Theta stepper)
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
      long tp = thetaPosition();
      Serial.printf("[DIAG] Theta Axis (stepper) | Pos: %ld steps | Arm: "
                    "%.3f deg | r: %.2f mm | ref=%s coils=%s | GPIO "
                    "%d,%d,%d,%d\n",
                    tp, thetaStepsToArmDeg(tp),
                    swingArmRadiusForAngle(thetaStepsToArmDeg(tp),
                                           SWING_ARM_LENGTH_MM),
                    thetaReferenced ? "YES" : "NO",
                    thetaEnergized ? "ON" : "OFF", THETA_IN1_PIN,
                    THETA_IN2_PIN, THETA_IN3_PIN, THETA_IN4_PIN);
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
    return 0.0f; // Motor 2 is the Theta stepper (no DC PID)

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
    // Theta is a stepper driven by its own step generator (thetaMoveTo /
    // thetaTrack), not by a DC H-bridge.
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

// Stops every DC output and halts Theta stepping without printing (safe to
// call every loop). Theta coils stay energised so its position is held.
void stopAllMotorsSilent() {
  thetaStop();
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

// --- Encoderless E (extruder) ---
// The E encoder is optional at init. Without it encoderCount[3] never
// changes, so a closed-loop E move can never reach its target: the motor ran
// at its 190-PWM floor until the 15 s timeout aborted the line. Explicit
// behaviour now: with no E encoder the E motor is held OFF and every E target
// counts as reached (extrusion is skipped, announced once per print).
bool eClosedLoopAvailable() { return encoderPresent[3]; }

bool servoAxisE(long target, float dt) {
  if (!eClosedLoopAvailable()) {
    driveMotor(3, 0.0f, dt);
    return true;
  }
  return servoAxisToTarget(3, target, dt);
}

long trackAxisE(long target, float dt) {
  if (!eClosedLoopAvailable()) {
    driveMotor(3, 0.0f, dt);
    return 0;
  }
  return trackAxis(3, target, dt);
}

// Plans the straight line from the current commanded position to the target.
// Interpolation is Cartesian: the line is parameterised by arc length s and
// a trapezoidal s(t); the path speed is lowered until neither the bed nor the
// Theta arm exceeds its tracking limit anywhere on the line. Does not move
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
                            SWING_ARM_LENGTH_MM, SWING_ARM_BED_COMP_SIGN,
                            TRACK_SCAN_STEP_MM, TRACK_SCAN_MAX_SAMPLES);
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
  float armEnd = 0.0f;
  polarTargetsFor(tx, ty, tz, TRACK_CENTER_HOLD_RADIUS_MM, la, aa, rEnd,
                  armEnd, zEnd);
  // |r| along a straight line is largest at an endpoint, so checking both
  // ends against the arm's soft limits covers the whole line.
  float armStart = thetaArmDegForRadius(r0);
  if (armEnd > THETA_ARM_MAX_DEG + 1e-3f || armStart > THETA_ARM_MAX_DEG + 1e-3f) {
    Serial.printf("[PLAN] Line needs arm %.2f deg > limit %.2f deg.\n",
                  armEnd > armStart ? armEnd : armStart, THETA_ARM_MAX_DEG);
    return false;
  }
  trk.armEndDeg = armEnd;
  trk.thetaEndSteps = thetaArmDegToSteps(armEnd);

  if (preRotate) {
    lastBedAngleDeg = lastRaw;
    accumulatedBedAngleDeg = acc;
  }
  trk.phase = preRotate ? TRK_PREROTATE : TRK_TRACK;
  trk.peakErrR = 0;
  trk.peakErrZ = 0;
  trk.peakLagTheta = 0;
  trk.ticks = 0;
  trk.thetaRateLimitedAtStart = thetaRateLimitedCount();
  trk.syncSlowTicks = 0;
  trk.minTimeScale = 1.0f;
  trk.maxTickUs = 0;

  bool floorBound =
      trk.vPlanned <= PLOT_MIN_FEED_MM_PER_S + 1e-6f &&
      (trk.rates.bedDegPerMm * trk.vPlanned > bedMaxDegPerS ||
       trk.rates.armDegPerMm * trk.vPlanned > THETA_TRACK_MAX_DEG_PER_S);
  Serial.printf("[PLAN] line %d: (%.2f,%.2f)->(%.2f,%.2f) L=%.2fmm v=%.2fmm/s "
                "T=%.2fs bed=%.2fdeg/mm arm=%.3fdeg/mm rmin=%.2fmm | Theta "
                "%.2fmm %.3fdeg -> %.2fmm %.3fdeg (%ld steps)%s%s\n",
                myconut, trk.x0, trk.y0, tx, ty, trk.length, trk.vPlanned,
                trk.prof.total, trk.rates.bedDegPerMm,
                trk.rates.armDegPerMm, trk.rates.minRadiusMm, r0, armStart,
                sqrtf(tx * tx + ty * ty), armEnd, trk.thetaEndSteps,
                preRotate ? " [pre-rotate]" : "",
                floorBound ? " [WARN passes near centre: axes may lag]" : "");
  return true;
}

// Issues the s = 0 targets for the planned line and enters STATE_MOTION_TRACK.
// PID state is reset ONCE per line here, never per tick.
void startTrackedLine() {
  long rC = setpoint[0], zC = setpoint[1];
  float armDeg = thetaStepsToArmDeg(thetaPosition());
  polarTargetsFor(trk.x0, trk.y0, trk.z0, TRACK_CENTER_HOLD_RADIUS_MM,
                  lastBedAngleDeg, accumulatedBedAngleDeg, rC, armDeg, zC);
  long thetaStart = thetaArmDegToSteps(armDeg);
  long targets[4] = {rC, zC, thetaStart,
                     (long)lroundf(trk.e0 * STEPS_PER_MM_E)};
  for (int i = 0; i < 4; i++)
    setpoint[i] = targets[i];
  beginNewTargets(targets);
  // Theta holds the line start (normally where it already is) until the
  // trajectory clock starts moving the target.
  thetaTrack((float)thetaStart, 0.0f);
  trk.startMs = millis();
  trk.lastUs = micros();
  trk.tTraj = 0.0f;
  sysState = STATE_MOTION_TRACK;
}

// Trajectory clock scale for one axis lag: 1 below soft, 0 at/after hard.
float syncTimeScale(long lag, long soft, long hard) {
  if (lag <= soft)
    return 1.0f;
  if (lag >= hard)
    return 0.0f;
  return 1.0f - (float)(lag - soft) / (float)(hard - soft);
}

// Theta target (fractional steps) at trajectory time t of the current line.
float trackThetaStepsAt(float t) {
  if (t > trk.prof.total)
    t = trk.prof.total;
  float s = trapezoidDistance(trk.prof, t);
  float u = (trk.length > 1e-6f) ? s / trk.length : 1.0f;
  float px = trk.x0 + u * trk.dx;
  float py = trk.y0 + u * trk.dy;
  return thetaArmDegForRadius(sqrtf(px * px + py * py)) * THETA_STEPS_PER_DEG;
}

// True while any DC motor is energised or a motion sequence owns the
// motors. Blocking work (WiFi/MQTT reconnects, long diagnostics) must not run
// while this is true, otherwise the last PWM is held open-loop for seconds.
bool isMotionBusy() {
  if (isPrinterActive())
    return true;
  if (sysState == STATE_HOMING_SEEK || sysState == STATE_HOMING_ZERO ||
      sysState == STATE_HOMING_STANDOFF || sysState == STATE_HOMING_THETA)
    return true;
  if (thetaIsMoving())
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
  targets[2] = thetaPosition(); // Theta holds still during R/Z tests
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
  thetaLogStatus("halted by abort");
  sdLoggerLogEvent("MOTION_ABORT", reason);
  directAxisMove = false;
  manualMovePending = false;
  pausedPrintState = STATE_IDLE;
  sysState = STATE_IDLE;
}

// Single entry point for HOME (serial and MQTT). Only from IDLE: homing
// used to be startable in the middle of a print from the serial console.
void startHoming() {
  if (sysState != STATE_IDLE || pausedPrintState != STATE_IDLE) {
    Serial.println("[HOME] Refused: machine busy (send STOP first).");
    return;
  }
  r_home = false;
  z_home = false;
  homingStartMs = millis();
  if (!thetaReferenced) {
    Serial.println("[HOME] Theta is NOT referenced and has no home switch: "
                   "the arm will not be moved. Zero it with THETA JOG / "
                   "THETA ZERO.");
  }
  sysState = STATE_HOMING_SEEK;
}

// Serial Theta commands (cmd is upper-case):
//   THETA?            status
//   THETA ZERO        declare current arm position = 0 (pen over bed centre)
//   THETA JOG <deg>   relative arm jog (unreferenced: max +/-10 deg)
//   THETA OFF         de-energise coils (drops the reference)
//   THETA <mm>        absolute signed pen radius (referenced only)
// Everything except THETA? needs an idle machine.
void handleThetaCommand(const String &cmd) {
  if (cmd == "THETA?") {
    thetaLogStatus("status");
    return;
  }
  if (sysState != STATE_IDLE || pausedPrintState != STATE_IDLE) {
    Serial.println("[THETA] Refused: machine busy (Theta commands need IDLE; "
                   "send STOP first).");
    return;
  }
  sdLoggerLogEvent("CMD_THETA", cmd.c_str());

  if (cmd == "THETA ZERO") {
    if (thetaSetZero()) {
      currentX = 0.0f; // arm 0 = pen over the bed centre
      currentY = 0.0f;
      Serial.println("[THETA] Zero DECLARED by operator: arm = 0 deg (pen over "
                     "bed centre). Open loop: this is a reference, not a "
                     "measurement.");
      thetaLogStatus("referenced");
    }
    return;
  }
  if (cmd == "THETA OFF") {
    thetaRelease();
    thetaLogStatus("released");
    return;
  }
  if (cmd.startsWith("THETA JOG ")) {
    float deg = cmd.substring(10).toFloat();
    float oldArm = thetaStepsToArmDeg(thetaPosition());
    if (thetaJogRelative(deg)) {
      long pos, target;
      int mode, dir;
      float rate;
      unsigned long rl, lh;
      thetaGetStatus(pos, target, mode, dir, rate, rl, lh);
      Serial.printf("[THETA] Jog %+.2f deg -> target %ld steps%s\n", deg,
                    target,
                    thetaReferenced ? "" : " (UNREFERENCED: watch the arm)");
      if (thetaReferenced)
        thetaSyncCartesianFromArm(oldArm, thetaStepsToArmDeg(target));
      thetaLogStatus("jog start");
    }
    return;
  }
  // THETA <mm>
  String arg = cmd.substring(6);
  arg.trim();
  if (arg.length() == 0) {
    Serial.println("[THETA] Usage: THETA <mm> | THETA JOG <deg> | THETA ZERO "
                   "| THETA OFF | THETA?");
    return;
  }
  float radialMm = arg.toFloat();
  if (fabsf(radialMm) > RADIAL_MAX_RADIUS_MM) {
    Serial.printf("[THETA] Refused: |%.2f| mm exceeds %.1f mm.\n", radialMm,
                  RADIAL_MAX_RADIUS_MM);
    return;
  }
  float armDeg = thetaArmDegForRadius(radialMm);
  long steps = thetaArmDegToSteps(armDeg);
  float oldArm = thetaStepsToArmDeg(thetaPosition());
  Serial.printf("[TEST] Theta target %.2f mm -> arm %.3f deg -> %ld steps\n",
                radialMm, armDeg, steps);
  if (thetaMoveTo(steps, radialMm)) {
    thetaSyncCartesianFromArm(oldArm, armDeg);
    thetaLogStatus("move start");
  }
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

  // Theta axis (target radius, actual stepper position in steps)
  float thetaTargetMm = sqrtf(currentX * currentX + currentY * currentY);
  int thetaSteps = (int)thetaPosition();

  // Z axis
  float zTargetMm = (float)setpoint[1] / Z_COUNTS_PER_MM;
  float zActualMm = (float)encoderCount[1] / Z_COUNTS_PER_MM;
  float zErrorMm = zTargetMm - zActualMm;

  sdLoggerLogMotion(
      rTargetDeg, rActualDeg, rErrorCounts,
      rawEncoderAngle[0], encoderCount[0], lastMotorPwm[0], lastMotorDir[0],
      thetaTargetMm, thetaSteps,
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

  // Theta axis: 28BYJ-48 stepper on a ULN2003A (no servo, no LEDC timers).
  // Coils start OFF and the position starts UNREFERENCED: nothing moves.
  thetaInit();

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
  if (!eClosedLoopAvailable()) {
    Serial.println("[E] No E encoder: E motor will be held OFF and extrusion "
                   "skipped (encoderless E is not driven open-loop).");
  }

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
      startHoming();
    } else if (serCmd.startsWith("R ")) {
      float bedDeg = serCmd.substring(2).toFloat();
      long rCounts = bedAngleToMotorCounts(bedDeg);
      Serial.printf("[TEST] R Bed Target: %.2f deg → %ld counts\n", bedDeg,
                    rCounts);
      sdLoggerLogEvent("CMD_MOVE_R", serCmd.c_str());
      startDirectAxisMove(0, rCounts);
    } else if (serCmd == "THETA?" || serCmd.startsWith("THETA ")) {
      handleThetaCommand(serCmd);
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
          startHoming();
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

      if (valid && !thetaReferenced) {
        // Every Cartesian jog moves the arm; with no reference its soft
        // limits are unknown.
        Serial.println("[MANUAL] XYZ jog refused: Theta not referenced "
                       "(THETA JOG / THETA ZERO first).");
      } else if (valid) {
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
        } else if (!thetaReferenced) {
          Serial.println("[MOTION] Print refused: Theta arm not referenced. "
                         "Jog it with \"THETA JOG <deg>\" until the pen is "
                         "over the bed centre, then send \"THETA ZERO\".");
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

    // Theta runs its own trapezoidal move (started in applyPendingManualMove);
    // here we only check whether it has arrived.
    bool thetaReached = thetaAtTarget(manualThetaTarget);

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
    // Z Height Homing (drives DOWN towards Z_LIMIT_PIN at bed), bounded by
    // Z_HOMING_TIMEOUT_MS: a broken switch or wire no longer drives Z into
    // the bed forever.
    if (!z_home && millis() - homingStartMs > Z_HOMING_TIMEOUT_MS) {
      analogWrite(motorPinB2, 0);
      analogWrite(motorPinB1, 0);
      Serial.printf("[HOME] Z limit switch not triggered within %lu ms.\n",
                    Z_HOMING_TIMEOUT_MS);
      abortMotion("homing: Z limit switch timeout");
      break;
    }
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
    // Theta is NOT moved here: there is no Theta switch, and swinging the
    // arm while the pen descends onto the bed would drag it. A referenced
    // arm returns to its zero in STATE_HOMING_THETA, after the Z standoff.

    if (r_home && z_home) {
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
    setpointHome[2] = 0;                         // Theta arm zero (steps)
    setpointHome[3] = 0;

    // (The old servo sweep 0 -> 90 -> 180 -> 90 deg with a blocking 300 ms
    // delay is gone: it drove the arm far outside its 20..140 deg window.)
    beginNewTargets(setpointHome);
    Serial.println("[HOME] Moving Z to standoff (10 mm)...");
    sysState = STATE_HOMING_STANDOFF;
    break;
  }

  case STATE_HOMING_STANDOFF: {
    float dt = pidElapsedSeconds();

    updateEncoderFromAS5600(0);
    updateEncoderFromAS5600(1);

    if (controlledEncoderFault(false)) {
      abortMotion("homing: R/Z encoder feedback lost");
      break;
    }

    long zError = setpointHome[1] - encoderCount[1];
    if (abs(zError) <= MOTION_TOLERANCE_COUNTS) {
      stopAllMotors();
      currentZ = 10.0f;
      currentE = 0.0f;
      // Make the shared setpoints describe the homed position. They used to
      // stay at their old values (Z = 0), so the next serial "R" test move
      // also drove Z back down to 0 counts.
      setpoint[0] = encoderCount[0];
      setpoint[1] = setpointHome[1];
      setpoint[3] = encoderCount[3];
      if (thetaReferenced && thetaMoveTo(setpointHome[2], 0.0f)) {
        // Pen is lifted now: bring the arm to its zero (pen over centre).
        Serial.println("[HOME] Z standoff reached. Returning Theta arm to "
                       "zero (soft-limited, timed)...");
        motionTargetStartMs = millis();
        sysState = STATE_HOMING_THETA;
      } else {
        setpoint[2] = thetaPosition();
        currentX = HOME_X; // meaningless until Theta is referenced; prints
        currentY = HOME_Y; // and XYZ jogs are refused until then
        Serial.println("[HOME] R/Z homed. Theta NOT referenced: arm left "
                       "where it is (THETA JOG / THETA ZERO to reference).");
        sdLoggerLogEvent("HOMING_COMPLETE", "theta unreferenced");
        captureAndLogMotion("IDLE");
        sysState = STATE_IDLE;
      }
    } else if (millis() - motionTargetStartMs > MOTION_TIMEOUT_MS) {
      abortMotion("homing: Z standoff not reached in 15 s");
    } else {
      driveMotor(1, calculatePID(1, setpointHome[1], dt), dt);
    }
    break;
  }

  case STATE_HOMING_THETA: {
    // Bounded, soft-limited return of a REFERENCED arm to its zero. Open
    // loop: arrival means "commanded steps issued", not "position sensed".
    if (thetaAtTarget(setpointHome[2])) {
      currentX = HOME_X;
      currentY = HOME_Y;
      setpoint[2] = setpointHome[2];
      Serial.println("[HOME] Polar homing sequence complete ✅ (Theta at its "
                     "declared zero)");
      sdLoggerLogEvent("HOMING_COMPLETE");
      captureAndLogMotion("IDLE");
      sysState = STATE_IDLE;
    } else if (millis() - motionTargetStartMs > MOTION_TIMEOUT_MS) {
      abortMotion("homing: Theta did not reach zero in 15 s");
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
    if (!eClosedLoopAvailable()) {
      Serial.println("[E] No E encoder: E motor held OFF for this print, "
                     "extrusion values are ignored.");
      sdLoggerLogEvent("E_DISABLED", "no encoder");
    }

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
                     (int)trk.thetaEndSteps, 0);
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
  // R/Z/E/Theta targets, then runs the R PID and hands the Theta stepper its
  // target (position + feed-forward velocity) in the same pass. The stepper
  // itself steps from its timer, so nothing here blocks. The trajectory
  // clock is slowed if R or Theta lags, so neither can run ahead.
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
      bool eOk = servoAxisE(setpoint[3], dt);
      // Theta holds the line start (pen stays at the centre).
      bool thOk = thetaAtTarget(setpoint[2]);
      if (rOk && zOk && eOk && thOk) {
        long targets[4] = {setpoint[0], setpoint[1], setpoint[2], setpoint[3]};
        beginNewTargets(targets);
        trk.startMs = millis();
        trk.lastUs = micros();
        trk.tTraj = 0.0f;
        trk.phase = TRK_TRACK;
      } else if (millis() - motionTargetStartMs > MOTION_TIMEOUT_MS) {
        abortMotion("pre-rotation timeout (bed heading not reached in 15 s)");
      }
      break;
    }

    if (trk.phase == TRK_TRACK) {
      // Trajectory clock: wall time, scaled by k in [0,1] when an axis lags
      // its moving target (lags measured against the previous tick's
      // setpoints, i.e. before they are advanced).
      unsigned long nowUs = micros();
      float wallDt = (float)(nowUs - trk.lastUs) * 1e-6f;
      trk.lastUs = nowUs;
      if (wallDt > PID_DT_MAX_S)
        wallDt = PID_DT_MAX_S;
      long lagTheta = labs(setpoint[2] - thetaPosition());
      if (lagTheta > trk.peakLagTheta)
        trk.peakLagTheta = lagTheta;
      float k = 1.0f;
      if (TRACK_SYNC_ENABLE) {
        long lagR = labs(setpoint[0] - encoderCount[0]);
        float kR = syncTimeScale(lagR, R_SYNC_SOFT_ERR_COUNTS,
                                 R_SYNC_HARD_ERR_COUNTS);
        float kT = syncTimeScale(lagTheta, THETA_SYNC_SOFT_ERR_STEPS,
                                 THETA_SYNC_HARD_ERR_STEPS);
        k = (kR < kT) ? kR : kT;
        if (k < 1.0f)
          trk.syncSlowTicks++;
        if (k < trk.minTimeScale)
          trk.minTimeScale = k;
      }
      trk.tTraj += wallDt * k;
      // A clock held at zero forever (axis stalled below the abort error)
      // must still end the line.
      unsigned long maxLineMs =
          (unsigned long)(trk.prof.total * 1000.0f * TRACK_MAX_TIME_STRETCH) +
          MOTION_TIMEOUT_MS;
      if (millis() - trk.startMs > maxLineMs) {
        abortMotion("line stalled (axes not keeping up with the trajectory)");
        break;
      }
      float t = trk.tTraj;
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
      float armDeg = 0.0f;
      if (!polarTargetsFor(px, py, pz, TRACK_CENTER_HOLD_RADIUS_MM,
                           lastBedAngleDeg, accumulatedBedAngleDeg, rC, armDeg,
                           zC)) {
        abortMotion("polar IK failed mid-line");
        break;
      }
      // Theta target in fractional steps, computed from the ABSOLUTE arm
      // angle every tick (no accumulated rounding), plus the feed-forward
      // velocity of the same trajectory so the step timer moves smoothly
      // between loop ticks instead of in bursts.
      float thetaSteps = armDeg * THETA_STEPS_PER_DEG;
      float thetaVel = 0.0f;
      if (lineEnd) {
        thetaSteps = (float)trk.thetaEndSteps;
      } else {
        float tA = t + THETA_TRACK_LOOKAHEAD_S;
        if (tA > trk.prof.total)
          tA = trk.prof.total;
        if (tA - t > 1e-5f)
          thetaVel = (trackThetaStepsAt(tA) - thetaSteps) / (tA - t) * k;
      }
      long eC = (long)lroundf(pe * STEPS_PER_MM_E);
      setpoint[0] = rC;
      setpoint[1] = zC;
      setpoint[2] = (long)lroundf(thetaSteps);
      setpoint[3] = eC;
      currentX = px;
      currentY = py;
      currentZ = pz;
      currentE = pe;

      // Same tick, same point: R PID, Z/E PID and the Theta target together.
      thetaTrack(thetaSteps, thetaVel);
      long errR = trackAxis(0, rC, dt);
      long errZ = trackAxis(1, zC, dt);
      trackAxisE(eC, dt);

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
    bool eReached = servoAxisE(setpoint[3], dt);
    thetaTrack((float)trk.thetaEndSteps, 0.0f); // hold the exact end target
    // Open loop: "reached" = the generator has issued every step.
    bool thetaReached = thetaAtTarget(trk.thetaEndSteps);

    if (rReached && zReached && eReached && thetaReached) {
      stopAllMotorsSilent();
      captureAndLogMotion("DWELL");
      Serial.printf("[LINE] %d done: L=%.2fmm v=%.2fmm/s T=%.2fs (took "
                    "%.2fs) | pkErrR=%ld pkErrZ=%ld counts | Theta end=%ld "
                    "steps (%.3f deg) pkLag=%ld steps rateLim=%lu | "
                    "syncSlow=%lu minK=%.2f | ticks=%lu maxTick=%luus\n",
                    myconut, trk.length, trk.vPlanned, trk.prof.total,
                    (millis() - trk.startMs) / 1000.0f, trk.peakErrR,
                    trk.peakErrZ, trk.thetaEndSteps, trk.armEndDeg,
                    trk.peakLagTheta,
                    thetaRateLimitedCount() - trk.thetaRateLimitedAtStart,
                    (unsigned long)trk.syncSlowTicks, trk.minTimeScale,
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
    bool eReached = servoAxisE(setpoint[3], dt);
    bool thetaReached = thetaAtTarget(setpoint[2]); // held during R/Z tests

    // Status output rate-limited (was ~150 chars every iteration, which at
    // 115200 baud throttled this loop to roughly 70 Hz).
    static unsigned long lastMotionStatusMs = 0;
    if (currentTime - lastMotionStatusMs >= MOTION_STATUS_INTERVAL_MS) {
      lastMotionStatusMs = currentTime;
      Serial.printf("[MOTION] R T:%ld E:%ld | Z T:%ld E:%ld | E T:%ld E:%ld | "
                    "Theta:%ld/%ld steps | reached R:%d Z:%d E:%d Th:%d\n",
                    setpoint[0], encoderCount[0], setpoint[1],
                    encoderCount[1], setpoint[3], encoderCount[3],
                    thetaPosition(), setpoint[2], rReached, zReached,
                    eReached, thetaReached);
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

  // Theta point-to-point supervision (status, completion, timeout).
  thetaService();

  // SD logger records are written by its background task on core 0
  // (sdLoggerWorkerTask). The extra sdLoggerProcess() call that used to run
  // here put SD writes/flushes inside the core-1 motion loop and raced the
  // task on the logger's static batch buffer.
}