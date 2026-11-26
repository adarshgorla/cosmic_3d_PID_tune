/*
  Antenna skew (polarisation) rotator — ESP32-S3 + L298N + JK42HS40-1704 + 2 limit switches
  ------------------------------------------------------------------------------------------
  Rev v3 (back to L298N)

  Motor  : JK42HS40-1704, NEMA 17, 40 mm, 1.8 deg, 1.7 A/phase, ~1.65 ohm, 0.40 N.m holding
  Driver : L298N module. It has NO current limit, so the motor supply (VS) is fed from an
           adjustable CC/CV buck (e.g. XL4015) set to ~6 V with a 2 A current limit, and
           ENA/ENB are PWM'd for fine tuning (DUTY command). Target ~1.0-1.2 A per coil.
           Do NOT put 12 V straight on VS with this motor: (12 - ~3 V) / 1.65 ohm = ~5.5 A.
  Board  : ESP32-S3-DevKitC-1 (pins avoid strapping, USB, flash and octal-PSRAM pins)
  Core   : Arduino-ESP32 2.x or 3.x
  Library: AccelStepper (Mike McCauley) — Library Manager

  Serial commands (115200 baud, newline-terminated, case-insensitive):
    HOME              home on the CCW limit switch, then go to 0.00 deg
                      (USE_LIMIT_SWITCHES = false: just sets the current position as 0.00)
    ZERO              set the current position as 0.00 deg (marks the axis as homed)
    MOVE <deg>        absolute move, needs HOME first    e.g. MOVE 45
    JOG <+/-deg>      relative move, allowed before HOME  e.g. JOG -2.5
    STOP              stop now
    POS?              current angle
    STATUS?           full status line
    EN 0|1            de-energise / energise the motor coils
    DUTY <run> <hold> ENA/ENB PWM duty in %, for current tuning  e.g. DUTY 100 50
    HELP

  Replies: OK ..., POS <deg>, STATUS ..., ERR RANGE | NOT_HOMED | LIMIT_CW |
           LIMIT_CCW | HOME_FAIL | DISABLED | UNKNOWN
*/

#include <AccelStepper.h>

// ============================== PINS ==============================
// L298N inputs (3.3 V logic is fine for the L298, VIH min = 2.3 V)
constexpr uint8_t PIN_IN1 = 4;
constexpr uint8_t PIN_IN2 = 5;
constexpr uint8_t PIN_IN3 = 6;
constexpr uint8_t PIN_IN4 = 7;
// L298N ENA / ENB (remove the two ENA/ENB jumpers on the module)
constexpr uint8_t PIN_ENA = 17;
constexpr uint8_t PIN_ENB = 18;
// Limit switch module "S" outputs. Module "V" goes to 3V3 — NEVER 5 V.
constexpr uint8_t PIN_LIM_CW  = 15;   // switch at the + end of travel
constexpr uint8_t PIN_LIM_CCW = 16;   // switch at the - end of travel (home)
constexpr uint8_t PIN_LED     = 2;    // optional status LED

// ============================ MECHANICS ===========================
constexpr float MOTOR_FULL_STEPS = 200.0f;  // JK42HS40: 1.8 deg
constexpr float GEAR_RATIO       = 6.0f;    // motor turns per feed turn — SET TO YOUR GEARING
constexpr bool  HALF_STEP        = true;    // half-step: 0.15 deg/step at the feed with 6:1
constexpr bool  INVERT_DIR       = false;   // flip if JOG +5 moves AWAY from the CW switch

constexpr float STEPS_PER_DEG =
    MOTOR_FULL_STEPS * (HALF_STEP ? 2.0f : 1.0f) * GEAR_RATIO / 360.0f;

constexpr float SOFT_MIN_DEG = -90.0f;        // allowed MOVE range
constexpr float SOFT_MAX_DEG =  90.0f;
constexpr float LIM_CCW_DEG  = -93.0f;        // feed angle where the CCW switch trips
constexpr float HOME_MAX_TRAVEL_DEG = 200.0f; // give up if switch not found in this travel
constexpr float HOME_BACKOFF_DEG    = 3.0f;

// ============================ MOTION ==============================
// Low-voltage L298N drive loses torque fast with speed: keep it slow.
constexpr float MAX_SPEED  = 300.0f;   // half-steps/s  (= 45 deg/s at the feed with 6:1)
constexpr float ACCEL      = 600.0f;   // half-steps/s^2
constexpr float HOME_FAST  = 150.0f;
constexpr float HOME_SLOW  = 30.0f;

// =========================== LIMIT LOGIC ==========================
// TEST MODE: set false to run with NO limit switches connected.
// Then HOME / ZERO just take the current position as 0.00 deg, and only the
// soft range (+/-90 deg from that zero) protects the travel. Jog carefully.
constexpr bool USE_LIMIT_SWITCHES = false;

// Most 3-pin endstop modules read HIGH when pressed (and HIGH if a wire breaks,
// which is fail-safe). Check with STATUS? and flip if needed.
constexpr int LIMIT_ACTIVE_LEVEL = HIGH;

// ======================== COIL CURRENT (PWM) ======================
// Coarse current = buck voltage. Fine trim = these duties (also settable with DUTY).
uint8_t runDutyPct  = 100;   // while moving
uint8_t holdDutyPct = 50;    // standing still (0 = coils off when idle). Keeps the L298N cooler.
constexpr uint32_t HOLD_DELAY_MS = 300;
constexpr uint32_t PWM_FREQ = 20000;   // 20 kHz: inaudible, within L298 switching ability
constexpr uint8_t  PWM_BITS = 8;

// ==================================================================

AccelStepper stepper(HALF_STEP ? AccelStepper::HALF4WIRE : AccelStepper::FULL4WIRE,
                     INVERT_DIR ? PIN_IN2 : PIN_IN1,
                     INVERT_DIR ? PIN_IN1 : PIN_IN2,
                     PIN_IN3, PIN_IN4);

enum class State { IDLE, MOVING, HOME_SEEK_FAST, HOME_BACKOFF, HOME_SEEK_SLOW };
State state = State::IDLE;

bool homed = false;
bool coilsEnabled = true;
bool holding = false;
uint32_t lastMotionMs = 0;
long homeStartPos = 0;

// ------------------------------------------------------------------
inline long  degToSteps(float d) { return lroundf(d * STEPS_PER_DEG); }
inline float stepsToDeg(long s)  { return (float)s / STEPS_PER_DEG; }

inline bool limCW()  { return USE_LIMIT_SWITCHES && digitalRead(PIN_LIM_CW)  == LIMIT_ACTIVE_LEVEL; }
inline bool limCCW() { return USE_LIMIT_SWITCHES && digitalRead(PIN_LIM_CCW) == LIMIT_ACTIVE_LEVEL; }

void pwmInit() {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcAttach(PIN_ENA, PWM_FREQ, PWM_BITS);
  ledcAttach(PIN_ENB, PWM_FREQ, PWM_BITS);
#else
  ledcSetup(0, PWM_FREQ, PWM_BITS); ledcAttachPin(PIN_ENA, 0);
  ledcSetup(1, PWM_FREQ, PWM_BITS); ledcAttachPin(PIN_ENB, 1);
#endif
}

void setDuty(uint8_t pct) {
  uint32_t d = (uint32_t)pct * ((1u << PWM_BITS) - 1) / 100u;
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcWrite(PIN_ENA, d);
  ledcWrite(PIN_ENB, d);
#else
  ledcWrite(0, d);
  ledcWrite(1, d);
#endif
}

void coilsRun() {
  if (!coilsEnabled) return;
  stepper.enableOutputs();
  setDuty(runDutyPct);
  holding = false;
}

void coilsHold() {
  if (!coilsEnabled || holdDutyPct == 0) {
    setDuty(0);
    stepper.disableOutputs();       // all IN pins low -> no coil current
  } else {
    setDuty(holdDutyPct);
  }
  holding = true;
}

// Stop instantly (no decel ramp) — used when a switch trips.
void hardStop() {
  stepper.setSpeed(0);
  stepper.moveTo(stepper.currentPosition());
  state = State::IDLE;
  lastMotionMs = millis();
}

const char* stateName() {
  switch (state) {
    case State::IDLE:           return "IDLE";
    case State::MOVING:         return "MOVING";
    case State::HOME_SEEK_FAST:
    case State::HOME_BACKOFF:
    case State::HOME_SEEK_SLOW: return "HOMING";
  }
  return "?";
}

void printStatus() {
  Serial.printf("STATUS %s HOMED %d POS %.2f LIM_CW %d LIM_CCW %d EN %d DUTY %u/%u\n",
                stateName(), homed, stepsToDeg(stepper.currentPosition()),
                limCW(), limCCW(), coilsEnabled, runDutyPct, holdDutyPct);
}

// ------------------------------------------------------------------
void startMoveSteps(long target) {
  if (!coilsEnabled) { Serial.println("ERR DISABLED"); return; }
  coilsRun();
  stepper.setMaxSpeed(MAX_SPEED);
  stepper.setAcceleration(ACCEL);
  stepper.moveTo(target);
  state = State::MOVING;
}

void setZeroHere() {
  if (state != State::IDLE) hardStop();
  stepper.setCurrentPosition(0);
  homed = true;
  Serial.println("OK HOMED");
  Serial.printf("OK DONE POS %.2f\n", 0.0f);
}

void startHome() {
  if (!USE_LIMIT_SWITCHES) { setZeroHere(); return; }
  if (!coilsEnabled) { Serial.println("ERR DISABLED"); return; }
  homed = false;
  coilsRun();
  homeStartPos = stepper.currentPosition();
  stepper.setMaxSpeed(HOME_FAST);
  stepper.setAcceleration(ACCEL);
  if (limCCW()) {                     // already on the switch -> back off first
    stepper.move(degToSteps(HOME_BACKOFF_DEG));
    state = State::HOME_BACKOFF;
  } else {
    stepper.setSpeed(-HOME_FAST);
    state = State::HOME_SEEK_FAST;
  }
  Serial.println("OK HOMING");
}

// ------------------------------------------------------------------
void serviceMotion() {
  // Direction we are trying to go (+1 toward CW switch, -1 toward CCW switch)
  int dir = 0;
  if (state == State::HOME_SEEK_FAST || state == State::HOME_SEEK_SLOW) dir = -1;
  else if (state == State::MOVING || state == State::HOME_BACKOFF) {
    long dtg = stepper.distanceToGo();
    dir = (dtg > 0) - (dtg < 0);
  }

  // Hard limit protection — always active
  if (dir > 0 && limCW()) {
    hardStop();
    homed = false;                    // unexpected switch hit: position is suspect
    Serial.println("ERR LIMIT_CW");
    return;
  }
  if (dir < 0 && limCCW()) {
    if (state == State::HOME_SEEK_FAST) {
      hardStop();
      stepper.setMaxSpeed(HOME_FAST);
      stepper.setAcceleration(ACCEL);
      stepper.move(degToSteps(HOME_BACKOFF_DEG));
      state = State::HOME_BACKOFF;
      return;
    }
    if (state == State::HOME_SEEK_SLOW) {
      hardStop();
      stepper.setCurrentPosition(degToSteps(LIM_CCW_DEG));
      homed = true;
      Serial.println("OK HOMED");
      startMoveSteps(0);              // park at 0 deg
      return;
    }
    hardStop();
    homed = false;
    Serial.println("ERR LIMIT_CCW");
    return;
  }

  switch (state) {
    case State::IDLE:
      if (!holding && millis() - lastMotionMs > HOLD_DELAY_MS) coilsHold();
      break;

    case State::MOVING:
      if (!stepper.run()) {
        state = State::IDLE;
        lastMotionMs = millis();
        Serial.printf("OK DONE POS %.2f\n", stepsToDeg(stepper.currentPosition()));
      }
      break;

    case State::HOME_SEEK_FAST:
      stepper.runSpeed();
      if (labs(stepper.currentPosition() - homeStartPos) > degToSteps(HOME_MAX_TRAVEL_DEG)) {
        hardStop();
        Serial.println("ERR HOME_FAIL");
      }
      break;

    case State::HOME_BACKOFF:
      if (!stepper.run()) {
        if (limCCW()) {               // still on the switch after back-off
          hardStop();
          Serial.println("ERR HOME_FAIL");
        } else {
          stepper.setMaxSpeed(HOME_SLOW);
          stepper.setSpeed(-HOME_SLOW);
          homeStartPos = stepper.currentPosition();
          state = State::HOME_SEEK_SLOW;
        }
      }
      break;

    case State::HOME_SEEK_SLOW:
      stepper.runSpeed();
      if (labs(stepper.currentPosition() - homeStartPos) > degToSteps(2 * HOME_BACKOFF_DEG + 2)) {
        hardStop();
        Serial.println("ERR HOME_FAIL");
      }
      break;
  }
}

// ------------------------------------------------------------------
void handleCommand(String line) {
  line.trim();
  line.toUpperCase();
  if (line.isEmpty()) return;

  int sp = line.indexOf(' ');
  String cmd = sp < 0 ? line : line.substring(0, sp);
  String arg = sp < 0 ? ""   : line.substring(sp + 1);
  arg.trim();

  bool busy = state != State::IDLE;

  if (cmd == "HOME") {
    startHome();
  } else if (cmd == "ZERO") {
    setZeroHere();
  } else if (cmd == "MOVE") {
    if (arg.isEmpty()) { Serial.println("ERR RANGE"); return; }
    if (!homed) { Serial.println("ERR NOT_HOMED"); return; }
    float deg = arg.toFloat();
    if (deg < SOFT_MIN_DEG || deg > SOFT_MAX_DEG) { Serial.println("ERR RANGE"); return; }
    startMoveSteps(degToSteps(deg));
    Serial.printf("OK MOVE %.2f\n", deg);
  } else if (cmd == "JOG") {
    if (arg.isEmpty()) { Serial.println("ERR RANGE"); return; }
    float d = arg.toFloat();
    long target = (busy ? stepper.targetPosition() : stepper.currentPosition()) + degToSteps(d);
    if (homed && (stepsToDeg(target) < SOFT_MIN_DEG || stepsToDeg(target) > SOFT_MAX_DEG)) {
      Serial.println("ERR RANGE"); return;
    }
    startMoveSteps(target);
    Serial.printf("OK JOG %.2f\n", d);
  } else if (cmd == "STOP") {
    if (state == State::MOVING) { stepper.stop(); }   // decelerated stop
    else { hardStop(); }
    Serial.println("OK STOP");
  } else if (cmd == "POS?") {
    Serial.printf("POS %.2f\n", stepsToDeg(stepper.currentPosition()));
  } else if (cmd == "STATUS?") {
    printStatus();
  } else if (cmd == "EN") {
    if (busy) { hardStop(); }
    coilsEnabled = arg.toInt() != 0;
    if (coilsEnabled) coilsRun(); else { setDuty(0); stepper.disableOutputs(); }
    lastMotionMs = millis();
    Serial.printf("OK EN %d\n", coilsEnabled);
  } else if (cmd == "DUTY") {
    int sp2 = arg.indexOf(' ');
    int r = arg.toInt();
    int h = sp2 < 0 ? holdDutyPct : arg.substring(sp2 + 1).toInt();
    runDutyPct  = constrain(r, 0, 100);
    holdDutyPct = constrain(h, 0, 100);
    if (coilsEnabled) setDuty(holding ? holdDutyPct : runDutyPct);
    Serial.printf("OK DUTY %u %u\n", runDutyPct, holdDutyPct);
  } else if (cmd == "HELP") {
    Serial.println("HOME | ZERO | MOVE <deg> | JOG <deg> | STOP | POS? | STATUS? | EN 0|1 | DUTY <run%> <hold%>");
  } else {
    Serial.println("ERR UNKNOWN");
  }
}

void serviceSerial() {
  static String buf;
  while (Serial.available()) {
    char c = (char)Serial.read();
    if (c == '\n' || c == '\r') {
      if (buf.length()) handleCommand(buf);
      buf = "";
    } else if (buf.length() < 64) {
      buf += c;
    }
  }
}

void serviceLed() {
  // solid = homed & idle, slow blink = not homed, fast blink = moving/homing
  uint32_t t = millis();
  bool on;
  if (state != State::IDLE) on = (t / 100) % 2;
  else if (!homed)          on = (t / 500) % 2;
  else                      on = true;
  digitalWrite(PIN_LED, on);
}

// ------------------------------------------------------------------
void setup() {
  Serial.begin(115200);
  if (USE_LIMIT_SWITCHES) {
    pinMode(PIN_LIM_CW,  INPUT_PULLUP);
    pinMode(PIN_LIM_CCW, INPUT_PULLUP);
  }
  pinMode(PIN_LED, OUTPUT);

  pwmInit();
  setDuty(0);
  stepper.setMaxSpeed(MAX_SPEED);
  stepper.setAcceleration(ACCEL);
  stepper.disableOutputs();
  lastMotionMs = millis();
  holding = true;

  delay(300);
  Serial.printf("\nSkew rotator v3 (L298N + JK42HS40) ready. %.3f steps/deg. Type HELP.\n", STEPS_PER_DEG);
  if (!USE_LIMIT_SWITCHES)
    Serial.println("TEST MODE: limit switches disabled. Jog to the 0 deg mark, then send ZERO (or HOME).");
  printStatus();
}

void loop() {
  serviceSerial();
  serviceMotion();
  serviceLed();
}
