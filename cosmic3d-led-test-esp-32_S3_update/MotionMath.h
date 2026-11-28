// MotionMath.h — pure, hardware-free motion helpers for the Cosmic Polar 400.
//
// Everything in this header is deterministic arithmetic with no Arduino, Wire
// or Serial dependency, so the exact same logic can be exercised off-target
// (see tests/test_theta_kinematics.cpp, a host-compiled check).
//
// Conventions (unchanged from the original firmware):
//   * AS5600 raw angle: 12 bit, 0..4095 counts per motor-shaft revolution.
//   * Encoder counts and PID setpoints are both motor-shaft counts.
//   * Bed angle accumulates continuously (multi-turn) via shortest step.
#pragma once

#include <math.h>
#include <stdint.h>
#include <stdlib.h>

#define AS5600_COUNTS_PER_REV 4096L
#define AS5600_HALF_REV 2048L

// -----------------------------------------------------------------------------
// Encoder wraparound (identical semantics to the working JEST_PID_2M test).
// Returns the signed shortest delta in [-2048, 2048]. rotationStep receives
// -1 / 0 / +1 matching the original totalRotations bookkeeping.
// -----------------------------------------------------------------------------
static inline long as5600WrapDelta(uint16_t current, long last,
                                   int *rotationStep) {
  long diff = (long)current - last;
  int step = 0;
  if (diff > AS5600_HALF_REV) {
    diff -= AS5600_COUNTS_PER_REV;
    step = -1;
  } else if (diff < -AS5600_HALF_REV) {
    diff += AS5600_COUNTS_PER_REV;
    step = 1;
  }
  if (rotationStep)
    *rotationStep = step;
  return diff;
}

// Result codes for encoderTrackSample().
#define ENC_SAMPLE_COUNTED 0   // valid read, delta returned
#define ENC_SAMPLE_BASELINE 1  // first valid read after (re)start: no motion
#define ENC_SAMPLE_FAILED -1   // I2C read failed: state untouched
#define ENC_SAMPLE_FAULT -2    // too many consecutive failures: re-baseline

// One encoder sample. A failed read never modifies lastAngle and never
// produces a delta (the old firmware treated a failed read as angle 0, which
// can corrupt the accumulated count by a full 4096-count revolution).
//
// After maxConsecutiveFails failures in a row the baseline is invalidated so
// the next good read re-baselines instead of producing one huge jump.
static inline int encoderTrackSample(bool readOk, uint16_t angle,
                                     long &lastAngle, bool &baselineValid,
                                     uint8_t &failCount,
                                     uint8_t maxConsecutiveFails,
                                     long &deltaOut, int &rotationStepOut) {
  deltaOut = 0;
  rotationStepOut = 0;
  if (!readOk) {
    if (failCount < 255)
      failCount++;
    if (failCount >= maxConsecutiveFails) {
      baselineValid = false;
      return ENC_SAMPLE_FAULT;
    }
    return ENC_SAMPLE_FAILED;
  }
  failCount = 0;
  angle &= 0x0FFF;
  if (!baselineValid) {
    lastAngle = angle;
    baselineValid = true;
    return ENC_SAMPLE_BASELINE;
  }
  deltaOut = as5600WrapDelta(angle, lastAngle, &rotationStepOut);
  lastAngle = angle;
  return ENC_SAMPLE_COUNTED;
}

// -----------------------------------------------------------------------------
// PID step. Same structure as the original calculatePID():
//   P = Kp*e,  I = Ki*clamp(sum(e*dt)),  D = Kd*(e - e_prev)/dt
// plus the integral active zone used by the working reference sketch:
//   activeZone > 0  : integrate only while |e| <= activeZone, else reset to 0
//   activeZone <= 0 : always integrate (legacy production behaviour)
// -----------------------------------------------------------------------------
struct PIDTerms {
  float p;
  float i;
  float d;
  float out;
};

static inline PIDTerms pidStep(long error, float dt, float kp, float ki,
                               float kd, float &integral, long &prevError,
                               long activeZone, float integralLimit) {
  if (!(dt > 0.0f))
    dt = 0.001f;

  if (activeZone <= 0 || labs(error) <= activeZone) {
    integral += (float)error * dt;
    if (integral > integralLimit)
      integral = integralLimit;
    else if (integral < -integralLimit)
      integral = -integralLimit;
  } else {
    integral = 0.0f;
  }

  PIDTerms t;
  t.p = kp * (float)error;
  t.i = ki * integral;
  t.d = kd * ((float)(error - prevError) / dt);
  t.out = t.p + t.i + t.d;
  prevError = error;
  return t;
}

// PWM magnitude with stiction floor and saturation (original driveMotor rule).
static inline int pwmMagnitude(float output, int floorPwm, int maxPwm) {
  int pwm = (int)fabsf(output);
  if (pwm > 0 && pwm < floorPwm)
    pwm = floorPwm;
  if (pwm > maxPwm)
    pwm = maxPwm;
  return pwm;
}

// -----------------------------------------------------------------------------
// R-axis (bed) kinematics
// -----------------------------------------------------------------------------
static inline long bedDegToMotorCounts(double bedAngleDeg, double bedDiaMm,
                                       double motorPulleyDiaMm,
                                       double countsPerMotorRev) {
  double motorRevs = (bedAngleDeg / 360.0) * (bedDiaMm / motorPulleyDiaMm);
  return (long)lround(motorRevs * countsPerMotorRev);
}

// Advances the continuous bed angle toward the polar angle of (x, y).
// Inside minRadiusMm the polar angle is undefined (atan2(0,0) == 0 would snap
// the bed back to 0 deg, up to a 180 deg spin) so the previous angle is held.
// Returns true if the angle was updated, false if it was held.
static inline bool advanceBedAngle(float x, float y, float minRadiusMm,
                                   float &lastRawDeg, float &accumulatedDeg) {
  float r = sqrtf(x * x + y * y);
  if (!(r >= minRadiusMm))
    return false;

  float rawDeg = atan2f(y, x) * 180.0f / (float)M_PI;
  if (rawDeg < 0.0f)
    rawDeg += 360.0f;

  float delta = rawDeg - lastRawDeg;
  while (delta > 180.0f)
    delta -= 360.0f;
  while (delta < -180.0f)
    delta += 360.0f;

  accumulatedDeg += delta;
  lastRawDeg = rawDeg;
  return true;
}

// =============================================================================
// Coordinated R-Theta motion planner helpers (STATE_MOTION_TRACK)
//
// A straight Cartesian line is executed as ONE time-parameterised trajectory:
// every control tick evaluates the arc length s(t), forms the Cartesian point
// P(s) = P0 + (s/L)(P1-P0), and runs inverse kinematics on that point to get
// the R (bed) and Theta (swing-arm stepper) targets for that same instant.
// Interpolation is therefore done in Cartesian space and both axes share one
// progress parameter. Checked off-target by tests/test_theta_kinematics.cpp.
// =============================================================================

// -----------------------------------------------------------------------------
// Swing-arm kinematics
//
// The pen sits at the end of an arm of length L whose pivot is L from the bed
// centre, so at arm angle alpha = 0 the pen is exactly over the centre.
// Swinging the arm moves the pen on a circle THROUGH the centre (centred on
// the pivot), not along a fixed ray:
//
//   signed radius   r(alpha)   = 2 L sin(alpha / 2)
//   pen direction   phi(alpha) = phi0 + alpha / 2        (machine frame)
//
// The second line is the sideways displacement the old firmware ignored: as
// the arm swings out to alpha the pen's polar direction turns by alpha/2
// (30 deg at alpha = 60 deg, r = L). To put bed point (rho, theta) under the
// pen the bed therefore has to turn to
//
//   bed = theta - k * alpha / 2,     alpha = 2 asin(rho / 2L)
//
// k (+1 or -1) is the handedness of the arm swing relative to positive bed
// rotation; it is a property of the assembled machine. k = 0 reproduces the
// old uncorrected model exactly (bed = theta).
//
// Forward kinematics (inverse of the above, valid for either swing sign):
//   x = r(alpha) cos(bed + k alpha/2),  y = r(alpha) sin(bed + k alpha/2)
// -----------------------------------------------------------------------------
static inline float swingArmAngleDegForRadius(float radiusMm,
                                              float armLengthMm) {
  float q = radiusMm / (2.0f * armLengthMm);
  if (q > 1.0f)
    q = 1.0f;
  else if (q < -1.0f)
    q = -1.0f;
  return 2.0f * asinf(q) * 180.0f / (float)M_PI;
}

static inline float swingArmRadiusForAngle(float armDeg, float armLengthMm) {
  return 2.0f * armLengthMm * sinf(0.5f * armDeg * (float)M_PI / 180.0f);
}

// Bed-angle correction for the arm's sideways displacement (degrees).
static inline float swingArmBedOffsetDeg(float armDeg, float compSign) {
  return compSign * 0.5f * armDeg;
}

// Bed angle (deg) that puts the polar direction thetaDeg under the pen when
// the arm is at armDeg.
static inline float swingArmBedDeg(float thetaDeg, float armDeg,
                                   float compSign) {
  return thetaDeg - swingArmBedOffsetDeg(armDeg, compSign);
}

// Forward kinematics: commanded bed angle + arm angle -> bed-frame XY (mm).
static inline void swingArmForward(float bedDeg, float armDeg,
                                   float armLengthMm, float compSign, float &x,
                                   float &y) {
  float r = swingArmRadiusForAngle(armDeg, armLengthMm);
  float a = (bedDeg + swingArmBedOffsetDeg(armDeg, compSign)) * (float)M_PI /
            180.0f;
  x = r * cosf(a);
  y = r * sinf(a);
}


// Trapezoidal velocity profile along the line's arc length (mm, s).
struct MoveProfile {
  float length;   // mm
  float accel;    // mm/s^2
  float vPeak;    // mm/s actually reached
  float tAccel;   // s
  float tCruise;  // s
  float total;    // s
};

static inline MoveProfile planTrapezoid(float length, float vMax,
                                        float accel) {
  MoveProfile p;
  p.length = (length > 0.0f) ? length : 0.0f;
  if (!(vMax > 0.0f))
    vMax = 1.0f;
  if (!(accel > 0.0f))
    accel = 1.0f;
  p.accel = accel;
  float dAcc = vMax * vMax / (2.0f * accel);
  if (2.0f * dAcc >= p.length) {
    // Triangle: never reaches vMax.
    p.vPeak = sqrtf(p.length * accel);
    p.tAccel = p.vPeak / accel;
    p.tCruise = 0.0f;
  } else {
    p.vPeak = vMax;
    p.tAccel = vMax / accel;
    p.tCruise = (p.length - 2.0f * dAcc) / vMax;
  }
  p.total = 2.0f * p.tAccel + p.tCruise;
  return p;
}

// Arc length travelled at time t (clamped to [0, length]).
static inline float trapezoidDistance(const MoveProfile &p, float t) {
  if (t <= 0.0f)
    return 0.0f;
  if (t >= p.total)
    return p.length;
  if (t < p.tAccel)
    return 0.5f * p.accel * t * t;
  float dAcc = 0.5f * p.accel * p.tAccel * p.tAccel;
  if (t < p.tAccel + p.tCruise)
    return dAcc + p.vPeak * (t - p.tAccel);
  float td = p.total - t;
  return p.length - 0.5f * p.accel * td * td;
}

// Worst-case joint rates along a line, per mm of path. The bed-angle state is
// taken BY VALUE so planning never advances the live accumulator. The bed
// rate includes the swing-arm correction (bed = theta - k*alpha/2), i.e. it
// is the rate of the angle actually commanded to the R axis.
struct LineRates {
  float bedDegPerMm;
  float armDegPerMm;
  float minRadiusMm;
};

static inline LineRates scanLineRates(float x0, float y0, float dx, float dy,
                                      float lengthMm, float holdRadiusMm,
                                      float lastRawDeg, float accDeg,
                                      float armLengthMm, float compSign,
                                      float stepMm, int maxSamples) {
  LineRates out;
  out.bedDegPerMm = 0.0f;
  out.armDegPerMm = 0.0f;
  out.minRadiusMm = sqrtf(x0 * x0 + y0 * y0);
  if (!(lengthMm > 1e-6f))
    return out;
  int n = (int)ceilf(lengthMm / stepMm);
  if (n < 8)
    n = 8;
  if (n > maxSamples)
    n = maxSamples;
  float ds = lengthMm / (float)n;
  advanceBedAngle(x0, y0, holdRadiusMm, lastRawDeg, accDeg);
  float prevArm = swingArmAngleDegForRadius(out.minRadiusMm, armLengthMm);
  float prevBed = swingArmBedDeg(accDeg, prevArm, compSign);
  for (int k = 1; k <= n; k++) {
    float u = (float)k / (float)n;
    float x = x0 + u * dx;
    float y = y0 + u * dy;
    float r = sqrtf(x * x + y * y);
    if (r < out.minRadiusMm)
      out.minRadiusMm = r;
    advanceBedAngle(x, y, holdRadiusMm, lastRawDeg, accDeg);
    float arm = swingArmAngleDegForRadius(r, armLengthMm);
    float bed = swingArmBedDeg(accDeg, arm, compSign);
    float br = fabsf(bed - prevBed) / ds;
    float ar = fabsf(arm - prevArm) / ds;
    if (br > out.bedDegPerMm)
      out.bedDegPerMm = br;
    if (ar > out.armDegPerMm)
      out.armDegPerMm = ar;
    prevBed = bed;
    prevArm = arm;
  }
  return out;
}

// Path speed (mm/s) such that no joint exceeds its limit anywhere on the line.
static inline float limitLineSpeed(float feed, float minFeed,
                                   const LineRates &r, float bedMaxDegPerS,
                                   float armMaxDegPerS, float zFraction,
                                   float zMaxMmPerS) {
  float v = feed;
  if (r.bedDegPerMm > 1e-6f && bedMaxDegPerS / r.bedDegPerMm < v)
    v = bedMaxDegPerS / r.bedDegPerMm;
  if (r.armDegPerMm > 1e-6f && armMaxDegPerS / r.armDegPerMm < v)
    v = armMaxDegPerS / r.armDegPerMm;
  if (zFraction > 1e-6f && zMaxMmPerS / zFraction < v)
    v = zMaxMmPerS / zFraction;
  if (v < minFeed)
    v = minFeed;
  return v;
}
