// ThetaStepper.h — hardware-free step generator for the Theta swing arm
// (28BYJ-48 unipolar stepper driven through a ULN2003A, half-step mode).
//
// No Arduino/GPIO dependency: the firmware calls thetaGenTick() from a
// periodic esp_timer callback and writes THETA_HALFSTEP_SEQ[phase] to the four
// ULN2003A inputs; tests/test_theta_kinematics.cpp drives the same function
// with a simulated clock.
//
// Position is an absolute signed step count in ARM direction (0 = arm angle
// zero = pen over the bed centre once referenced). Motor/gear direction is
// applied only when the phase index is advanced, never to the position.
#pragma once

#include <math.h>
#include <stdint.h>

// ULN2003A input patterns, bit0 = IN1 ... bit3 = IN4 (28BYJ-48 coils
// A-B-C-D = blue-pink-yellow-orange on the standard ULN2003 board).
// Half-step: one coil, two adjacent coils, one coil, ... Consecutive entries
// (cyclically) differ in exactly one coil.
static const uint8_t THETA_HALFSTEP_SEQ[8] = {
    0x1, // IN1
    0x3, // IN1 + IN2
    0x2, // IN2
    0x6, // IN2 + IN3
    0x4, // IN3
    0xC, // IN3 + IN4
    0x8, // IN4
    0x9, // IN4 + IN1
};

// Next phase index for one half-step in direction dir (+1 / -1).
static inline uint8_t thetaNextPhase(uint8_t phase, int dir) {
  return (uint8_t)((phase + (dir > 0 ? 1 : 7)) & 7);
}

enum ThetaGenMode : uint8_t {
  THETA_GEN_IDLE = 0,  // no stepping
  THETA_GEN_MOVE = 1,  // point-to-point, trapezoidal speed ramp
  THETA_GEN_TRACK = 2, // follow a moving target given as position + velocity
};

struct ThetaGenConfig {
  float maxSpeed;          // steps/s, hard cap in every mode
  float accel;             // steps/s^2
  float startSpeed;        // steps/s, speed a move may start/stop at
  int32_t minPos, maxPos;  // soft travel limits (steps)
  bool limitsActive;       // false while the axis is unreferenced
  uint32_t trackHorizonUs; // max feed-forward extrapolation in TRACK
};

struct ThetaGen {
  int32_t pos;  // current absolute position (steps)
  uint8_t mode; // ThetaGenMode
  // MOVE
  int32_t target;
  float speed; // |speed| for the next step interval (steps/s)
  int8_t dir;  // direction of motion, 0 = stopped
  // TRACK: target(t) = trackBase + trackVel * (t - trackBaseUs)
  float trackBase;
  float trackVel;
  uint32_t trackBaseUs;
  // timing / stats
  uint32_t lastStepUs;
  bool hasStepped;
  float lastRate;        // steps/s measured over the last step interval
  bool trackHeld;        // TRACK: current step was held by the speed limit
  uint32_t rateLimited;  // TRACK steps held back by the speed/accel limit
  uint32_t limitHits;    // steps refused by the soft limits
};

static inline void thetaGenInit(ThetaGen &g) {
  g.pos = 0;
  g.mode = THETA_GEN_IDLE;
  g.target = 0;
  g.speed = 0.0f;
  g.dir = 0;
  g.trackBase = 0.0f;
  g.trackVel = 0.0f;
  g.trackBaseUs = 0;
  g.lastStepUs = 0;
  g.hasStepped = false;
  g.lastRate = 0.0f;
  g.trackHeld = false;
  g.rateLimited = 0;
  g.limitHits = 0;
}

static inline int32_t thetaClampToLimits(const ThetaGenConfig &c, int32_t p) {
  if (!c.limitsActive)
    return p;
  if (p < c.minPos)
    return c.minPos;
  if (p > c.maxPos)
    return c.maxPos;
  return p;
}

// One scheduler tick. Returns the step taken (-1, 0, +1) and updates g.pos.
// slackUs absorbs the timer quantisation (half the tick period) so the
// effective top speed is not rounded down by a whole tick.
// Never blocks, never takes more than one step per call.
static inline int8_t thetaGenTick(ThetaGen &g, const ThetaGenConfig &c,
                                  uint32_t nowUs, uint32_t slackUs) {
  if (g.mode == THETA_GEN_IDLE)
    return 0;

  uint32_t sinceStep = nowUs - g.lastStepUs;
  int8_t step = 0;

  if (g.mode == THETA_GEN_TRACK) {
    // Signed difference: the control loop may stamp trackBaseUs a moment
    // AFTER this tick read its clock, which as an unsigned subtraction wraps
    // to ~4e9 and would extrapolate the target a full horizon ahead (a
    // spurious burst of steps). Treat a "negative" age as zero.
    int32_t ageUs = (int32_t)(nowUs - g.trackBaseUs);
    uint32_t dtUs = ageUs < 0 ? 0u : (uint32_t)ageUs;
    if (dtUs > c.trackHorizonUs)
      dtUs = c.trackHorizonUs;
    float want = g.trackBase + g.trackVel * (float)dtUs * 1e-6f;
    int32_t desired = (int32_t)lroundf(want);
    int32_t clamped = thetaClampToLimits(c, desired);
    if (clamped != desired && clamped == g.pos)
      g.limitHits++;
    desired = clamped;
    if (desired == g.pos)
      return 0;
    int8_t want_dir = (desired > g.pos) ? 1 : -1;
    // Speed allowed for this step: continuing in the same direction may
    // speed up by accel*dt (dv = a/v) from the current speed; anything else
    // (start, reversal, after a pause) is limited to the start speed.
    // g.speed is the COMMANDED speed: while the follower is held at its
    // limit it ramps from the allowed value, otherwise it follows the
    // measured rate. (Re-deriving it from measured intervals alone let the
    // 200 us tick rounding cancel every acceleration increment.)
    bool continuing = g.hasStepped && g.dir == want_dir &&
                      sinceStep < (uint32_t)(2.0e6f / c.startSpeed);
    float base = c.startSpeed;
    if (continuing && g.speed > c.startSpeed)
      base = g.speed;
    float allowed = continuing ? base + c.accel / base : c.startSpeed;
    if (allowed > c.maxSpeed)
      allowed = c.maxSpeed;
    uint32_t minInterval = (uint32_t)(1.0e6f / allowed);
    if (g.hasStepped && sinceStep + slackUs < minInterval) {
      g.rateLimited++;
      g.trackHeld = true;
      return 0;
    }
    step = want_dir;
    g.dir = want_dir;
    float measured =
        g.hasStepped ? 1.0e6f / (float)(sinceStep ? sinceStep : 1) : 0.0f;
    g.speed = g.trackHeld ? allowed : (measured < allowed ? measured : allowed);
    g.trackHeld = false;
  } else { // THETA_GEN_MOVE
    int32_t tgt = thetaClampToLimits(c, g.target);
    if (tgt != g.target) {
      g.target = tgt;
      g.limitHits++;
    }
    int32_t dist = tgt - g.pos;
    if (dist == 0) {
      g.dir = 0;
      g.speed = 0.0f;
      return 0;
    }
    int8_t want_dir = (dist > 0) ? 1 : -1;
    if (g.dir != want_dir) {
      // Start, or the target moved behind us: (re)start at the start speed.
      // No overshoot past a target or a soft limit is ever produced.
      g.dir = want_dir;
      g.speed = c.startSpeed;
    }
    uint32_t interval = (uint32_t)(1.0e6f / g.speed);
    if (g.hasStepped && sinceStep + slackUs < interval)
      return 0;
    step = want_dir;
    // Speed for the next interval: decelerate when the remaining distance
    // is within the stopping distance, otherwise accelerate (dv = a * dt).
    int32_t remaining = (dist > 0 ? dist : -dist) - 1;
    float stopDist = g.speed * g.speed / (2.0f * c.accel);
    if (remaining <= 0) {
      g.speed = c.startSpeed;
    } else if (stopDist >= (float)remaining) {
      g.speed -= c.accel / g.speed;
      if (g.speed < c.startSpeed)
        g.speed = c.startSpeed;
    } else {
      g.speed += c.accel / g.speed;
      if (g.speed > c.maxSpeed)
        g.speed = c.maxSpeed;
    }
  }

  // Final guard: never step outside the soft limits.
  int32_t next = g.pos + step;
  if (c.limitsActive && (next < c.minPos || next > c.maxPos)) {
    g.limitHits++;
    return 0;
  }
  g.lastRate = g.hasStepped ? 1.0e6f / (float)(sinceStep ? sinceStep : 1) : 0.0f;
  if (g.lastRate > c.maxSpeed)
    g.lastRate = c.maxSpeed;
  g.pos = next;
  g.lastStepUs = nowUs;
  g.hasStepped = true;
  return step;
}
