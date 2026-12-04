// Host-side checks for the Theta stepper + swing-arm kinematics.
// Uses the SAME headers the firmware compiles (MotionMath.h, ThetaStepper.h).
// Not part of the Arduino build (the IDE only compiles the sketch root/src).
//
//   g++ -std=c++17 -O1 -Wall -o /tmp/tk tests/test_theta_kinematics.cpp && /tmp/tk
//
// Theta constants are READ from the firmware source (tests/firmware_constants.h)
// so this test always checks the configuration the machine actually runs.
#include "../MotionMath.h"
#include "../ThetaStepper.h"
#include "firmware_constants.h"

#include <cstdio>
#include <cstdlib>
#include <vector>

static const float STEPS_PER_OUTPUT_REV = fwConst("THETA_MOTOR_STEPS_PER_OUTPUT_REV");
static const float GEAR = fwConst("THETA_EXTERNAL_GEAR_RATIO");
static const float CAL = fwConst("THETA_CALIBRATION_FACTOR");
static const float STEPS_PER_DEG = STEPS_PER_OUTPUT_REV * GEAR * CAL / 360.0f;
static const float L = fwConst("SWING_ARM_LENGTH_MM");
static const float K = fwConst("SWING_ARM_BED_COMP_SIGN");
static const float ARM_MIN = fwConst("THETA_ARM_MIN_DEG");
static const float ARM_MAX = fwConst("THETA_ARM_MAX_DEG");
static const float R_COUNTS_PER_BED_DEG = 4096.0f / 360.0f; // 19/19 pulley

static int failures = 0;
#define CHECK(cond, ...)                                                       \
  do {                                                                         \
    if (!(cond)) {                                                             \
      failures++;                                                              \
      printf("  FAIL %s:%d: ", __FILE__, __LINE__);                            \
      printf(__VA_ARGS__);                                                     \
      printf("\n");                                                            \
    }                                                                          \
  } while (0)

static long armDegToSteps(float d) { return lroundf(d * STEPS_PER_DEG); }
static float stepsToArmDeg(long s) { return (float)s / STEPS_PER_DEG; }

// ---------------------------------------------------------------------------
static void testHalfStepSequence() {
  printf("[1] half-step sequence\n");
  int coilUse[4] = {0, 0, 0, 0};
  for (int i = 0; i < 8; i++) {
    uint8_t a = THETA_HALFSTEP_SEQ[i], b = THETA_HALFSTEP_SEQ[(i + 1) & 7];
    int bits = __builtin_popcount(a);
    CHECK(bits == ((i % 2) ? 2 : 1), "state %d has %d coils", i, bits);
    CHECK(__builtin_popcount(a ^ b) == 1, "state %d->%d changes %d coils", i,
          (i + 1) & 7, __builtin_popcount(a ^ b));
    CHECK((a & b) != 0, "state %d and %d share no coil", i, (i + 1) & 7);
    for (int c = 0; c < 4; c++)
      coilUse[c] += (a >> c) & 1;
  }
  for (int c = 0; c < 4; c++)
    CHECK(coilUse[c] == 3, "coil IN%d energised in %d states", c + 1, coilUse[c]);
  // Forward 8 then reverse 8 returns to the same phase; +1 then -1 cancel.
  uint8_t ph = 3;
  for (int i = 0; i < 8; i++)
    ph = thetaNextPhase(ph, +1);
  CHECK(ph == 3, "8 forward half-steps -> phase %u", ph);
  ph = thetaNextPhase(thetaNextPhase(5, +1), -1);
  CHECK(ph == 5, "+1/-1 -> phase %u", ph);
  ph = thetaNextPhase(0, -1);
  CHECK(ph == 7, "reverse from 0 -> %u", ph);
}

// ---------------------------------------------------------------------------
static void testGearAndConversion() {
  printf("[2] gear ratio / step-angle conversion\n");
  float perRev = STEPS_PER_OUTPUT_REV * GEAR * CAL;
  printf("    steps/arm rev = %.4f, steps/deg = %.5f, deg/step = %.5f\n", perRev,
         STEPS_PER_DEG, 1.0f / STEPS_PER_DEG);
  CHECK(fabsf(perRev - 4075.7728f * GEAR * CAL) < 0.01f, "steps/arm rev %.4f", perRev);
  CHECK(fabsf(STEPS_PER_OUTPUT_REV - 64.0f * (32.0f / 9) * (22.0f / 11) *
                                        (26.0f / 9) * (31.0f / 10)) < 0.01f,
        "gearbox constant does not match 64 x 63.684");
  long want90 = lroundf(perRev / 4.0f);
  CHECK(armDegToSteps(90.0f) == want90, "90 deg -> %ld (want %ld)", armDegToSteps(90.0f), want90);
  CHECK(armDegToSteps(-90.0f) == -want90, "-90 deg -> %ld", armDegToSteps(-90.0f));
  // Round trip of any step count is within half a step.
  for (long s = -1400; s <= 1400; s += 7)
    CHECK(armDegToSteps(stepsToArmDeg(s)) == s, "round trip %ld", s);
  // Absolute conversion: summing many small moves never drifts.
  float acc = 0.0f;
  long lastSteps = 0, sumDelta = 0;
  for (int i = 0; i < 10000; i++) {
    acc += 0.0123f;
    long s = armDegToSteps(acc);
    sumDelta += s - lastSteps;
    lastSteps = s;
  }
  CHECK(sumDelta == armDegToSteps(acc), "drift: %ld vs %ld", sumDelta,
        armDegToSteps(acc));
}

// ---------------------------------------------------------------------------
static void testTravelLimits() {
  printf("[3] travel limits\n");
  float armAtMax = swingArmAngleDegForRadius(200.0f, L);
  CHECK(fabsf(armAtMax - 60.0f) < 1e-3f, "arm at r=200 is %.4f", armAtMax);
  CHECK(armDegToSteps(armAtMax) == armDegToSteps(ARM_MAX),
        "max-radius steps %ld != limit %ld", armDegToSteps(armAtMax),
        armDegToSteps(ARM_MAX));
  printf("    limits %.0f..%.0f deg = %ld..%ld steps\n", ARM_MIN, ARM_MAX,
         armDegToSteps(ARM_MIN), armDegToSteps(ARM_MAX));
  CHECK(fabsf(swingArmRadiusForAngle(60.0f, L) - 200.0f) < 1e-3f, "reach");
  CHECK(swingArmAngleDegForRadius(-200.0f, L) < -59.99f, "backward swing sign");
  CHECK(swingArmAngleDegForRadius(1000.0f, L) <= 180.0f, "asin clamp");
}

// ---------------------------------------------------------------------------
// IK as the firmware does it (fresh accumulator per point; points far from
// the hold radius).
static void ik(float x, float y, float compSign, float &bedDeg, float &armDeg) {
  float last = 0.0f, acc = 0.0f;
  advanceBedAngle(x, y, 0.01f, last, acc);
  armDeg = swingArmAngleDegForRadius(sqrtf(x * x + y * y), L);
  bedDeg = swingArmBedDeg(acc, armDeg, compSign);
}

static void testIkFkPoints() {
  printf("[4] IK -> FK round trip at reference points\n");
  struct P { float x, y; const char *name; } pts[] = {
      {0, 0, "centre"},      {100, 0, "+X"},     {-100, 0, "-X"},
      {0, 100, "+Y"},        {0, -100, "-Y"},    {200, 0, "max +X"},
      {0, -200, "max -Y"},   {141.4f, 141.4f, "max diag"},
      {-37.5f, 81.2f, "random"}};
  for (auto &p : pts) {
    float bed, arm, x, y;
    ik(p.x, p.y, K, bed, arm);
    swingArmForward(bed, arm, L, K, x, y);
    float err = hypotf(x - p.x, y - p.y);
    printf("    %-9s (%7.2f,%7.2f): arm %7.3f deg, bed %8.3f deg, FK err "
           "%.4f mm\n",
           p.name, p.x, p.y, arm, bed, err);
    CHECK(err < 0.02f, "%s FK error %.4f mm", p.name, err);
  }
  // The correction itself: at r = L the bed offset must be exactly 30 deg.
  float bed, arm;
  ik(200, 0, K, bed, arm);
  CHECK(fabsf(bed - (-30.0f)) < 1e-3f, "bed at (200,0) = %.4f, want -30", bed);
}

// Executes a straight line the way STATE_MOTION_TRACK does (continuous bed
// accumulator, centre hold), quantises R to encoder counts and Theta to
// steps, then maps the result back through the TRUE machine geometry (k=+1).
// Returns the worst distance (mm) from the ideal straight segment.
static float lineError(float x0, float y0, float x1, float y1, float modelK) {
  float last = 0.0f, acc = 0.0f;
  // Seed the accumulator at the start direction (as the previous line would).
  advanceBedAngle(x0, y0, 0.5f, last, acc);
  float worst = 0.0f;
  const int N = 2000;
  for (int i = 0; i <= N; i++) {
    float u = (float)i / N;
    float x = x0 + u * (x1 - x0), y = y0 + u * (y1 - y0);
    advanceBedAngle(x, y, 0.5f, last, acc);
    float r = sqrtf(x * x + y * y);
    float arm = swingArmAngleDegForRadius(r, L);
    float bed = swingArmBedDeg(acc, arm, modelK);
    // quantise exactly like the firmware outputs
    float bedQ = lroundf(bed * R_COUNTS_PER_BED_DEG) / R_COUNTS_PER_BED_DEG;
    float armQ = stepsToArmDeg(armDegToSteps(arm));
    float fx, fy;
    swingArmForward(bedQ, armQ, L, /*true machine*/ K, fx, fy);
    // distance to the ideal segment
    float dx = x1 - x0, dy = y1 - y0, len2 = dx * dx + dy * dy;
    float t = len2 > 0 ? ((fx - x0) * dx + (fy - y0) * dy) / len2 : 0.0f;
    if (t < 0) t = 0;
    if (t > 1) t = 1;
    float d = hypotf(fx - (x0 + t * dx), fy - (y0 + t * dy));
    if (d > worst)
      worst = d;
  }
  return worst;
}

static void testStraightLines() {
  printf("[5] straight lines through IK+quantisation+FK (true machine k=+1)\n");
  struct Ln { float x0, y0, x1, y1; const char *name; } lines[] = {
      {-150, 50, 150, 50, "horizontal y=50"},
      {-150, -80, 150, -80, "horizontal y=-80"},
      {60, -150, 60, 150, "vertical x=60"},
      {-90, -150, -90, 150, "vertical x=-90"},
      {-120, -100, 120, 100, "diagonal"},
      {100, -120, -110, 90, "anti-diagonal"},
      {20, 0, 190, 0, "radial +X"},
      {150, 120, 40, 30, "inward"},
  };
  for (auto &l : lines) {
    float eNew = lineError(l.x0, l.y0, l.x1, l.y1, K);
    float eOld = lineError(l.x0, l.y0, l.x1, l.y1, 0.0f);
    printf("    %-17s max deviation: corrected %.3f mm | old model %.2f mm\n",
           l.name, eNew, eOld);
    // Quantisation floor: 1 encoder count = 0.088 deg of bed (0.31 mm at
    // 200 mm), half a Theta step = 0.022 deg of arm.
    CHECK(eNew < 0.4f, "%s deviation %.3f mm", l.name, eNew);
  }
}

static void testScanRatesIncludeCorrection() {
  printf("[6] line-rate scan uses the corrected bed angle\n");
  // Radial line: bed angle constant in the old model, but the corrected bed
  // angle changes by alpha/2 along it, so the bed rate must be non-zero.
  LineRates rOld = scanLineRates(20, 0, 170, 0, 170, 0.5f, 0, 0, L, 0.0f, 0.25f, 800);
  LineRates rNew = scanLineRates(20, 0, 170, 0, 170, 0.5f, 0, 0, L, K, 0.25f, 800);
  printf("    radial line bed rate: old %.4f, corrected %.4f deg/mm; arm %.4f "
         "deg/mm\n",
         rOld.bedDegPerMm, rNew.bedDegPerMm, rNew.armDegPerMm);
  CHECK(rOld.bedDegPerMm < 1e-4f, "old model radial bed rate %.5f", rOld.bedDegPerMm);
  // d(asin(r/2L))/dr at r=190: 1/sqrt(4L^2-r^2) rad/mm
  float expect = (180.0f / (float)M_PI) / sqrtf(4 * L * L - 190.0f * 190.0f);
  CHECK(fabsf(rNew.bedDegPerMm - expect) < 0.02f * expect, "bed rate %.5f vs %.5f",
        rNew.bedDegPerMm, expect);
  // Arm rate = d(2 asin(r/2L))/dr, worst at the outer end.
  CHECK(fabsf(rNew.armDegPerMm - 2 * expect) < 0.02f * 2 * expect, "arm rate");
}

// ---------------------------------------------------------------------------
// Step generator simulation with a 200 us tick (THETA_TIMER_PERIOD_US).
static ThetaGenConfig cfg(bool limits) {
  ThetaGenConfig c;
  c.maxSpeed = 600.0f;
  c.accel = 1500.0f;
  c.startSpeed = 200.0f;
  c.minPos = (int32_t)armDegToSteps(ARM_MIN);
  c.maxPos = (int32_t)armDegToSteps(ARM_MAX);
  c.limitsActive = limits;
  c.trackHorizonUs = 20000;
  return c;
}

struct SimResult {
  std::vector<uint32_t> stepTimes;
  std::vector<int> dirs;
  uint32_t endUs;
  bool reached;
};

static SimResult simulateMove(ThetaGen &g, const ThetaGenConfig &c, int32_t target,
                              uint32_t startUs, uint32_t maxUs) {
  SimResult r;
  g.mode = THETA_GEN_MOVE;
  g.target = target;
  uint32_t t = startUs;
  r.reached = false;
  for (; t < startUs + maxUs; t += 200) {
    int8_t s = thetaGenTick(g, c, t, 100);
    if (s) {
      r.stepTimes.push_back(t);
      r.dirs.push_back(s);
    }
    if (g.pos == g.target && g.dir == 0) {
      r.reached = true;
      break;
    }
  }
  r.endUs = t;
  return r;
}

static void testStepGenMove() {
  printf("[7] step generator: trapezoidal MOVE, both directions\n");
  // Range tests use step counts beyond the arm's soft limits, so they run
  // with limits off; the limit behaviour itself is checked separately below.
  ThetaGenConfig c = cfg(false);
  ThetaGenConfig cl = cfg(true);
  ThetaGen g;
  thetaGenInit(g);
  SimResult f = simulateMove(g, c, 1000, 1000000, 20000000);
  CHECK(f.reached && g.pos == 1000, "forward move ended at %d", g.pos);
  CHECK(f.stepTimes.size() == 1000, "forward steps %zu", f.stepTimes.size());
  float vmax = 0;
  for (size_t i = 1; i < f.stepTimes.size(); i++) {
    float v = 1e6f / (float)(f.stepTimes[i] - f.stepTimes[i - 1]);
    if (v > vmax) vmax = v;
    CHECK(f.dirs[i] == 1, "direction flip mid forward move");
  }
  // 200 us tick quantisation: intervals are multiples of 200 us, so the
  // peak measured rate may land on 1e6/1600 = 625 (interval 1667 -> 1600).
  printf("    forward 0->1000: %.3f s, peak rate %.0f steps/s\n",
         (f.endUs - 1000000) / 1e6f, vmax);
  CHECK(vmax <= 630.0f, "peak rate %.0f exceeds max speed", vmax);
  float tIdeal = 1000.0f / 600.0f + 600.0f / 1500.0f;
  CHECK((f.endUs - 1000000) / 1e6f < tIdeal * 1.25f, "move too slow");

  SimResult b = simulateMove(g, c, -500, f.endUs + 1000, 20000000);
  CHECK(b.reached && g.pos == -500, "reverse move ended at %d", g.pos);
  CHECK(b.stepTimes.size() == 1500, "reverse steps %zu", b.stepTimes.size());
  for (int d : b.dirs)
    CHECK(d == -1, "forward step during reverse move");
  printf("    reverse 1000->-500 ok\n");

  // Soft limits: a target beyond the limit stops exactly at the limit.
  SimResult l = simulateMove(g, cl, 5000, b.endUs + 1000, 20000000);
  CHECK(l.reached && g.pos == cl.maxPos, "limit stop at %d (limit %d)", g.pos, cl.maxPos);
  printf("    target 5000 clamped to soft limit %d\n", g.pos);

  // Retarget behind while at speed: no overshoot past the new target.
  thetaGenInit(g);
  g.mode = THETA_GEN_MOVE;
  g.target = 1000;
  uint32_t t = 0;
  int32_t maxPos = 0;
  for (; t < 400000; t += 200)
    thetaGenTick(g, c, t, 100);
  int32_t at = g.pos;
  g.target = at - 50;
  for (; t < 3000000; t += 200) {
    thetaGenTick(g, c, t, 100);
    if (g.pos > maxPos) maxPos = g.pos;
  }
  CHECK(g.pos == at - 50, "retarget ended at %d want %d", g.pos, at - 50);
  CHECK(maxPos <= at, "overshoot to %d past %d", maxPos, at);
  printf("    retarget behind at speed: no overshoot\n");

  // Unreferenced (limits off) may cross the soft-limit range.
  ThetaGenConfig cu = cfg(false);
  thetaGenInit(g);
  SimResult u = simulateMove(g, cu, 2000, 0, 20000000);
  CHECK(u.reached && g.pos == 2000, "unreferenced move ended at %d", g.pos);
}

static void testStepGenTrack() {
  printf("[8] step generator: TRACK follows a moving target\n");
  ThetaGenConfig c = cfg(false); // 1200-step ramp exceeds the +/-679 limits
  ThetaGen g;
  thetaGenInit(g);
  g.mode = THETA_GEN_TRACK;
  // Target: smooth ramp 0 -> 1200 steps with trapezoidal velocity
  // (planner-like: 480 steps/s peak, 650 steps/s^2), updated every 2.5 ms
  // by the "loop" with position + velocity, like STATE_MOTION_TRACK.
  MoveProfile p = planTrapezoid(1200.0f, 480.0f, 650.0f);
  float worstLag = 0;
  uint32_t loopNext = 0;
  for (uint32_t t = 0; t < (uint32_t)((p.total + 1.0f) * 1e6f); t += 200) {
    if (t >= loopNext) {
      float ts = t * 1e-6f;
      float pos = trapezoidDistance(p, ts);
      float vel = (trapezoidDistance(p, ts + 0.01f) - pos) / 0.01f;
      if (ts >= p.total) vel = 0;
      g.trackBase = pos;
      g.trackVel = vel;
      g.trackBaseUs = t;
      loopNext = t + 2500;
    }
    thetaGenTick(g, c, t, 100);
    float ideal = trapezoidDistance(p, t * 1e-6f);
    float lag = fabsf(ideal - g.pos);
    if (lag > worstLag) worstLag = lag;
  }
  printf("    planned %.2f s, worst |ideal - pos| = %.2f steps (%.3f deg), "
         "rate-limited ticks %u\n",
         p.total, worstLag, worstLag / STEPS_PER_DEG, g.rateLimited);
  CHECK(g.pos == 1200, "track ended at %d", g.pos);
  CHECK(worstLag <= 2.5f, "tracking lag %.2f steps", worstLag);
}

int main() {
  testHalfStepSequence();
  testGearAndConversion();
  testTravelLimits();
  testIkFkPoints();
  testStraightLines();
  testScanRatesIncludeCorrection();
  testStepGenMove();
  testStepGenTrack();
  if (failures) {
    printf("\n%d CHECK(S) FAILED\n", failures);
    return 1;
  }
  printf("\nALL CHECKS PASSED\n");
  return 0;
}
