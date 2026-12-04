// Host simulation of the Polar 400 executing tests/square_100mm.txt.
//
//   g++ -std=c++17 -O2 -o /tmp/sq tests/square_sim.cpp && /tmp/sq
//
// What is REAL: MotionMath.h (IK, planner, line-rate scan, trapezoid),
// ThetaStepper.h (step generator, run on 200 us ticks), and every constant,
// which is read from mk9-as5600pid-implementation.ino by tests/firmware_constants.h.
// What is a COPY of firmware logic (kept line-for-line, see the .ino functions
// named in the comments): parseCartesianLine, countLinesInFile, planTrackedLine,
// the STATE_MOTION_TRACK tick incl. the sync clock, and the state transitions.
// What is a MODEL (an assumption, not measured): the R axis response and the
// control-loop period.  Nothing here has been run on hardware.
#include "../MotionMath.h"
#include "../ThetaStepper.h"
#include "firmware_constants.h"

#include <cstdio>
#include <cstring>
#include <string>
#include <vector>

// ---- firmware constants (read from the .ino) ----
static const float STEPS_REV = fwConst("THETA_MOTOR_STEPS_PER_OUTPUT_REV");
static const float GEAR = fwConst("THETA_EXTERNAL_GEAR_RATIO");
static const float CAL = fwConst("THETA_CALIBRATION_FACTOR");
static const float SPD = STEPS_REV * GEAR * CAL / 360.0f; // steps per arm deg
static const float L = fwConst("SWING_ARM_LENGTH_MM");
static const float KFW = fwConst("SWING_ARM_BED_COMP_SIGN");
static const float ARM_MIN = fwConst("THETA_ARM_MIN_DEG");
static const float ARM_MAX = fwConst("THETA_ARM_MAX_DEG");
static const float RMAX = fwConst("RADIAL_MAX_RADIUS_MM");
static const float TH_MAXSPD = fwConst("THETA_MAX_SPEED");
static const float TH_ACC = fwConst("THETA_ACCELERATION");
static const float TH_START = fwConst("THETA_START_SPEED");
static const float TH_FRAC = fwConst("THETA_TRACK_SPEED_FRACTION");
static const float TH_TRACK_MAX_DEG_S = TH_FRAC * TH_MAXSPD / SPD; // as .ino
static const uint32_t TH_HORIZON = (uint32_t)fwConst("THETA_TRACK_HORIZON_US");
static const uint32_t TH_TICK_US = (uint32_t)fwConst("THETA_TIMER_PERIOD_US");
static const float TH_LOOKAHEAD = fwConst("THETA_TRACK_LOOKAHEAD_S");
static const float FEED = fwConst("PLOT_FEED_MM_PER_S");
static const float PACC = fwConst("PLOT_ACCEL_MM_PER_S2");
static const float PMIN = fwConst("PLOT_MIN_FEED_MM_PER_S");
static const float R_TRACK_MAX = fwConst("R_TRACK_MAX_COUNTS_PER_S");
static const float Z_TRACK_MAX = fwConst("Z_TRACK_MAX_MM_PER_S");
static const float HOLD = fwConst("TRACK_CENTER_HOLD_RADIUS_MM");
static const float SCAN_STEP = fwConst("TRACK_SCAN_STEP_MM");
static const int SCAN_MAX = (int)fwConst("TRACK_SCAN_MAX_SAMPLES");
static const long R_SOFT = (long)fwConst("R_SYNC_SOFT_ERR_COUNTS");
static const long R_HARD = (long)fwConst("R_SYNC_HARD_ERR_COUNTS");
static const long T_SOFT = (long)fwConst("THETA_SYNC_SOFT_ERR_STEPS");
static const long T_HARD = (long)fwConst("THETA_SYNC_HARD_ERR_STEPS");
static const float STRETCH = fwConst("TRACK_MAX_TIME_STRETCH");
static const unsigned long MOTION_TIMEOUT = (unsigned long)fwConst("MOTION_TIMEOUT_MS");
static const unsigned long DWELL_MS = (unsigned long)fwConst("INTER_LINE_DWELL_MS");
static const long TOL = (long)fwConst("MOTION_TOLERANCE_COUNTS");
static const float DT_MAX = fwConst("PID_DT_MAX_S");
static const float PULLEY = fwConst("R_MOTOR_PULLEY_DIAMETER_MM");
static const float BEDDIA = fwConst("R_BED_DIAMETER_MM");
static const float R_CPR = fwConst("R_AS5600_COUNTS_PER_MOTOR_REV");
static const long R_ABORT = (long)fwConst("R_FOLLOW_ERROR_ABORT_COUNTS");

static long thetaArmDegToSteps(float d) { return (long)lroundf(d * SPD); }
static float thetaStepsToArmDeg(long s) { return (float)s / SPD; }
static float armForRadius(float r) { return swingArmAngleDegForRadius(r, L); }
static long bedToCounts(float bedDeg) {
  return bedDegToMotorCounts(bedDeg, BEDDIA, PULLEY, R_CPR);
}
static float countsToBedDeg(double c) {
  return (float)(c / R_CPR * 360.0 * (PULLEY / BEDDIA));
}

// ---- copy of parseCartesianLine() ----
static bool parseCartesianLine(std::string line, float &x, float &y, float &z, float &e) {
  while (!line.empty() && isspace((unsigned char)line.back())) line.pop_back();
  size_t b = 0; while (b < line.size() && isspace((unsigned char)line[b])) b++;
  line = line.substr(b);
  if (line.empty()) return false;
  for (auto &c : line) if (c == ',' || c == ';') c = ' ';
  float v1, v2, v3, v4, v5;
  int n = sscanf(line.c_str(), "%f %f %f %f %f", &v1, &v2, &v3, &v4, &v5);
  if (n == 5) { x = v1; y = v2; z = v3; e = v5; return true; }
  if (n == 4) { x = v1; y = v2; z = v3; e = v4; return true; }
  return false;
}

// ---- machine state (the firmware globals) ----
static float curX = 0, curY = 0, curZ = 0, curE = 0;
static float lastBed = 0, accBed = 0;
static bool g_quiet = false;
struct Trk {
  float x0, y0, z0, e0, x1, y1, z1, e1, dx, dy, dz, de, length;
  MoveProfile prof; LineRates rates; float vPlanned;
  bool preRotate; long thetaEndSteps; float armEndDeg, armStartDeg, r0;
} trk;

static bool polarTargetsFor(float x, float y, float z, float hold, float &lr,
                            float &acc, long &rC, float &arm) {
  float r = sqrtf(x * x + y * y);
  if (!std::isfinite(r) || !std::isfinite(z) || r > RMAX + 0.001f) return false;
  advanceBedAngle(x, y, hold, lr, acc);
  arm = armForRadius(r);
  rC = bedToCounts(swingArmBedDeg(acc, arm, KFW));
  return true;
}

// ---- copy of planTrackedLine() ----
static bool planTrackedLine(float tx, float ty, float tz, float te, int lineNo) {
  if (sqrtf(tx * tx + ty * ty) > RMAX) {
    printf("[PLAN] Target (%.2f, %.2f) outside reach (%.0f mm).\n", tx, ty, RMAX);
    return false;
  }
  trk.x0 = curX; trk.y0 = curY; trk.z0 = curZ; trk.e0 = curE;
  trk.x1 = tx; trk.y1 = ty; trk.z1 = tz; trk.e1 = te;
  trk.dx = tx - trk.x0; trk.dy = ty - trk.y0; trk.dz = tz - trk.z0; trk.de = te - trk.e0;
  trk.length = sqrtf(trk.dx * trk.dx + trk.dy * trk.dy + trk.dz * trk.dz);
  float lastRaw = lastBed, acc = accBed;
  bool pre = false;
  float r0 = sqrtf(trk.x0 * trk.x0 + trk.y0 * trk.y0);
  float lenXY = sqrtf(trk.dx * trk.dx + trk.dy * trk.dy);
  if (r0 < HOLD && lenXY > 1e-4f) {
    const float stepMm = 0.05f;
    for (float s = stepMm;; s += stepMm) {
      float u = (s >= lenXY) ? 1.0f : s / lenXY;
      float px = trk.x0 + u * trk.dx, py = trk.y0 + u * trk.dy;
      if (sqrtf(px * px + py * py) >= HOLD) {
        advanceBedAngle(px, py, HOLD, lastRaw, acc);
        pre = fabsf(acc - accBed) > 0.01f;
        break;
      }
      if (u >= 1.0f) break;
    }
  }
  trk.rates = scanLineRates(trk.x0, trk.y0, trk.dx, trk.dy, trk.length, HOLD,
                            lastRaw, acc, L, KFW, SCAN_STEP, SCAN_MAX);
  const float cpd = (BEDDIA / PULLEY) * R_CPR / 360.0f;
  float bedMax = R_TRACK_MAX / cpd;
  float zFrac = trk.length > 1e-6f ? fabsf(trk.dz) / trk.length : 0.0f;
  trk.vPlanned = limitLineSpeed(FEED, PMIN, trk.rates, bedMax, TH_TRACK_MAX_DEG_S, zFrac, Z_TRACK_MAX);
  trk.prof = planTrapezoid(trk.length, trk.vPlanned, PACC);
  long rEnd = 0; float la = lastRaw, aa = acc, armEnd = 0;
  polarTargetsFor(tx, ty, tz, HOLD, la, aa, rEnd, armEnd);
  trk.armStartDeg = armForRadius(r0);
  if (armEnd > ARM_MAX + 1e-3f || trk.armStartDeg > ARM_MAX + 1e-3f) {
    printf("[PLAN] Line needs arm %.2f deg > limit %.2f deg.\n",
           armEnd > trk.armStartDeg ? armEnd : trk.armStartDeg, ARM_MAX);
    return false;
  }
  trk.armEndDeg = armEnd; trk.thetaEndSteps = thetaArmDegToSteps(armEnd);
  trk.r0 = r0;
  if (pre) { lastBed = lastRaw; accBed = acc; }
  trk.preRotate = pre;
  bool floorBound = trk.vPlanned <= PMIN + 1e-6f &&
      (trk.rates.bedDegPerMm * trk.vPlanned > bedMax ||
       trk.rates.armDegPerMm * trk.vPlanned > TH_TRACK_MAX_DEG_S);
  if (!g_quiet) printf("[PLAN] line %d: (%.2f,%.2f)->(%.2f,%.2f) L=%.2fmm v=%.2fmm/s T=%.2fs "
         "bed=%.2fdeg/mm arm=%.3fdeg/mm rmin=%.2fmm | Theta %.2fmm %.3fdeg -> "
         "%.2fmm %.3fdeg (%ld steps)%s%s\n",
         lineNo, trk.x0, trk.y0, tx, ty, trk.length, trk.vPlanned, trk.prof.total,
         trk.rates.bedDegPerMm, trk.rates.armDegPerMm, trk.rates.minRadiusMm, r0,
         trk.armStartDeg, sqrtf(tx * tx + ty * ty), armEnd, trk.thetaEndSteps,
         pre ? " [pre-rotate]" : "", floorBound ? " [WARN passes near centre: axes may lag]" : "");
  return true;
}

static float syncScale(long lag, long soft, long hard) {
  if (lag <= soft) return 1.0f;
  if (lag >= hard) return 0.0f;
  return 1.0f - (float)(lag - soft) / (float)(hard - soft);
}
static float trackThetaStepsAt(float t) {
  if (t > trk.prof.total) t = trk.prof.total;
  float s = trapezoidDistance(trk.prof, t);
  float u = trk.length > 1e-6f ? s / trk.length : 1.0f;
  float px = trk.x0 + u * trk.dx, py = trk.y0 + u * trk.dy;
  return armForRadius(sqrtf(px * px + py * py)) * SPD;
}

// ---- simulation ----
struct Sample { double t; double bedDeg, armDeg; };   // as the machine really is
struct SideResult {
  int line; float length, vPlanned, planT; double tookS;
  long endR, endTheta; float armEndDeg;
  long pkErrR, pkLag; unsigned long rateLim, syncSlow; float minK;
  double maxTargetStep;   // largest |change| of the commanded Theta target per loop pass (steps)
  double maxFracLag;      // largest |fractional target - actual position| (steps)
  bool exactEnd, aborted; char abortWhy[96];
  long cornerR, cornerTheta;
  double endTimeS;       // simulation time when the line settled
};
struct Run {
  std::vector<SideResult> sides;
  std::vector<Sample> samples;
  bool printAborted = false; int linesExecuted = 0, totalLines = 0, readPasses = 0;
  double totalS = 0;
};

static Run simulate(const std::vector<std::string> &file, double loopUs,
                    double rTau, double rMaxRate, bool verbose, bool firstLineNoop) {
  Run run;
  curX = curY = curZ = curE = 0; lastBed = accBed = 0;
  // copy of countLinesInFile(): '\n' count, +1 if size>0 && peek()!='\n'
  // (peek() at EOF returns -1, so a trailing newline still adds one)
  int nl = 0; for (auto &l : file) { (void)l; nl++; }
  int totalLines = nl + 1;
  run.totalLines = totalLines;

  ThetaGenConfig cfg{TH_MAXSPD, TH_ACC, TH_START, (int32_t)thetaArmDegToSteps(ARM_MIN),
                     (int32_t)thetaArmDegToSteps(ARM_MAX), true, TH_HORIZON};
  ThetaGen g; thetaGenInit(g);          // THETA ZERO: pos = 0, referenced
  double enc = 0;                        // R encoder counts (physical, continuous)
  long sp0 = 0, sp2 = 0;                 // setpoint[0], setpoint[2]
  int myconut = 0;
  enum { DWELL, READ, TRACK, SETTLE, DONE, ABORT } st = DWELL;
  double now = 0; const double TICK = TH_TICK_US;
  double nextLoop = 0, dwellUntil = DWELL_MS * 1000.0;
  double trkStartUs = 0, lastUs = 0, tTraj = 0, lineStartUs = 0, settleStartUs = 0;
  SideResult cur{};
  float lastThetaSteps = 0;
  bool haveLast = false;

  for (; now < 600e6 && st != DONE && st != ABORT; now += TICK) {
    // R axis model: first-order lag + rate cap, motor released inside +/-TOL
    double err = (double)sp0 - enc;
    if (fabs(err) > TOL) {
      double v = err / rTau; if (v > rMaxRate) v = rMaxRate; if (v < -rMaxRate) v = -rMaxRate;
      enc += v * TICK * 1e-6;
    }
    // Theta step generator on its own timer
    thetaGenTick(g, cfg, (uint32_t)now, (uint32_t)(TICK / 2));

    if (now >= nextLoop) {
      nextLoop += loopUs;
      long encL = lround(enc);
      uint32_t nowU = (uint32_t)now;
      switch (st) {
      case DWELL:
        if (now >= dwellUntil) st = (myconut >= totalLines) ? DONE : READ;
        break;
      case READ: {
        run.readPasses++;
        std::string line = myconut < (int)file.size() ? file[myconut] : "";
        float tx = 0, ty = 0, tz = 0, te = 0;
        if (!parseCartesianLine(line, tx, ty, tz, te)) {
          myconut++; dwellUntil = now + DWELL_MS * 1000.0; st = DWELL;
          if (verbose) printf("[READ] line %d unparsable/empty -> skipped\n", myconut);
          break;
        }
        myconut++;
        if (!planTrackedLine(tx, ty, tz, te, myconut)) { run.printAborted = true; st = ABORT; break; }
        // startTrackedLine()
        long rC = sp0; float armDeg = thetaStepsToArmDeg(g.pos);
        polarTargetsFor(trk.x0, trk.y0, trk.z0, HOLD, lastBed, accBed, rC, armDeg);
        long thetaStart = thetaArmDegToSteps(armDeg);
        sp0 = rC; sp2 = thetaStart;
        g.mode = THETA_GEN_TRACK; g.dir = 0;
        g.trackBase = (float)thetaStart; g.trackVel = 0; g.trackBaseUs = nowU;
        trkStartUs = now; lastUs = now; tTraj = 0; lineStartUs = now;
        cur = SideResult{}; cur.line = myconut; cur.length = trk.length;
        cur.vPlanned = trk.vPlanned; cur.planT = trk.prof.total; cur.minK = 1.0f;
        cur.armEndDeg = trk.armEndDeg; haveLast = false;
        st = TRACK;
        break;
      }
      case TRACK: {
        double wallDt = (now - lastUs) * 1e-6; lastUs = now;
        if (wallDt > DT_MAX) wallDt = DT_MAX;
        long lagTheta = labs(sp2 - (long)g.pos);
        if (lagTheta > cur.pkLag) cur.pkLag = lagTheta;
        long lagR = labs(sp0 - encL);
        float kR = syncScale(lagR, R_SOFT, R_HARD), kT = syncScale(lagTheta, T_SOFT, T_HARD);
        float k = kR < kT ? kR : kT;
        if (k < 1.0f) cur.syncSlow++;
        if (k < cur.minK) cur.minK = k;
        tTraj += wallDt * k;
        double maxLineMs = trk.prof.total * 1000.0 * STRETCH + MOTION_TIMEOUT;
        if ((now - trkStartUs) / 1000.0 > maxLineMs) {
          snprintf(cur.abortWhy, sizeof cur.abortWhy, "line stalled"); cur.aborted = true;
          run.sides.push_back(cur); st = ABORT; break;
        }
        float t = (float)tTraj; bool lineEnd = t >= trk.prof.total;
        if (lineEnd) t = trk.prof.total;
        float s = trapezoidDistance(trk.prof, t);
        float u = trk.length > 1e-6f ? s / trk.length : 1.0f;
        if (lineEnd) u = 1.0f;
        float px = trk.x0 + u * trk.dx, py = trk.y0 + u * trk.dy, pz = trk.z0 + u * trk.dz;
        long rC = 0; float armDeg = 0;
        if (!polarTargetsFor(px, py, pz, HOLD, lastBed, accBed, rC, armDeg)) {
          snprintf(cur.abortWhy, sizeof cur.abortWhy, "polar IK failed mid-line");
          cur.aborted = true; run.sides.push_back(cur); st = ABORT; break;
        }
        float thetaSteps = armDeg * SPD, vel = 0;
        if (lineEnd) thetaSteps = (float)trk.thetaEndSteps;
        else {
          float tA = t + TH_LOOKAHEAD; if (tA > trk.prof.total) tA = trk.prof.total;
          if (tA - t > 1e-5f) vel = (trackThetaStepsAt(tA) - thetaSteps) / (tA - t) * k;
        }
        sp0 = rC; sp2 = (long)lroundf(thetaSteps);
        g.mode = THETA_GEN_TRACK; g.trackBase = thetaSteps; g.trackVel = vel; g.trackBaseUs = nowU;
        long errR = rC - encL;
        if (labs(errR) > cur.pkErrR) cur.pkErrR = labs(errR);
        if (haveLast) { double d = fabs(thetaSteps - lastThetaSteps); if (d > cur.maxTargetStep) cur.maxTargetStep = d; }
        lastThetaSteps = thetaSteps; haveLast = true;
        double fl = fabs(thetaSteps - g.pos); if (fl > cur.maxFracLag) cur.maxFracLag = fl;
        if (labs(errR) > R_ABORT) {
          snprintf(cur.abortWhy, sizeof cur.abortWhy, "R following error"); cur.aborted = true;
          run.sides.push_back(cur); st = ABORT; break;
        }
        if (lineEnd) { curX = trk.x1; curY = trk.y1; curZ = trk.z1; curE = trk.e1; settleStartUs = now; st = SETTLE; }
        break;
      }
      case SETTLE: {
        g.mode = THETA_GEN_TRACK; g.trackBase = (float)trk.thetaEndSteps; g.trackVel = 0; g.trackBaseUs = nowU;
        bool rOk = labs(sp0 - encL) <= TOL;
        bool thOk = (g.pos == trk.thetaEndSteps);
        if (rOk && thOk) {
          cur.tookS = (now - lineStartUs) * 1e-6; cur.endR = sp0; cur.endTheta = g.pos;
          cur.exactEnd = (g.pos == trk.thetaEndSteps);
          cur.cornerR = encL; cur.cornerTheta = g.pos; cur.endTimeS = now * 1e-6;
          cur.rateLim = g.rateLimited; // cumulative; differenced by caller
          if (verbose)
            printf("[LINE] %d done: L=%.2fmm v=%.2fmm/s T=%.2fs (took %.2fs) | pkErrR=%ld "
                   "pkErrZ=0 counts | Theta end=%ld steps (%.3f deg) pkLag=%ld steps "
                   "rateLim=%lu | syncSlow=%lu minK=%.2f\n",
                   cur.line, cur.length, cur.vPlanned, cur.planT, cur.tookS, cur.pkErrR,
                   cur.endTheta, trk.armEndDeg, cur.pkLag, cur.rateLim, cur.syncSlow, cur.minK);
          run.sides.push_back(cur); run.linesExecuted++;
          dwellUntil = now + DWELL_MS * 1000.0; st = DWELL;
        } else if ((now - settleStartUs) / 1000.0 > MOTION_TIMEOUT) {
          snprintf(cur.abortWhy, sizeof cur.abortWhy, "line settle timeout"); cur.aborted = true;
          run.sides.push_back(cur); st = ABORT;
        }
        break;
      }
      default: break;
      }
    }
    if (fmod(now, 1000.0) < TICK)
      run.samples.push_back({now * 1e-6, (double)countsToBedDeg(enc), (double)thetaStepsToArmDeg(g.pos)});
  }
  run.totalS = now * 1e-6;
  (void)firstLineNoop;
  return run;
}

// distance from point to the closed square polygon (0,0),(100,0),(100,100),(0,100)
static double distToSquare(double x, double y) {
  double P[5][2] = {{0, 0}, {100, 0}, {100, 100}, {0, 100}, {0, 0}};
  double best = 1e9;
  for (int i = 0; i < 4; i++) {
    double x0 = P[i][0], y0 = P[i][1], dx = P[i + 1][0] - x0, dy = P[i + 1][1] - y0;
    double t = ((x - x0) * dx + (y - y0) * dy) / (dx * dx + dy * dy);
    t = t < 0 ? 0 : (t > 1 ? 1 : t);
    best = fmin(best, hypot(x - (x0 + t * dx), y - (y0 + t * dy)));
  }
  return best;
}

int main(int argc, char **argv) {
  std::string path = argc > 1 ? argv[1] : (std::string(__FILE__).substr(0, std::string(__FILE__).find_last_of('/')) + "/square_100mm.txt");
  std::vector<std::string> file;
  { FILE *f = fopen(path.c_str(), "r"); if (!f) { printf("cannot open %s\n", path.c_str()); return 2; }
    char buf[256]; while (fgets(buf, sizeof buf, f)) { std::string s = buf; while (!s.empty() && (s.back() == '\n' || s.back() == '\r')) s.pop_back(); file.push_back(s); } fclose(f); }

  printf("=== Configuration (read from the firmware source) ===\n");
  printf("gear ratio %.3f | calibration %.4f | gearbox steps/rev %.4f\n", GEAR, CAL, STEPS_REV);
  printf("Theta: %.5f steps/deg (%.5f deg/step) | limits %.0f..%.0f deg = %ld..%ld steps\n",
         SPD, 1.0f / SPD, ARM_MIN, ARM_MAX, thetaArmDegToSteps(ARM_MIN), thetaArmDegToSteps(ARM_MAX));
  printf("max %.0f steps/s | accel %.0f | start %.0f | planner arm limit %.1f deg/s (=%.0f steps/s)\n",
         TH_MAXSPD, TH_ACC, TH_START, TH_TRACK_MAX_DEG_S, TH_TRACK_MAX_DEG_S * SPD);
  printf("arm L %.1f mm | correction sign k = %+.0f | R: %.3f counts/bed deg\n", L, KFW, bedToCounts(1.0f) * 1.0f);
  printf("file: %s (%zu lines)\n\n", path.c_str(), file.size());

  printf("=== Corner validity (IK, firmware correction k=%+.0f) ===\n", KFW);
  { float lr = 0, acc = 0; float pts[5][2] = {{0,0},{100,0},{100,100},{0,100},{0,0}};
    for (int i = 0; i < 5; i++) {
      long rC = 0; float arm = 0;
      bool ok = polarTargetsFor(pts[i][0], pts[i][1], 0, HOLD, lr, acc, rC, arm);
      printf("  (%5.1f,%5.1f) r=%6.2f mm  %s  R=%6ld counts  arm=%7.3f deg  Theta=%5ld steps  %s\n",
             pts[i][0], pts[i][1], hypotf(pts[i][0], pts[i][1]), ok ? "valid" : "INVALID", rC, arm,
             thetaArmDegToSteps(arm), (arm >= ARM_MIN && arm <= ARM_MAX) ? "within arm limits" : "OUT OF LIMITS");
    } }
  printf("\n");

  printf("=== Baseline run (loop 3 ms, R: tau 50 ms, cap 1500 counts/s) ===\n");
  Run base = simulate(file, 3000, 0.05, 1500, true, true);
  printf("\nstate machine: totalLines(counted)=%d, lines executed=%d, read passes=%d, "
         "print aborted=%s, total time %.1f s\n", base.totalLines, base.linesExecuted,
         base.readPasses, base.printAborted ? "YES" : "no", base.totalS);
  printf("\nper side:\n");
  for (auto &s : base.sides)
    printf("  line %d: planned %.2f s, simulated %.2f s | corner R=%ld counts Theta=%ld steps | "
           "max Theta target change per loop pass %.2f steps | max |target-pos| %.2f steps | "
           "pkLag(firmware metric) %ld | exact end step %s %s\n",
           s.line, s.planT, s.tookS, s.cornerR, s.cornerTheta, s.maxTargetStep, s.maxFracLag,
           s.pkLag, s.exactEnd ? "yes" : "NO", s.aborted ? s.abortWhy : "");

  printf("\n=== Sensitivity (does the line still complete?) ===\n");
  struct V { const char *n; double loop, tau, cap; } vs[] = {
      {"loop 3 ms, R tau 50 ms", 3000, 0.05, 1500}, {"loop 8 ms, R tau 50 ms", 8000, 0.05, 1500},
      {"loop 3 ms, R tau 150 ms (sluggish R)", 3000, 0.15, 1500},
      {"loop 3 ms, R cap 400 counts/s (slow R)", 3000, 0.05, 400}};
  for (auto &v : vs) {
    g_quiet = true;
    Run r = simulate(file, v.loop, v.tau, v.cap, false, true);
    g_quiet = false;
    double worstK = 1, worstTarget = 0, worstLag = 0; long pkR = 0; double slow = 0;
    for (auto &s : r.sides) { if (s.minK < worstK) worstK = s.minK; if (s.maxTargetStep > worstTarget) worstTarget = s.maxTargetStep;
      if (s.maxFracLag > worstLag) worstLag = s.maxFracLag; if (s.pkErrR > pkR) pkR = s.pkErrR; slow += s.tookS - s.planT; }
    printf("  %-40s lines %d/%d | aborted %s | minK %.2f | pkErrR %ld | max target step %.2f | max |tgt-pos| %.2f | "
           "extra time vs plan %.2f s\n", v.n, r.linesExecuted, (int)file.size(), r.printAborted ? "YES" : "no",
           worstK, pkR, worstTarget, worstLag, slow);
  }

  printf("\n=== What the drawn square would look like (bed frame, mm) ===\n");
  printf("Firmware assumes k=%+.0f. The first column is what the real machine does; deviation is\n"
         "the worst distance from the ideal square outline over the whole run.\n", KFW);
  printf("  %-26s %-9s | corner 1 (100,0)      corner 2 (100,100)    corner 3 (0,100)      | max dev\n", "real machine", "");
  struct Sc { int dir; float k; } scs[] = {{1,1},{1,0},{1,-1},{-1,1},{-1,0},{-1,-1}};
  for (auto &sc : scs) {
    double worst = 0; double cx[4] = {0,0,0,0}, cy[4] = {0,0,0,0};
    // corner 1..3 = end of lines 2..4 (line 1 is the zero-length move)
    for (int i = 0; i < 3 && i + 1 < (int)base.sides.size(); i++) {
      size_t idx = (size_t)(base.sides[i + 1].endTimeS * 1000);
      if (idx >= base.samples.size()) idx = base.samples.size() - 1;
      float x, y; swingArmForward((float)base.samples[idx].bedDeg, (float)(sc.dir * base.samples[idx].armDeg), L, sc.k, x, y);
      cx[i] = x; cy[i] = y;
    }
    for (auto &smp : base.samples) {
      float x, y; swingArmForward((float)smp.bedDeg, (float)(sc.dir * smp.armDeg), L, sc.k, x, y);
      worst = fmax(worst, distToSquare(x, y));
    }
    printf("  true k=%+.0f, DIR_SIGN=%+d %s| (%7.2f,%7.2f)   (%7.2f,%7.2f)   (%7.2f,%7.2f)   | %7.2f mm\n",
           sc.k, sc.dir, (sc.dir == 1 && sc.k == KFW) ? "(matches) " : "          ",
           cx[0], cy[0], cx[1], cy[1], cx[2], cy[2], worst);
  }
  return 0;
}
