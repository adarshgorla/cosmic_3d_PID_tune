"""
Off-target validation for the Cosmic Polar 400 R-axis corrections.

Run:  python -I tests/test_motion_math.py

What this is (and is not)
-------------------------
* Sections 1-4 port the pure helpers in
  cosmic3d-led-test-esp-32_S3/MotionMath.h line for line (as5600WrapDelta,
  encoderTrackSample, pidStep, pwmMagnitude, bedDegToMotorCounts,
  advanceBedAngle). No host C++ compiler is installed on this machine, so the
  C++ itself is verified by the ESP32-S3 cross-compile; these tests verify the
  algorithm. Python uses double precision where the firmware uses float.
* Section 5 is a MODEL-BASED closed-loop simulation. The DC-motor plant
  constants are assumptions, not measurements of the printer. The results
  show mechanisms (coasting through DWELL, loop-rate, windup), not real
  numbers.
* Section 6 is static analysis of the production .ino to guard the safety
  structure and the Z-axis behaviour against regressions.
Nothing here is a substitute for testing on the printer.
"""

import math
import os
import random
import re
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
FW_DIR = os.path.join(os.path.dirname(HERE), "cosmic3d-led-test-esp-32_S3")
FW_INO = os.path.join(FW_DIR, "mk9-as5600pid-implementation.ino")
MAIN_INO = os.path.join(FW_DIR, "cosmic3d-led-test-esp-32_S3.ino")

PASSED = 0
FAILED = 0


def check(cond, msg):
    global PASSED, FAILED
    if cond:
        PASSED += 1
        print(f"  [PASS] {msg}")
    else:
        FAILED += 1
        print(f"  [FAIL] {msg}")


# =============================================================================
# Ports of MotionMath.h
# =============================================================================
ENC_SAMPLE_COUNTED, ENC_SAMPLE_BASELINE, ENC_SAMPLE_FAILED, ENC_SAMPLE_FAULT = 0, 1, -1, -2


def c_lround(x):
    return int(math.floor(x + 0.5)) if x >= 0 else -int(math.floor(-x + 0.5))


def as5600_wrap_delta(current, last):
    diff = current - last
    step = 0
    if diff > 2048:
        diff -= 4096
        step = -1
    elif diff < -2048:
        diff += 4096
        step = 1
    return diff, step


class EncTrack:
    """State for encoderTrackSample (lastAngle, baselineValid, failCount)."""

    def __init__(self, angle=None):
        self.last = angle if angle is not None else 0
        self.valid = angle is not None
        self.fails = 0


def encoder_track_sample(t, read_ok, angle, max_fails=5):
    if not read_ok:
        t.fails = min(t.fails + 1, 255)
        if t.fails >= max_fails:
            t.valid = False
            return ENC_SAMPLE_FAULT, 0, 0
        return ENC_SAMPLE_FAILED, 0, 0
    t.fails = 0
    angle &= 0x0FFF
    if not t.valid:
        t.last = angle
        t.valid = True
        return ENC_SAMPLE_BASELINE, 0, 0
    d, s = as5600_wrap_delta(angle, t.last)
    t.last = angle
    return ENC_SAMPLE_COUNTED, d, s


class PIDState:
    def __init__(self, integral=0.0, prev_error=0):
        self.integral = integral
        self.prev_error = prev_error


def pid_step(error, dt, kp, ki, kd, st, active_zone, integral_limit):
    if not (dt > 0.0):
        dt = 0.001
    if active_zone <= 0 or abs(error) <= active_zone:
        st.integral += error * dt
        st.integral = max(-integral_limit, min(integral_limit, st.integral))
    else:
        st.integral = 0.0
    p = kp * error
    i = ki * st.integral
    d = kd * ((error - st.prev_error) / dt)
    st.prev_error = error
    return p + i + d


def pwm_magnitude(output, floor_pwm, max_pwm):
    pwm = int(abs(output))  # (int)fabsf(): truncation toward zero
    if 0 < pwm < floor_pwm:
        pwm = floor_pwm
    return min(pwm, max_pwm)


def bed_deg_to_motor_counts(bed_deg, bed_dia, motor_dia, cpr):
    return c_lround((bed_deg / 360.0) * (bed_dia / motor_dia) * cpr)


def advance_bed_angle(x, y, min_radius, state):
    """state = [lastRawDeg, accumulatedDeg]; returns True if updated."""
    r = math.hypot(x, y)
    if not (r >= min_radius):
        return False
    raw = math.degrees(math.atan2(y, x))
    if raw < 0:
        raw += 360.0
    delta = raw - state[0]
    while delta > 180.0:
        delta -= 360.0
    while delta < -180.0:
        delta += 360.0
    state[1] += delta
    state[0] = raw
    return True


def old_bed_angle(x, y, state):
    """Original calculatePolarIK accumulation (no centre hold)."""
    raw = math.degrees(math.atan2(y, x))
    if raw < 0:
        raw += 360.0
    delta = raw - state[0]
    while delta > 180.0:
        delta -= 360.0
    while delta < -180.0:
        delta += 360.0
    state[1] += delta
    state[0] = raw


# Production constants (read from source so the tests follow the firmware).
def read_fw():
    with open(FW_INO, encoding="utf-8") as f:
        return f.read()


FW = read_fw()


def fw_float(name):
    m = re.search(r"const float %s\s*=\s*([0-9.]+)f?;" % name, FW)
    return float(m.group(1))


R_MOTOR = fw_float("R_MOTOR_PULLEY_DIAMETER_MM")
R_BED = fw_float("R_BED_DIAMETER_MM")
R_CPR = fw_float("R_AS5600_COUNTS_PER_MOTOR_REV")
TOL = 5
FLOOR = 65


# =============================================================================
# 1. Encoder wraparound & accumulation
# =============================================================================
def test_encoder():
    print("\n=== Test 1: AS5600 wraparound / accumulation ===")
    t = EncTrack(4090)
    total = 0
    seq = []
    for a in (4094, 2, 6):
        r, d, s = encoder_track_sample(t, True, a)
        total += d
        seq.append(d)
    check(seq == [4, 4, 4] and total == 12,
          f"forward 4090->4094->2->6 gives +4,+4,+4 (got {seq})")

    t = EncTrack(6)
    seq = [encoder_track_sample(t, True, a)[1] for a in (2, 4094, 4090)]
    check(seq == [-4, -4, -4], f"reverse 6->2->4094->4090 gives -4,-4,-4 (got {seq})")

    # Ten continuous revolutions in 37-count steps, both directions.
    for direction in (1, -1):
        t = EncTrack(1000)
        pos = 1000
        total = 0
        for _ in range(int(10 * 4096 / 37)):
            pos += 37 * direction
            total += encoder_track_sample(t, True, pos % 4096)[1]
        check(total == direction * 37 * int(10 * 4096 / 37),
              f"10-rev continuous accumulation dir={direction:+d} exact ({total})")

    # Production sign conventions (encoder side only).
    check("if (motorIndex == 1) {\n    diff = -diff;" in FW,
          "Z (index 1) encoder inversion preserved; R (index 0) not inverted")

    # --- I2C failure handling: old (failure == angle 0) vs new ---
    print("  -- I2C failure injection --")
    # Old firmware: readRawAngle() returned 0 on failure and it was used.
    last, count = 2000, 0
    for a in (0, 2100):  # failed read (0) then real angle 2100 (moved +100)
        d, _ = as5600_wrap_delta(a, last)
        count += d
        last = a
    check(count == 100 - 4096,
          f"OLD: failure near 2048 corrupts count by one revolution ({count} vs +100)")
    t = EncTrack(2000)
    count = 0
    for ok, a in ((False, 0), (True, 2100)):
        count += encoder_track_sample(t, ok, a)[1]
    check(count == 100, f"NEW: failed read skipped, count exact (+{count})")

    # Randomised fuzz: 5% read failures, steps up to +/-400 counts/sample.
    # Exact tracking holds while (consecutive failures + 1) * 400 < 2048.
    rng = random.Random(1234)
    a0 = rng.randrange(4096)
    t = EncTrack(a0)
    pos = a0
    newc = 0
    oldc = 0
    old_last = a0
    for _ in range(20000):
        pos += rng.randint(-400, 400)
        ok = rng.random() > 0.05
        ang = pos % 4096
        newc += encoder_track_sample(t, ok, ang, max_fails=10**9)[1]
        od, _ = as5600_wrap_delta(ang if ok else 0, old_last)
        oldc += od
        old_last = ang if ok else 0
    true_move = pos - a0
    check(newc == true_move, f"NEW tracker exact after fuzz (count {newc} == truth {true_move})")
    check(oldc != true_move,
          f"OLD tracker drifted by {oldc - true_move} counts ({(oldc - true_move) / 4096:.0f} rev)")

    # Fault latch and clean re-baseline
    t = EncTrack(1000)
    results = [encoder_track_sample(t, False, 0)[0] for _ in range(5)]
    check(results[-1] == ENC_SAMPLE_FAULT and results[:4] == [ENC_SAMPLE_FAILED] * 4,
          "5 consecutive failures -> FAULT (motion aborts in firmware)")
    r, d, _ = encoder_track_sample(t, True, 3000)
    check(r == ENC_SAMPLE_BASELINE and d == 0,
          "after fault, next good read re-baselines with no phantom jump")


# =============================================================================
# 2. Direction / sign chain (R and Z), closed-loop sign check
# =============================================================================
def test_direction():
    print("\n=== Test 2: R / Z sign chain vs working reference ===")
    # Evidence chain (software-only; physical direction NOT verified):
    #  JEST motor B = pins {16,15}, ch1, encoder inverted, works.
    #    driveMotor(+): pin[0]=16 LOW, pin[1]=15 PWM  -> count = -raw must rise
    #    => raw delta is NEGATIVE when pin 15 is driven, POSITIVE when 16 is.
    #  JEST motor A = pins {14,7}, ch0, not inverted, works.
    #    driveMotor(+): 14 LOW, 7 PWM -> raw POSITIVE when pin 7 is driven.
    raw_sign_when_driven = {16: +1, 15: -1, 14: -1, 7: +1}

    # Production driveMotor(+) drives pin1 (A1/B1), driveMotor(-) drives pin2.
    prod = {
        "R": {"pin1": 16, "pin2": 15, "invert": False, "ch": 1},
        "Z": {"pin1": 14, "pin2": 7, "invert": True, "ch": 0},
    }
    check(re.search(r"#define motorPinA1 16", FW) and re.search(r"#define motorPinA2 15", FW),
          "R pins are 16/15 (same motor as JEST motor B / BEDMANUALJOG BED_MOTOR)")
    check("const uint8_t motorToChannel[4] = {1, 0, 2, 3};" in FW,
          "R encoder = TCA ch1, Z encoder = ch0 (same physical encoders as JEST)")

    for axis, cfg in prod.items():
        for sign in (+1, -1):
            pin = cfg["pin1"] if sign > 0 else cfg["pin2"]
            raw = raw_sign_when_driven[pin]
            count = -raw if cfg["invert"] else raw
            check(count == sign,
                  f"{axis}: PID output {'+' if sign > 0 else '-'} -> count moves {'+' if count > 0 else '-'} (negative feedback)")

    # Closed-loop (plant model whose count moves with the output sign, as the
    # chain above establishes): +/- targets must converge into tolerance.
    for target in (500, -500):
        err, _, _ = run_new_move(target, 0.0025)
        check(abs(err) <= TOL,
              f"R closed loop target {target:+d}: settles to error {err} (tol {TOL})")

    # Z homing direction unchanged: B2 (pin 7) driven => raw + => Z count - (down)
    check("analogWrite(motorPinB2, 100);\n      analogWrite(motorPinB1, 0);" in FW,
          "Z homing still drives pin B2 (down) - unchanged")


# =============================================================================
# 3. R position conversion
# =============================================================================
def test_conversion():
    print("\n=== Test 3: R bed-angle -> motor-count conversion ===")
    ratio = R_BED / R_MOTOR
    print(f"  production constants: motor pulley {R_MOTOR} mm, bed {R_BED} mm, "
          f"ratio {ratio:.4f}, {R_CPR:.0f} counts/motor rev")
    for deg in (0, 1, 10, 90, -90, 180, 360, 720, -1080):
        indep = round(deg / 360.0 * ratio * R_CPR)
        got = bed_deg_to_motor_counts(deg, R_BED, R_MOTOR, R_CPR)
        check(abs(got - indep) <= 1, f"{deg:>6} deg -> {got} counts (independent {indep})")
    # Reference value from the compiled PID test & TEST_RESULTS.csv (401/19)
    check(bed_deg_to_motor_counts(90, 401, 19, 4096) == 21612,
          "401/19 geometry reproduces 21612 counts / 90 deg used by test_pid_and_dynamics")
    # Conversion applied once: encoder path is GEAR_RATIO == 1
    check(re.search(r"#define GEAR_RATIO 1\b", FW) is not None,
          "encoder path GEAR_RATIO == 1 (pulley ratio applied only in bedAngleToMotorCounts)")
    check(FW.count("bedDegToMotorCounts(") == 1,
          "single bed-angle conversion call site in firmware")


# =============================================================================
# 4. Kinematics: accuracy, repeat, wrap, centre
# =============================================================================
def r_counts(state):
    return bed_deg_to_motor_counts(state[1], R_BED, R_MOTOR, R_CPR)


def test_kinematics():
    print("\n=== Test 4: R kinematics / position accuracy ===")
    st = [0.0, 0.0]
    advance_bed_angle(50, 1, 0.01, st)
    a1 = st[1]
    advance_bed_angle(50, -1, 0.01, st)
    check(abs(st[1] - (a1 - 2 * a1)) < 1e-9 and st[1] < 0,
          f"crossing +X axis takes the short way ({a1:.3f} -> {st[1]:.3f} deg, not +358)")

    # Small / large / positive / negative / repeated moves
    for (x, y) in ((50, 0.5), (50, -0.5), (-50, 0), (0, 50), (0, -50)):
        st = [0.0, 0.0]
        advance_bed_angle(x, y, 0.01, st)
        expect = math.degrees(math.atan2(y, x))
        check(abs(st[1] - expect) < 1e-9, f"target ({x},{y}) -> {st[1]:.3f} deg (expect {expect:.3f})")
    st = [0.0, 0.0]
    advance_bed_angle(30, 30, 0.01, st)
    c1 = r_counts(st)
    for _ in range(5):
        advance_bed_angle(30, 30, 0.01, st)
    check(r_counts(st) == c1, "repeated identical target -> identical R counts")

    # Multi-turn circle: 3 CCW laps then 3 CW laps, 1 deg steps
    st = [0.0, 0.0]
    for k in range(1, 3 * 360 + 1):
        a = math.radians(k)
        advance_bed_angle(80 * math.cos(a), 80 * math.sin(a), 0.01, st)
    check(abs(st[1] - 1080) < 1e-6, f"3 CCW laps accumulate 1080 deg ({st[1]:.6f})")
    for k in range(3 * 360 - 1, -1, -1):
        a = math.radians(k)
        advance_bed_angle(80 * math.cos(a), 80 * math.sin(a), 0.01, st)
    check(abs(st[1]) < 1e-6 and r_counts(st) == 0, "3 CW laps return exactly to 0 counts")

    # Absolute (not incremental) rounding => no drift over 3600 small steps
    st = [0.0, 0.0]
    inc_sum = 0
    prev = 0
    for k in range(1, 3601):
        a = math.radians(k * 0.1)
        advance_bed_angle(60 * math.cos(a), 60 * math.sin(a), 0.01, st)
        c = r_counts(st)
        inc_sum += c - prev
        prev = c
    check(prev == r_counts(st) == bed_deg_to_motor_counts(360, R_BED, R_MOTOR, R_CPR),
          "0.1-deg steps over one lap end at exactly one bed rev of counts (no rounding drift)")

    # Centre singularity: old snaps toward atan2(0,0)=0, new holds
    old = [0.0, 0.0]
    new = [0.0, 0.0]
    for (x, y) in ((0, -50),):
        old_bed_angle(x, y, old)
        advance_bed_angle(x, y, 0.01, new)
    before = new[1]
    old_bed_angle(0, 0, old)
    held = not advance_bed_angle(0, 0, 0.01, new)
    check(held and new[1] == before,
          f"NEW: nozzle at centre holds bed angle ({before:.1f} deg)")
    check(old[1] != before,
          f"OLD: nozzle at centre spun bed {old[1] - before:+.1f} deg for no positional benefit")


# =============================================================================
# 5. Closed-loop behaviour (MODEL-BASED)
# =============================================================================
class Plant:
    """Geared DC motor + AS5600, in motor counts. Assumed constants."""

    V_MAX = 6000.0   # counts/s at PWM 255 (assumed ~88 rpm shaft)
    TAU = 0.030      # s, speed time constant (assumed)
    STICTION = 40    # PWM needed to break away (assumed; below both floors)

    def __init__(self):
        self.pos = 0.0
        self.vel = 0.0
        self.pwm = 0  # signed

    def step(self, dt):
        mag = abs(self.pwm)
        if mag <= self.STICTION:
            v_cmd = 0.0
        else:
            v_cmd = math.copysign(self.V_MAX * (mag - self.STICTION) / (255 - self.STICTION), self.pwm)
        self.vel += (v_cmd - self.vel) * (dt / self.TAU)
        if mag <= self.STICTION and abs(self.vel) < 50:
            self.vel = 0.0
        self.pos += self.vel * dt

    def counts(self):
        return int(math.floor(self.pos))


KP, KI, KD = 4.0, 0.18, 0.35  # production R gains (user-tuned, unchanged)


def run_old_move(target, loop_dt, first_dt=5.0):
    """Original serial 'R' path: integral boots at 100, stale lastTimePID,
    no tolerance stop before 50 ms DWELL, 255 max, floor 65, no zone."""
    pl, st = Plant(), PIDState(integral=100.0, prev_error=0)
    sim_dt, t, next_ctrl = 0.0001, 0.0, 0.0
    peak = 0
    dt_ctrl = first_dt
    dwell_end = None
    while t < 20.0:
        if dwell_end is None and t >= next_ctrl:
            e = target - pl.counts()
            if abs(e) <= TOL:
                dwell_end = t + 0.050  # PWM left applied during DWELL
            else:
                out = pid_step(e, dt_ctrl, KP, KI, KD, st, 0, 1000.0)
                pl.pwm = int(math.copysign(pwm_magnitude(out, FLOOR, 255), out))
            dt_ctrl = loop_dt
            next_ctrl = t + loop_dt
        if dwell_end is not None and t >= dwell_end:
            pl.pwm = 0  # MOTION_DONE -> stopAllMotors()
            if abs(pl.vel) < 1e-3:
                break
        pl.step(sim_dt)
        peak = max(peak, abs(pl.pos - target) if (pl.pos - target) * (1 if target > 0 else -1) > 0 else 0)
        t += sim_dt
    return target - pl.counts(), peak, t


def run_new_move(target, loop_dt):
    pl, st = Plant(), PIDState()
    st.prev_error = target - pl.counts()  # bumpless
    sim_dt, t, next_ctrl = 0.0001, 0.0, 0.0
    peak = 0
    done = False
    while t < 20.0:
        if not done and t >= next_ctrl:
            e = target - pl.counts()
            if abs(e) <= TOL:
                pl.pwm = 0
                done = True
            else:
                out = pid_step(e, loop_dt, KP, KI, KD, st, 100, 1000.0)
                pl.pwm = int(math.copysign(pwm_magnitude(out, FLOOR, 255), out))
            next_ctrl = t + loop_dt
        pl.step(sim_dt)
        if (pl.pos - target) * (1 if target > 0 else -1) > 0:
            peak = max(peak, abs(pl.pos - target))
        t += sim_dt
        if done and abs(pl.vel) < 1e-3:
            break
    return target - pl.counts(), peak, t


def test_pid_model():
    print("\n=== Test 5: closed-loop R behaviour (MODEL-BASED, assumed plant) ===")
    print("  loop period: old ~16 ms (serial spam), new ~2.5 ms (estimates)")
    print(f"  {'target':>7} | {'old err':>8} {'old ovs':>8} | {'new err':>8} {'new ovs':>8}")
    old_worse = 0
    cases = (11, -11, 114, -114, 1024, -1024, 4096)
    for tgt in cases:
        oe, oo, _ = run_old_move(tgt, 0.016)
        ne, no, _ = run_new_move(tgt, 0.0025)
        print(f"  {tgt:>7} | {oe:>8} {oo:>8.0f} | {ne:>8} {no:>8.0f}")
        if abs(ne) <= abs(oe):
            old_worse += 1
    check(old_worse == len(cases), "model: corrected loop final error <= old in every case")
    worst_new = max(abs(run_new_move(t, 0.0025)[0]) for t in cases)
    check(worst_new <= 3 * TOL,
          f"model: corrected loop final error within 3x tolerance (worst {worst_new} counts)")

    # Mechanism isolation: old structure at the NEW loop rate still coasts
    oe_fast, _, _ = run_old_move(1024, 0.0025)
    check(abs(oe_fast) > TOL,
          f"model: without the stop-before-DWELL fix, 90 deg still lands {oe_fast} counts off")

    # Integral zone: windup bounded on a long move
    st = PIDState()
    for e in range(4096, 100, -40):
        pid_step(e, 0.0025, KP, KI, KD, st, 100, 1000.0)
    check(st.integral == 0.0, "R integral stays 0 outside the 100-count zone (no windup)")
    st = PIDState()
    for e in range(4096, 100, -40):
        pid_step(e, 0.0025, KP, KI, KD, st, 0, 1000.0)
    check(st.integral > 100, f"legacy (Z/E) behaviour retained: integrates outside zone ({st.integral:.0f})")

    # Derivative kick on segment start
    st_old = PIDState(prev_error=0)
    st_new = PIDState(prev_error=13)
    d_old = pid_step(13, 0.001, KP, KI, KD, st_old, 100, 1000.0)
    d_new = pid_step(13, 0.0025, KP, KI, KD, st_new, 100, 1000.0)
    check(d_old > 255 and d_new < 255,
          f"segment start: old output {d_old:.0f} (saturates) vs bumpless {d_new:.1f}")

    # PWM floor / tolerance
    check(pwm_magnitude(4.0, 65, 255) == 65 and pwm_magnitude(0.4, 65, 255) == 0
          and pwm_magnitude(900, 65, 255) == 255, "pwmMagnitude floor/saturation unchanged")


# =============================================================================
# 6. Static checks: safety structure + Z regression guard
# =============================================================================
def case_block(name):
    m = re.search(r"case %s: \{(.*?)\n  case " % name, FW, re.S)
    if not m:
        m = re.search(r"case %s: \{(.*?)\n  \}\n  \}" % name, FW, re.S)
    return m.group(1) if m else ""


def test_static():
    print("\n=== Test 6/7/8: multi-axis, safety & Z regression (static analysis) ===")
    pid = case_block("STATE_MOTION_PID")
    man = case_block("STATE_MANUAL_XYZ")
    stand = case_block("STATE_HOMING_STANDOFF")
    check(pid and man and stand, "located PID / MANUAL / STANDOFF state blocks")
    for nm, blk in (("MOTION_PID", pid), ("MANUAL_XYZ", man), ("HOMING_STANDOFF", stand)):
        check("controlledEncoderFault" in blk, f"{nm}: aborts on encoder feedback loss")
        check("MOTION_TIMEOUT_MS" in blk, f"{nm}: has motion timeout")
        check("pidElapsedSeconds()" in blk, f"{nm}: uses micros-based clamped dt")
    check("servoAxisToTarget(0" in pid and "servoAxisToTarget(1" in pid and "servoAxisToTarget(3" in pid,
          "MOTION_PID: per-axis tolerance stop for R, Z, E")
    check(pid.find("stopAllMotorsSilent();") < pid.find("STATE_MOTION_DWELL") and "stopAllMotorsSilent();" in pid,
          "MOTION_PID: motors stopped before entering DWELL")
    check(re.search(r"Serial\.printf\(\s*\"\[MOTION\] Current R", pid) is None
          and "MOTION_STATUS_INTERVAL_MS" in pid, "MOTION_PID: per-iteration serial spam removed (rate limited)")
    loop_tail = FW[FW.find("void mk9Loop()"):]
    check(re.search(r"^\s*sdLoggerProcess\(\);", loop_tail, re.M) is None,
          "mk9Loop no longer runs SD writes on the motion core")
    check("!isMotionBusy()" in FW and "isMotionBusy()" in open(MAIN_INO, encoding="utf-8").read(),
          "WiFi/MQTT reconnect and diagnostics gated on isMotionBusy()")
    check("float integral[4] = {0.0f, 0.0f, 0.0f, 0.0f};" in FW, "integral boots at 0 (was 100)")
    check("trk.e0 = currentE" in FW, "line interpolation starts E from currentE (was 0.0f)")
    check("setpoint[1] = setpointHome[1];" in FW, "homing syncs Z setpoint (no surprise Z move on 'R')")

    # --- Z regression guard: everything Z-specific is byte-identical ---
    print("  -- Z regression guard --")
    for snippet, what in (
        ("#define motorPinB1 14", "Z pin B1 = 14"),
        ("#define motorPinB2 7", "Z pin B2 = 7"),
        ("float Kp[4] = {4.0f, 2.0f, 0.0f, 0.25f};", "gains Kp unchanged (user values)"),
        ("float Ki[4] = {0.18f, 0.05f, 0.05f, 0.0f};", "gains Ki unchanged (user values)"),
        ("float Kd[4] = {0.35f, 0.5f, 0.5f, 0.05f};", "gains Kd unchanged (user values)"),
        ("#define PWM_MIN_FLOOR 65", "PWM floor unchanged"),
        ("const float Z_COUNTS_PER_MM = 68.0f;", "Z counts/mm unchanged"),
        ("setpointHome[1] = zMmToEncoderCounts(10.0f);", "Z standoff target unchanged"),
        ("const long INTEGRAL_ACTIVE_ZONE[4] = {100, 0, 0, 0};", "Z/E keep legacy always-integrate"),
        ("const float INTEGRAL_LIMIT = 1000.0f;", "integral clamp unchanged (+/-1000)"),
    ):
        check(snippet in FW, what)
    st = PIDState()
    out_new = pid_step(300, 0.004, 2.0, 0.05, 0.5, st, 0, 1000.0)
    # Original Z math, inline: P + Ki*clamp(I) + Kd*de/dt
    i_old = max(-1000.0, min(1000.0, 0 + 300 * 0.004))
    out_old = 2.0 * 300 + 0.05 * i_old + 0.5 * (300 - 0) / 0.004
    check(abs(out_new - out_old) < 1e-9, "Z PID arithmetic identical to original for same inputs")


if __name__ == "__main__":
    test_encoder()
    test_direction()
    test_conversion()
    test_kinematics()
    test_pid_model()
    test_static()
    print(f"\n==== {PASSED} passed, {FAILED} failed ====")
    sys.exit(1 if FAILED else 0)
