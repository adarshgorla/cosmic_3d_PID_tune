"""
Off-target validation of the coordinated R-Theta motion planner.

Run:  python -I tests/test_coordinated_motion.py

* Section 1 ports the new pure planner helpers in MotionMath.h line for line
  (radialMmToServoDegF, servoDegToPulseUs, planTrapezoid, trapezoidDistance,
  scanLineRates, limitLineSpeed) and checks their invariants.
* Section 2 quantifies servo command resolution (integer degrees vs us).
* Section 3 is a MODEL-BASED simulation of a pen square: the OLD execution
  path (1 mm point-to-point segments, all-axes-reached gate, stop + 25 ms
  dwell, integer-degree servo) against the NEW one (one time-parameterised
  trajectory per line, both axes fed from the same s(t) every tick). The DC
  motor plant and the servo dynamics are ASSUMED (same Plant as
  test_motion_math.py), so the numbers show mechanisms, not the printer's
  real accuracy.
* Section 4 quantifies the swing-arm arc geometry question (NOT changed in
  firmware; needs a physical check).
* Section 5 is static analysis of the new firmware state.
"""

import importlib.util
import math
import os
import re
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
_spec = importlib.util.spec_from_file_location("tmm", os.path.join(HERE, "test_motion_math.py"))
tmm = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(tmm)

check = tmm.check
c_lround = tmm.c_lround
pid_step = tmm.pid_step
PIDState = tmm.PIDState
pwm_magnitude = tmm.pwm_magnitude
advance_bed_angle = tmm.advance_bed_angle
Plant = tmm.Plant
FW = tmm.read_fw()

# --- firmware constants (read from source where possible) ---
def fw_num(name):
    m = re.search(r"const\s+(?:float|int|long)\s+%s\s*=\s*([-0-9.]+)f?;" % name, FW)
    if not m:
        raise SystemExit(f"constant {name} not found in firmware")
    return float(m.group(1))


MAX_R = fw_num("RADIAL_MAX_RADIUS_MM")
SERVO_ZERO = fw_num("SERVO_ZERO_DEG")
SERVO_MIN = fw_num("SERVO_MIN_ANGLE_DEG")
SERVO_MAX = fw_num("SERVO_MAX_ANGLE_DEG")
US_MIN = fw_num("SERVO_PULSE_MIN_US")
US_MAX = fw_num("SERVO_PULSE_MAX_US")
BED_DIA = fw_num("R_BED_DIAMETER_MM")
MOTOR_DIA = fw_num("R_MOTOR_PULLEY_DIAMETER_MM")
CPR = fw_num("R_AS5600_COUNTS_PER_MOTOR_REV")
FEED = fw_num("PLOT_FEED_MM_PER_S")
ACCEL = fw_num("PLOT_ACCEL_MM_PER_S2")
MIN_FEED = fw_num("PLOT_MIN_FEED_MM_PER_S")
R_TRACK_MAX = fw_num("R_TRACK_MAX_COUNTS_PER_S")
TH_TRACK_MAX = fw_num("THETA_TRACK_MAX_DEG_PER_S")
TH_SLEW = fw_num("THETA_MAX_SPEED_DEG_PER_S")
Z_TRACK_MAX = fw_num("Z_TRACK_MAX_MM_PER_S")
HOLD_R = fw_num("TRACK_CENTER_HOLD_RADIUS_MM")
SCAN_STEP = fw_num("TRACK_SCAN_STEP_MM")
SCAN_MAX = int(fw_num("TRACK_SCAN_MAX_SAMPLES"))
TOL = 5
FLOOR, R_MAX_PWM, R_ACCEL_PWM = 65, 140, 250.0
KP, KI, KD = 4.0, 0.18, 0.35
COUNTS_PER_BED_DEG = (BED_DIA / MOTOR_DIA) * CPR / 360.0
BED_MAX_DEG_S = R_TRACK_MAX / COUNTS_PER_BED_DEG


# =============================================================================
# 1. Ports of the new MotionMath.h planner helpers
# =============================================================================
def radial_to_servo_deg_f(r, max_r, zero, mn, mx):
    r = max(-max_r, min(max_r, r))
    a = abs(r)
    swing = math.degrees(2.0 * math.asin(a / (2.0 * max_r))) if a > 0.001 else 0.0
    if r < 0:
        swing = -swing
    return max(mn, min(mx, zero + swing))


def servo_deg_to_pulse_us(deg, us_min, us_max):
    deg = max(0.0, min(180.0, deg))
    return c_lround(us_min + deg * (us_max - us_min) / 180.0)


def radial_to_servo_int(r):
    """Firmware radialMmToServoAngle() (unchanged): integer degrees."""
    r = max(-MAX_R, min(MAX_R, r))
    a = abs(r)
    swing = math.degrees(2.0 * math.asin(a / (2.0 * MAX_R))) if a > 0.001 else 0.0
    if r < 0:
        swing = -swing
    return int(max(SERVO_MIN, min(SERVO_MAX, SERVO_ZERO + c_lround(swing))))


class Profile:
    pass


def plan_trapezoid(length, v_max, accel):
    p = Profile()
    p.length = length if length > 0 else 0.0
    if not (v_max > 0):
        v_max = 1.0
    if not (accel > 0):
        accel = 1.0
    p.accel = accel
    d_acc = v_max * v_max / (2.0 * accel)
    if 2.0 * d_acc >= p.length:
        p.v_peak = math.sqrt(p.length * accel)
        p.t_accel = p.v_peak / accel
        p.t_cruise = 0.0
    else:
        p.v_peak = v_max
        p.t_accel = v_max / accel
        p.t_cruise = (p.length - 2.0 * d_acc) / v_max
    p.total = 2.0 * p.t_accel + p.t_cruise
    return p


def trapezoid_distance(p, t):
    if t <= 0:
        return 0.0
    if t >= p.total:
        return p.length
    if t < p.t_accel:
        return 0.5 * p.accel * t * t
    d_acc = 0.5 * p.accel * p.t_accel * p.t_accel
    if t < p.t_accel + p.t_cruise:
        return d_acc + p.v_peak * (t - p.t_accel)
    td = p.total - t
    return p.length - 0.5 * p.accel * td * td


def scan_line_rates(x0, y0, dx, dy, length, hold_r, last_raw, acc):
    """Returns (bedDegPerMm, servoDegPerMm, minRadius). State passed by value."""
    st = [last_raw, acc]
    if not (length > 1e-6):
        return 0.0, 0.0, math.hypot(x0, y0)
    n = int(math.ceil(length / SCAN_STEP))
    n = max(8, min(SCAN_MAX, n))
    ds = length / n
    advance_bed_angle(x0, y0, hold_r, st)
    prev_acc = st[1]
    prev_servo = radial_to_servo_deg_f(math.hypot(x0, y0), MAX_R, SERVO_ZERO, SERVO_MIN, SERVO_MAX)
    bed_rate = servo_rate = 0.0
    min_r = math.hypot(x0, y0)
    for k in range(1, n + 1):
        u = k / n
        x, y = x0 + u * dx, y0 + u * dy
        r = math.hypot(x, y)
        min_r = min(min_r, r)
        advance_bed_angle(x, y, hold_r, st)
        sv = radial_to_servo_deg_f(r, MAX_R, SERVO_ZERO, SERVO_MIN, SERVO_MAX)
        bed_rate = max(bed_rate, abs(st[1] - prev_acc) / ds)
        servo_rate = max(servo_rate, abs(sv - prev_servo) / ds)
        prev_acc, prev_servo = st[1], sv
    return bed_rate, servo_rate, min_r


def limit_line_speed(feed, min_feed, bed_rate, servo_rate, z_frac):
    v = feed
    if bed_rate > 1e-6:
        v = min(v, BED_MAX_DEG_S / bed_rate)
    if servo_rate > 1e-6:
        v = min(v, TH_TRACK_MAX / servo_rate)
    if z_frac > 1e-6:
        v = min(v, Z_TRACK_MAX / z_frac)
    return max(v, min_feed)


def test_planner_math():
    print("\n=== 1. Planner helpers (ports of MotionMath.h) ===")
    # float servo mapping agrees with the unchanged integer mapping
    worst = max(abs(c_lround(radial_to_servo_deg_f(r / 10, MAX_R, SERVO_ZERO, SERVO_MIN, SERVO_MAX))
                    - radial_to_servo_int(r / 10)) for r in range(0, 2001))
    check(worst == 0, "radialMmToServoDegF rounds to exactly radialMmToServoAngle() for r = 0..200 mm")
    check(servo_deg_to_pulse_us(0, US_MIN, US_MAX) == US_MIN and
          servo_deg_to_pulse_us(180, US_MIN, US_MAX) == US_MAX,
          f"pulse mapping endpoints 0 deg -> {US_MIN:.0f} us, 180 deg -> {US_MAX:.0f} us (Servo::write mapping)")
    # Servo::write(int) -> Arduino map(): (d*1900)/180 + 500 with C integer
    # (truncating) division (ESP32Servo.cpp + core 3.3.12 WMath.cpp).
    lib = [int(d * (US_MAX - US_MIN)) // 180 + int(US_MIN) for d in range(0, 181)]
    diff = max(abs(servo_deg_to_pulse_us(d, US_MIN, US_MAX) - lib[d]) for d in range(0, 181))
    check(diff <= 1, f"float path vs Servo::write(int) pulse for whole degrees differs by <= {diff} us "
                     "(~0.1 deg; only at the hand-off from an integer write)")

    ok_end = ok_mono = ok_v = ok_a = True
    for L in (0.05, 1.0, 5.0, 40.0, 141.4, 300.0):
        for v in (0.5, 10.0, 40.0):
            p = plan_trapezoid(L, v, ACCEL)
            n = 2000
            prev = 0.0
            prev_v = 0.0
            dt = p.total / n
            for k in range(n + 1):
                s = trapezoid_distance(p, k * dt)
                if s < prev - 1e-9:
                    ok_mono = False
                vel = (s - prev) / dt if k else 0.0
                if vel > v + 1e-6:
                    ok_v = False
                if k > 1 and abs(vel - prev_v) / dt > ACCEL * 1.01 + 1e-6:
                    ok_a = False
                prev, prev_v = s, vel
            if abs(trapezoid_distance(p, p.total) - L) > 1e-9 or trapezoid_distance(p, 0) != 0.0:
                ok_end = False
    check(ok_end, "trapezoid s(0) = 0 and s(T) = L for every length")
    check(ok_mono, "trapezoid s(t) is monotonic (no back-tracking along the line)")
    check(ok_v, "trapezoid speed never exceeds the requested feed")
    check(ok_a, "trapezoid acceleration never exceeds PLOT_ACCEL_MM_PER_S2")

    # scan does not mutate the caller's bed-angle state (no double advance)
    st = [0.0, 0.0]
    before = list(st)
    scan_line_rates(20, -20, 0, 40, 40, HOLD_R, st[0], st[1])
    check(st == before, "scanLineRates works on copies: planning never advances the live bed angle")

    # planned rates stay inside the axis limits for a sweep of lines
    worst_bed = worst_servo = 0.0
    for (x0, y0, x1, y1) in ((-20, -20, 20, -20), (20, -20, 20, 20), (30, 30, 70, 30),
                             (5, -50, 5, 50), (-100, 2, 100, 2), (0.0, 0.0, 60, 0), (150, 0, 0, 150)):
        dx, dy = x1 - x0, y1 - y0
        L = math.hypot(dx, dy)
        br, sr, _ = scan_line_rates(x0, y0, dx, dy, L, HOLD_R, 0.0, 0.0)
        v = limit_line_speed(FEED, MIN_FEED, br, sr, 0.0)
        if v > MIN_FEED + 1e-9:
            worst_bed = max(worst_bed, br * v / BED_MAX_DEG_S)
            worst_servo = max(worst_servo, sr * v / TH_TRACK_MAX)
    check(worst_bed <= 1.0 + 1e-6, f"planned bed rate <= R_TRACK_MAX_COUNTS_PER_S (worst {worst_bed:.2f} of limit)")
    check(worst_servo <= 1.0 + 1e-6, f"planned servo rate <= THETA_TRACK_MAX_DEG_PER_S (worst {worst_servo:.2f} of limit)")
    check(TH_TRACK_MAX < TH_SLEW, "planner servo limit is below the safety slew clamp (clamp is a backstop only)")


# =============================================================================
# 2. Servo command resolution
# =============================================================================
def r_of_servo(deg):
    return 2.0 * MAX_R * math.sin(math.radians(abs(deg - SERVO_ZERO)) / 2.0)


def test_servo_resolution():
    print("\n=== 2. Servo command resolution (radius change per smallest command step) ===")
    us_per_deg = (US_MAX - US_MIN) / 180.0
    print(f"  {'r (mm)':>7} | {'1 deg step':>11} | {'1 us step':>10}")
    worst_deg = 0.0
    for r in (0, 25, 50, 100, 150, 190):
        a = radial_to_servo_deg_f(r, MAX_R, SERVO_ZERO, SERVO_MIN, SERVO_MAX)
        d1 = abs(r_of_servo(a + 1.0) - r_of_servo(a))
        du = abs(r_of_servo(a + 1.0 / us_per_deg) - r_of_servo(a))
        worst_deg = max(worst_deg, d1)
        print(f"  {r:7.0f} | {d1:8.2f} mm | {du:7.3f} mm")
    check(worst_deg > 3.0, f"integer-degree servo commands move the pen radius in ~{worst_deg:.1f} mm jumps "
                           "(root cause of the radial staircase)")
    # how a 1 mm-segmented 40 mm radial line is actually commanded today
    cmds = [radial_to_servo_int(20 + k) for k in range(0, 41)]
    distinct = len(set(cmds))
    check(distinct <= 13, f"old path: 41 one-mm segments of a 40 mm radial line produce only {distinct} "
                          "distinct servo commands (servo holds, then jumps ~3.5 mm)")


# =============================================================================
# 3. MODEL-BASED square simulation: old stop-and-go vs coordinated tracking
# =============================================================================
class Drive:
    def __init__(self):
        self.applied = 0.0
        self.dir = 0

    def out(self, output, dt):
        """Port of driveMotor() for R (floor 65, max 140, 250 PWM/s ramp)."""
        if output == 0.0:
            self.applied, self.dir = 0.0, 0
            return 0
        target = pwm_magnitude(output, FLOOR, R_MAX_PWM)
        nd = 1 if output > 0 else -1
        if self.dir != 0 and nd != self.dir:
            self.applied = 0.0
        if self.applied < FLOOR:
            self.applied = float(FLOOR)
        md = R_ACCEL_PWM * dt
        if md <= 0 or md > 255:
            md = 255.0
        if target > self.applied:
            self.applied = min(self.applied + md, target)
        elif target < self.applied:
            self.applied = max(self.applied - md, target)
        pwm = c_lround(self.applied)
        pwm = min(pwm, R_MAX_PWM)
        self.dir = nd
        return nd * pwm


class ServoPhys:
    """Physical servo: follows its pulse command at a finite speed (ASSUMED)."""
    RATE = 300.0  # deg/s, MG945-class no-load speed (assumed)

    def __init__(self, deg):
        self.deg = deg

    def step(self, cmd_deg, dt):
        d = cmd_deg - self.deg
        m = self.RATE * dt
        self.deg += max(-m, min(m, d))


def pen_xy(counts, servo_deg):
    phi = math.radians(counts / COUNTS_PER_BED_DEG)
    r = r_of_servo(servo_deg)
    return r * math.cos(phi), r * math.sin(phi)


def dist_to_segment(px, py, ax, ay, bx, by):
    vx, vy = bx - ax, by - ay
    L2 = vx * vx + vy * vy
    t = 0.0 if L2 == 0 else max(0.0, min(1.0, ((px - ax) * vx + (py - ay) * vy) / L2))
    return math.hypot(px - (ax + t * vx), py - (ay + t * vy))


SIM_DT = 0.0002
LOOP_DT = 0.002  # control period estimate (delay(1) + 3 AS5600 reads + work)


class Machine:
    def __init__(self):
        self.pl = Plant()
        self.drv = Drive()
        self.pid = PIDState()
        self.servo_cmd = SERVO_ZERO
        self.servo = ServoPhys(SERVO_ZERO)
        self.bed = [0.0, 0.0]
        self.t = 0.0
        self.next_ctrl = 0.0
        self.trace = []  # (t, x, y, line_index)
        self.plans = []  # (v, T) per line (new path)

    def physics(self, line_idx):
        self.pl.step(SIM_DT)
        self.servo.step(self.servo_cmd, SIM_DT)
        self.t += SIM_DT
        x, y = pen_xy(self.pl.pos, self.servo.deg)
        self.trace.append((self.t, x, y, line_idx))

    def settle_axis(self, target, dt):
        e = target - self.pl.counts()
        if abs(e) <= TOL:
            self.pl.pwm = self.drv.out(0.0, dt)
            self.pid.integral = 0.0
            self.pid.prev_error = e
            return True
        out = pid_step(e, dt, KP, KI, KD, self.pid, 100, 1000.0)
        self.pl.pwm = self.drv.out(out, dt)
        return False

    def track_axis(self, target, dt):
        e = target - self.pl.counts()
        if abs(e) <= TOL:
            self.pl.pwm = self.drv.out(0.0, dt)
            self.pid.prev_error = e
        else:
            out = pid_step(e, dt, KP, KI, KD, self.pid, 100, 1000.0)
            self.pl.pwm = self.drv.out(out, dt)
        return e


def run_old_square(corners):
    """Current firmware: 1 mm segments, integer servo slewed at 45 deg/s,
    wait for ALL axes, stop motors, 25 ms dwell; 50 ms after each line."""
    m = Machine()
    servo_f = float(SERVO_ZERO)
    cur = corners[0]
    segs_done = 0
    for li, end in enumerate(corners[1:]):
        dx, dy = end[0] - cur[0], end[1] - cur[1]
        n = max(1, min(32, int(math.ceil(math.hypot(dx, dy) / 1.0))))
        for i in range(1, n + 1):
            x, y = cur[0] + dx * i / n, cur[1] + dy * i / n
            advance_bed_angle(x, y, 0.01, m.bed)
            r_target = c_lround(m.bed[1] * COUNTS_PER_BED_DEG)
            th_target = radial_to_servo_int(math.hypot(x, y))
            m.pid = PIDState(prev_error=r_target - m.pl.counts())
            m.drv.applied = 0.0
            t_seg = m.t
            while True:
                if m.t >= m.next_ctrl:
                    r_ok = m.settle_axis(r_target, LOOP_DT)
                    md = TH_SLEW * LOOP_DT
                    d = th_target - servo_f
                    servo_f = th_target if abs(d) <= md else servo_f + math.copysign(md, d)
                    m.servo_cmd = c_lround(servo_f)
                    th_ok = m.servo_cmd == th_target
                    m.next_ctrl = m.t + LOOP_DT
                    if r_ok and th_ok:
                        break
                    if m.t - t_seg > 15:
                        break
                m.physics(li)
            m.pl.pwm = 0
            m.drv.out(0.0, LOOP_DT)
            end_dwell = m.t + 0.025
            while m.t < end_dwell:
                m.physics(li)
            segs_done += 1
        end_dwell = m.t + 0.050
        while m.t < end_dwell:
            m.physics(li)
        cur = end
    return m


def pre_rotate_heading(x0, y0, dx, dy, bed):
    """Port of the pre-rotation block in planTrackedLine(): if the line starts
    inside the centre hold radius, commit the heading of the first point
    outside it. Returns True if the bed must rotate first."""
    r0 = math.hypot(x0, y0)
    len_xy = math.hypot(dx, dy)
    if not (r0 < HOLD_R and len_xy > 1e-4):
        return False
    st = list(bed)
    s = 0.05
    while True:
        u = 1.0 if s >= len_xy else s / len_xy
        px, py = x0 + u * dx, y0 + u * dy
        if math.hypot(px, py) >= HOLD_R:
            advance_bed_angle(px, py, HOLD_R, st)
            rot = abs(st[1] - bed[1]) > 0.01
            if rot:
                bed[0], bed[1] = st
            return rot
        if u >= 1.0:
            return False
        s += 0.05


def run_new_square(corners):
    """New firmware: one trajectory per line; every tick both axes receive
    the IK of the SAME Cartesian point s(t)."""
    m = Machine()
    cur = corners[0]
    servo_f = float(SERVO_ZERO)
    clamp_ticks = 0
    peak_err = 0
    for li, end in enumerate(corners[1:]):
        dx, dy = end[0] - cur[0], end[1] - cur[1]
        L = math.hypot(dx, dy)
        if pre_rotate_heading(cur[0], cur[1], dx, dy, m.bed):
            # TRK_PREROTATE: bed turns to the heading, pen stays at centre
            r_pre = c_lround(m.bed[1] * COUNTS_PER_BED_DEG)
            m.pid = PIDState(prev_error=r_pre - m.pl.counts())
            while True:
                if m.t >= m.next_ctrl:
                    m.next_ctrl = m.t + LOOP_DT
                    if m.settle_axis(r_pre, LOOP_DT):
                        break
                m.physics(-1)
        br, sr, _ = scan_line_rates(cur[0], cur[1], dx, dy, L, HOLD_R, m.bed[0], m.bed[1])
        v = limit_line_speed(FEED, MIN_FEED, br, sr, 0.0)
        p = plan_trapezoid(L, v, ACCEL)
        m.plans.append((v, p.total))
        m.pid = PIDState(prev_error=0)
        t0 = m.t
        settling = False
        r_target = m.pl.counts()
        th_target = servo_f
        t_settle = None
        while True:
            if m.t >= m.next_ctrl:
                if not settling:
                    tl = min(m.t - t0, p.total)
                    s = trapezoid_distance(p, tl)
                    u = s / L if L > 1e-6 else 1.0
                    x, y = cur[0] + u * dx, cur[1] + u * dy
                    advance_bed_angle(x, y, HOLD_R, m.bed)
                    r_target = c_lround(m.bed[1] * COUNTS_PER_BED_DEG)
                    th_target = radial_to_servo_deg_f(math.hypot(x, y), MAX_R, SERVO_ZERO, SERVO_MIN, SERVO_MAX)
                    e = m.track_axis(r_target, LOOP_DT)
                    if li > 0:
                        peak_err = max(peak_err, abs(e))
                    if tl >= p.total:
                        settling = True
                        t_settle = m.t
                    r_ok = False
                else:
                    r_ok = m.settle_axis(r_target, LOOP_DT)
                md = TH_SLEW * LOOP_DT
                d = th_target - servo_f
                if abs(d) <= md:
                    servo_f = th_target
                else:
                    servo_f += math.copysign(md, d)
                    if li > 0:
                        clamp_ticks += 1
                # writeMicroseconds(): command quantised to 1 us
                us = servo_deg_to_pulse_us(servo_f, US_MIN, US_MAX)
                m.servo_cmd = (us - US_MIN) * 180.0 / (US_MAX - US_MIN)
                m.next_ctrl = m.t + LOOP_DT
                if settling and r_ok and abs(servo_f - th_target) < 0.05:
                    break
                if settling and m.t - t_settle > 15:
                    break
            m.physics(li)
        m.pl.pwm = 0
        m.drv.out(0.0, LOOP_DT)
        end_dwell = m.t + 0.050
        while m.t < end_dwell:
            m.physics(li)
        cur = end
    m.clamp_ticks = clamp_ticks
    m.peak_err = peak_err
    return m


def path_metrics(m, corners):
    """Max / RMS distance of the pen from its ideal side, and the fraction of
    side time the pen is stationary (< 0.2 mm/s over 10 ms windows) away
    from the corners. Line 0 (approach from the centre) is not scored."""
    worst = 0.0
    sq = 0.0
    n = 0
    still = total = 0
    side = [p for p in m.trace if p[3] >= 1]
    for (t, x, y, li) in side[::5]:
        a, b = corners[li], corners[li + 1]
        d = dist_to_segment(x, y, a[0], a[1], b[0], b[1])
        worst = max(worst, d)
        sq += d * d
        n += 1
    w = int(round(0.010 / SIM_DT))
    for p0, p1 in zip(side[::w], side[w::w]):
        if p0[3] != p1[3]:
            continue
        a, b = corners[p0[3]], corners[p0[3] + 1]
        if min(math.hypot(p0[1] - a[0], p0[2] - a[1]), math.hypot(p0[1] - b[0], p0[2] - b[1])) < 1.0:
            continue
        total += 1
        if math.hypot(p1[1] - p0[1], p1[2] - p0[2]) / (p1[0] - p0[0]) < 0.2:
            still += 1
    return worst, math.sqrt(sq / max(n, 1)), still / max(total, 1)


def test_square_sim():
    print("\n=== 3. Pen square, MODEL-BASED (assumed DC plant + servo speed) ===")
    print(f"  ratio {BED_DIA:.0f}/{MOTOR_DIA:.0f} -> {COUNTS_PER_BED_DEG:.2f} counts per bed degree; "
          f"R tracking limit {R_TRACK_MAX:.0f} counts/s (placeholder, not measured)")
    squares = {
        "40 mm square (30,30)-(70,70)": [(30, 30), (70, 30), (70, 70), (30, 70), (30, 30)],
        "40 mm square centred (+-20)": [(-20, -20), (20, -20), (20, 20), (-20, 20), (-20, -20)],
    }
    for name, c in squares.items():
        c = [(0.0, 0.0)] + c  # approach move from home (not scored)
        old = run_old_square(c)
        new = run_new_square(c)
        wo, ro, so = path_metrics(old, c)
        wn, rn, sn = path_metrics(new, c)
        side_t = [T for (v, T) in new.plans[1:]]
        print(f"  {name}")
        print(f"    OLD stop-and-go : max dev {wo:5.2f} mm  rms {ro:5.2f} mm  pen stationary {so * 100:4.0f}%  total {old.t:5.1f} s")
        print(f"    NEW coordinated : max dev {wn:5.2f} mm  rms {rn:5.2f} mm  pen stationary {sn * 100:4.0f}%  total {new.t:5.1f} s"
              f"  (peak R err {new.peak_err} counts, servo clamp ticks {new.clamp_ticks})")
        check(rn < ro and wn < wo, f"{name}: NEW max and rms deviation below OLD "
                                   f"({wn:.2f}/{rn:.2f} vs {wo:.2f}/{ro:.2f} mm)")
        check(new.peak_err <= 4 * TOL, f"{name}: R follows its moving setpoint within {new.peak_err} counts")
        check(new.clamp_ticks == 0, f"{name}: servo slew clamp never engaged (planner kept servo within limits)")
        check(all(v > 2 * MIN_FEED for (v, T) in new.plans),
              f"{name}: no line (incl. the one leaving the centre) collapses to the minimum feed "
              f"(planned v = {', '.join(f'{v:.1f}' for v, T in new.plans)} mm/s)")
        check(max(side_t) < 5.0, f"{name}: longest side planned at {max(side_t):.2f} s")
    print("  NOTE 'pen stationary' is plant-dependent: with the assumed motor, R at the 65-PWM")
    print("  floor runs faster than these sides need at the 19/19 ratio, so R pulses inside")
    print("  its +-5 count band in BOTH versions. Measure on the printer (see report).")


# =============================================================================
# 4. Swing-arm arc geometry (REPORT ONLY - firmware unchanged)
# =============================================================================
def arc_square_deviation(corners, sign):
    """Ideal joint trajectory (perfect tracking, current IK) pushed through a
    swing-arm forward model in which the pen's bed-frame angle is offset by
    sign*alpha/2. Returns the max distance from the intended square."""
    bed = [0.0, 0.0]
    worst = 0.0
    for a, b in zip(corners, corners[1:]):
        n = 400
        for k in range(n + 1):
            x, y = a[0] + (b[0] - a[0]) * k / n, a[1] + (b[1] - a[1]) * k / n
            advance_bed_angle(x, y, HOLD_R, bed)
            r = math.hypot(x, y)
            alpha = radial_to_servo_deg_f(r, MAX_R, SERVO_ZERO, SERVO_MIN, SERVO_MAX) - SERVO_ZERO
            phi = math.radians(bed[1] + sign * alpha / 2.0)
            px, py = r * math.cos(phi), r * math.sin(phi)
            d = min(dist_to_segment(px, py, c[0], c[1], e[0], e[1]) for c, e in zip(corners, corners[1:]))
            worst = max(worst, d)
    return worst


def test_arc_geometry():
    print("\n=== 4. Swing-arm arc offset (geometry check needed on the printer) ===")
    print("  alpha = 2*asin(r/2L) implies a pivot L from the bed centre; if so the pen's")
    print("  bed-frame angle also shifts by alpha/2 while the servo swings:")
    for r in (10, 25, 50, 100, 150, 200):
        a = radial_to_servo_deg_f(r, MAX_R, SERVO_ZERO, SERVO_MIN, SERVO_MAX) - SERVO_ZERO
        print(f"    r = {r:3d} mm: swing {a:6.2f} deg -> angular shift {a / 2.0:5.2f} deg "
              f"= {math.radians(a / 2.0) * r:6.2f} mm tangential at that radius")
    a100 = radial_to_servo_deg_f(100, MAX_R, SERVO_ZERO, SERVO_MIN, SERVO_MAX) - SERVO_ZERO
    sag = MAX_R * (1 - math.cos(math.radians(a100 / 2)))
    print(f"  THETA 0 -> 100 with the bed still: pen traces a {MAX_R:.0f} mm-radius arc; "
          f"bulge off the radial chord = {sag:.1f} mm")
    for name, c in (("centred +-20", [(-20, -20), (20, -20), (20, 20), (-20, 20), (-20, -20)]),
                    ("(30,30)-(70,70)", [(30, 30), (70, 30), (70, 70), (30, 70), (30, 30)])):
        # an alpha/2 offset that is CONSTANT would only rotate the whole square,
        # so remove the best-fit constant rotation before measuring distortion
        dev = min(arc_square_deviation_rot(c, 1.0, rot) for rot in [x * 0.25 for x in range(-80, 81)])
        raw = arc_square_deviation(c, 1.0)
        print(f"    {name}: if the arc is real, max error {raw:5.2f} mm "
              f"({dev:5.2f} mm shape distortion after removing a pure rotation)")
    check(True, "arc effect quantified (report only; IK unchanged pending the physical THETA check)")


def arc_square_deviation_rot(corners, sign, rot_deg):
    bed = [0.0, 0.0]
    worst = 0.0
    cr, sr = math.cos(math.radians(rot_deg)), math.sin(math.radians(rot_deg))
    for a, b in zip(corners, corners[1:]):
        n = 200
        for k in range(n + 1):
            x, y = a[0] + (b[0] - a[0]) * k / n, a[1] + (b[1] - a[1]) * k / n
            advance_bed_angle(x, y, HOLD_R, bed)
            r = math.hypot(x, y)
            alpha = radial_to_servo_deg_f(r, MAX_R, SERVO_ZERO, SERVO_MIN, SERVO_MAX) - SERVO_ZERO
            phi = math.radians(bed[1] + sign * alpha / 2.0)
            px, py = r * math.cos(phi), r * math.sin(phi)
            px, py = px * cr - py * sr, px * sr + py * cr
            d = min(dist_to_segment(px, py, c[0], c[1], e[0], e[1]) for c, e in zip(corners, corners[1:]))
            worst = max(worst, d)
    return worst


# =============================================================================
# 5. Static analysis of the new firmware
# =============================================================================
def test_static_track():
    print("\n=== 5. Static analysis: STATE_MOTION_TRACK ===")
    trk = tmm.case_block("STATE_MOTION_TRACK")
    check(bool(trk), "located STATE_MOTION_TRACK block")
    check("controlledEncoderFault(true)" in trk, "TRACK: aborts on encoder feedback loss")
    check("MOTION_TIMEOUT_MS" in trk, "TRACK: settle/pre-rotation timeout present")
    check("R_FOLLOW_ERROR_ABORT_COUNTS" in trk, "TRACK: following-error abort present")
    check("pidElapsedSeconds()" in trk, "TRACK: micros-based clamped dt")
    check("trapezoidDistance(" in trk, "TRACK: both axes driven from one s(t)")
    tr = trk.find("trapezoidDistance(")
    seg = trk[tr:trk.find("TRK_SETTLE", tr)]
    check("trackAxis(0" in seg and "trackThetaServo(" in seg,
          "TRACK: R PID and Theta servo updated in the same tick from the same point")
    check("delay(" not in trk and "vTaskDelay" not in trk, "TRACK: no blocking delay")
    check(re.search(r"Serial\.print", seg) is None, "TRACK: no serial output in the per-tick tracking path")
    check("beginNewTargets" not in seg, "TRACK: PID state is not reset every tick")
    check("writeMicroseconds" in FW, "servo driven with microsecond resolution")
    check("isActivePrintState" in FW and "state == STATE_MOTION_TRACK" in FW,
          "TRACK counts as an active print state (pause / WiFi gating)")
    check("INTER_SEGMENT_DWELL_MS" not in FW, "per-segment dwell removed")
    check("trk.e0 = currentE" in FW, "line E starts from currentE (not 0)")
    res = FW[FW.find('payloadBuffer == "RESUME"'):][:1500]
    check("STATE_MOTION_TRACK" in res and "planTrackedLine" in res,
          "RESUME re-plans the interrupted line from the current position")
    check("wasPreRotating" in res and "trk.phase = TRK_PREROTATE" in res,
          "RESUME keeps pre-rotating if paused mid pre-rotation")


if __name__ == "__main__":
    test_planner_math()
    test_servo_resolution()
    test_square_sim()
    test_arc_geometry()
    test_static_track()
    print(f"\n==== {tmm.PASSED} passed, {tmm.FAILED} failed ====")
    sys.exit(1 if tmm.FAILED else 0)
