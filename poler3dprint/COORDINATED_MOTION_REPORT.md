# Cosmic Polar 400 — R–Theta synchronization fix (2D pen plotting)

Files: `cosmic3d-led-test-esp-32_S3/mk9-as5600pid-implementation.ino`, `cosmic3d-led-test-esp-32_S3/MotionMath.h`, `tests/test_coordinated_motion.py` (new), `tests/test_motion_math.py` (one assertion updated).

## 1. Root cause of the stepping

**Your hypothesis was close, but not quite right. The axes were not strictly sequential. They were unsynchronized stop-and-go.** R, Z, E and Theta were all updated in the same `STATE_MOTION_PID` pass, so no axis waited for another to *start*. The stepping came from four things together:

| # | Cause | Where (old code) | Effect on the pen |
|---|---|---|---|
| 1 | **Integer-degree servo commands.** `radialMmToServoAngle()` returns `int` and `servo.write(int)` has 1° resolution. On this swing arm, 1° moves the radius by **3.1–3.5 mm**. A 40 mm radial line split into 41 one-mm segments produced only **12 distinct servo commands**. | `radialMmToServoAngle`, `updateThetaServo`, `setThetaServoAngle` | The servo holds still for ~3 segments while the bed keeps rotating, then jumps ~3.5 mm. That is the "servo moves, bed moves, servo moves" staircase you saw. |
| 2 | **Point-to-point segments with no shared timeline.** Each 1 mm segment issued final R and Theta targets independently. `beginNewTargets()` reset the PID and the PWM ramp every segment. R accelerated from the 65-PWM floor while Theta slewed at 45°/s. | `STATE_MOTION_DWELL` → `calculatePolarIK` → `beginNewTargets` → `STATE_MOTION_PID` | The axes reached their targets at different times, so the path inside each segment was a dogleg, not a line. |
| 3 | **All-axes gate, then a full stop and a dwell.** A segment ended only when R, Z, E *and* Theta had all arrived. Then `stopAllMotorsSilent()` ran, followed by a **25 ms dwell per segment** and 50 ms per line. | `STATE_MOTION_PID`, `INTER_SEGMENT_DWELL_MS` | Every millimetre was stop, wait, restart. |
| 4 | **Per-segment serial output and a segment cap.** About 4 serial lines plus the `[IK]` printf per segment, roughly 10–15 ms of blocking UART at 115200 baud. `MAX_INTERPOLATION_SEGMENTS 32` meant lines longer than 32 mm got segments longer than 1 mm. | `STATE_MOTION_DWELL`, `calculatePolarIK`, `generateCartesianSegments` | Longer pauses, and coarser steps on long sides. |

A smaller related bug: after homing, the servo was physically held at 80° (`servoTheta.write(80)`), but the firmware's tracked angle stayed at 90°. The first line therefore began with a 10° servo slew while the bed was already moving.

## 2. New architecture: one trajectory per line

```
READ_LINE ─► planTrackedLine()            once per line
               • Cartesian line P0→P1, arc length L
               • scan 0.25 mm samples (on COPIES of the bed-angle state):
                 worst-case bed °/mm and servo °/mm
               • v = min(feed, R limit, servo limit, Z limit)
               • trapezoidal s(t), duration T
               • if the line starts at the bed centre: pre-rotate the bed to the
                 line heading first (bed rotation does not move a pen at r≈0)
          ─► startTrackedLine()            PID reset ONCE per line
          ─► STATE_MOTION_TRACK            every loop tick, non-blocking:
               read R/Z/E encoders → fault check
               t = now − t0 ; s = s(t) ; P = P0 + (s/L)(P1−P0)   ← Cartesian
               polarTargetsFor(P) → R counts, servo ° (float), Z, E   ← IK of the SAME point
               trackAxis(R)  trackAxis(Z)  trackAxis(E)  trackThetaServo()   ← same tick
               when t ≥ T → SETTLE: per-axis tolerance stop (as before) → DWELL 50 ms (corner)
```

- **Motion planner**: `planTrackedLine`, `startTrackedLine`, and `s(t)` in `MotionMath.h`. It owns trajectory progress and interpolation.
- **R controller**: unchanged PID (`calculatePID`, the same gains, `driveMotor` with its floor and ramp), run every tick against a moving setpoint. `trackAxis()` is the only difference from `servoAxisToTarget()`. Inside the ±5-count band it releases the motor but **does not clear the integral**, because the integral carries the drive needed to follow a moving target.
- **Theta controller**: `writeServoDegF()` uses `writeMicroseconds()`, about 0.095° per µs (≈0.33 mm). It writes only when the pulse changes and never blocks. The 45°/s slew limiter is kept as a safety clamp, and the planner stays below it at 36°/s. Clamp engagement is counted per line.
- **Time-based**: if the loop stalls briefly (heater ADC reads, MQTT poll), the trajectory stays on time and both axes catch up to the same point. Neither one gets ahead.

### Safety and existing behaviour preserved
- Encoder-fault abort, a 15 s timeout for settle and pre-rotation, and a **new following-error abort** (R more than 4096 counts behind).
- PAUSE and manual jog work as before. **RESUME re-plans the rest of the interrupted line** from the current position, because a time-based trajectory can't simply continue after a pause. A pause during pre-rotation resumes pre-rotating.
- No change to: PID gains, PWM floor and ramp, encoder scaling, the 19/19 ratio, the swing-arm formula, Z homing and Z PID, the serial `R`/`Z`/`THETA` test commands, manual XYZ jog, or MQTT and file handling.

## 3. Before and after

| | Before | After |
|---|---|---|
| Interpolation | 1 mm Cartesian points, each executed as an independent point-to-point move | Continuous Cartesian s(t), with IK evaluated every control tick |
| Axis timing | Each axis at its own speed, segment ends when the last axis arrives | Both axes get the same point at the same time |
| Between points | Motors off, then 25 ms dwell | Nothing. Continuous within a line |
| Servo command | `write(int)`, 1° (~3.5 mm) | `writeMicroseconds`, ~0.1° (~0.33 mm) |
| Speed | Not planned (whatever the motors did) | Planned feed (20 mm/s), reduced only where the bed or servo would exceed its limit |
| Serial in motion loop | ~4 lines per mm | One `[PLAN]` line and one `[LINE]` summary per line |

## 4. Modified files
- `mk9-as5600pid-implementation.ino`
  - Planner constants added; `INTERPOLATION_SEGMENT_MM`, `INTER_SEGMENT_DWELL_MS` and the segment buffer removed.
  - `STATE_MOTION_TRACK` added.
  - `writeServoDegF`, `trackThetaServo`, `polarTargetsFor`, `trackAxis`, `planTrackedLine`, `startTrackedLine` added.
  - `READ_LINE` and `DWELL` rewritten.
  - RESUME re-plan.
  - Servo bookkeeping synced at the end of homing.
  - Servo `attach()` uses the named pulse constants (same 500/2400 values).
- `MotionMath.h`: `radialMmToServoDegF`, `servoDegToPulseUs`, `planTrapezoid`, `trapezoidDistance`, `scanLineRates`, `limitLineSpeed` (pure functions).
- `tests/test_coordinated_motion.py`: new.
- `tests/test_motion_math.py`: one check now looks for `trk.e0 = currentE` (E still starts from currentE).

## 5. Compilation
`arduino-cli compile --fqbn esp32:esp32:esp32s3`, core 3.3.12:

| Build | Flash | RAM |
|---|---|---|
| Baseline (before) | 1,093,844 B (83%) | 85,344 B |
| After | 1,098,128 B (83%, +4.3 KB) | 84,952 B |

Built with `--warnings all`. No new warnings; the only ones are the existing `RGB_BUILTIN`/`RGB_BRIGHTNESS` redefines and the unused `status` variable.

## 6. Tests
`python -I tests/test_coordinated_motion.py` gives **40 passed / 0 failed**. `python -I tests/test_motion_math.py` gives **79 passed / 1 failed**. That failure was there before this change: the test expects the literal `analogWrite(motorPinB2, 100)`, but Z homing already used `Z_HOMING_PWM` (75) before this session. Z homing was not touched.

Off-target results. Sections 1, 2 and 5 are exact. Section 3 is **model-based**: it uses the same assumed DC-motor plant as the R-axis report and an assumed 300°/s servo.

- Planner math: s(0)=0 and s(T)=L, monotonic, speed ≤ feed, acceleration ≤ limit. The float servo mapping rounds exactly to the old integer mapping. For whole degrees, the µs pulse is within 1 µs (~0.1°) of what `Servo::write(int)` emits; checked against the ESP32Servo and core `map()` source, which truncates. Planning never advances the live bed angle. Planned bed and servo rates stay within limits.
- 40 mm pen square, 20 mm/s, deviation from the ideal side:

| Square | Old max / RMS | New max / RMS | New peak R lag |
|---|---|---|---|
| (30,30)–(70,70) | 1.87 / 0.76 mm | 0.75 / 0.38 mm | 7 counts |
| centred ±20 | 1.83 / 0.79 mm | 0.30 / 0.12 mm | 8 counts |

  The servo clamp never engaged. A line leaving the centre runs at full feed thanks to pre-rotation.

  **Total time (model), including the approach move from home:**

  | Square | Old | New |
  |---|---|---|
  | (30,30)–(70,70) | 8.4 s | 12.0 s |
  | centred ±20 | 26.4 s | 14.0 s |

  The old speed was never planned: it was whatever each 1 mm hop and its dwell produced. The new path runs at a planned 20 mm/s, capped where needed. The centred sides run at 15.3 mm/s because `R_TRACK_MAX_COUNTS_PER_S` limits them. Feed (20 mm/s), acceleration (100 mm/s²) and the R limit (500 counts/s) were chosen against the **assumed** plant, so treat them as starting values. Each one is a single named constant.
- Static checks on `STATE_MOTION_TRACK`: fault abort, timeouts, following-error abort, one s(t) feeding both axes in the same tick, no `delay`, no serial output per tick, no per-tick PID reset.

## 7. Needs the printer (pen plotting)

1. **Swing-arm arc check. Do this first, because it decides whether the offset square can be accurate at all.** The formula `α = 2·asin(r/2R)` describes an arm pivoting 200 mm from the bed centre. If that is the real geometry, the pen's angle on the bed also shifts by α/2 as the servo swings: 3.6° at r=25 mm, 7.2° at 50 mm, 14.5° at 100 mm. `calculatePolarIK` uses only `atan2(y,x)`.

   If the arc is real, then even with perfect synchronization (forward model, `test_coordinated_motion.py` §4):

   | Square | Max error | Shape distortion (pure rotation removed) |
   |---|---|---|
   | centred ±20 | 1.4 mm | 0.1 mm |
   | (30,30)–(70,70) | **15 mm** | **3.3 mm** (skew / bowing) |

   **Test**, with no print running and the bed still: send `THETA 0`, then `THETA 50`, then `THETA 100`, marking the pen each time (or lower the pen and let it trace). If the marks lie on a straight radial line, the IK is right. If they follow an arc, the path from r=0 to 100 bulges about **6.4 mm** off the straight chord, and the IK needs an α/2 heading correction. I have **not** changed the kinematics: it needs this evidence, and the sign of the correction depends on the swing direction.
2. **Send `HOME` again after the THETA test.** `THETA` moves the servo without updating the commanded XY, so a print started right after it would begin from a mismatched servo position.
3. **Centred ±20 square first.** The arc effect there is ≤0.1 mm of shape distortion, so this square isolates the synchronization fix. Look for straight sides, sharp corners, no mid-side stops, `servoClamp=0`, and small `pkErrR` in the `[LINE]` log.
4. **Then the (30,30)–(70,70) square.** If step 1 showed an arc, expect a skew of a few mm here from geometry, not from synchronization.
5. **R tracking limit (`R_TRACK_MAX_COUNTS_PER_S = 500`) is a placeholder, not a measurement.** If `pkErrR` stays at about 5–10 counts, the limit can go up. If it reaches tens to hundreds, lower it. Timing an `R 360` move also gives the real speed.
6. **Low-speed R pulsing.** With the 19/19 (1:1) ratio, a 40 mm side needs only about 100–200 motor counts/s. If the motor's speed at the 65-PWM floor is higher than that, R can only advance in small pulses inside its ±5-count (±0.44° bed) band. In the model the pen is stationary 2% of the side time at 20 mm/s, rising to 21% at 10 mm/s. This is a limit of the drive and ratio, not of the planner. If small ripples remain on the bed's tangential motion, the fixes are mechanical or drive-level (the real gear ratio is still an open question).

Known limitation: a line that passes very close to the bed centre (not starting there) needs a near-instant 180° bed flip. The planner slows to `PLOT_MIN_FEED_MM_PER_S` and prints `[WARN passes near centre]`, but the bed may still lag there.
