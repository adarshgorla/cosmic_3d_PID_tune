# Cosmic Polar 400 — R-Axis Investigation: JEST_PID_2M (works) vs mk9 production firmware

Files compared:
- Reference: `JEST_PID_2M/JEST_PID_2M.ino`
- Production: `cosmic3d-led-test-esp-32_S3/mk9-as5600pid-implementation.ino`, plus `cosmic3d-led-test-esp-32_S3.ino` and `SDLogger.cpp`

"orig L###" is a line number in the production file as it was before this change (the working tree at the start of the session, including your uncommitted gain edits).

---

## A. Root cause summary

> **Check this first on the printer:** in `JEST_PID_2M`, the `Z` command is an alias for motor B (pins 16/15, channel 1). Production and BEDMANUALJOG treat that motor as the **bed (R)**. Run JEST `Z1000` and confirm the bed rotates. The sign-chain conclusion below assumes it does.

**The PID maths is not the problem, and neither are the R direction signs.** The proportional, integral and derivative formulas are the same as the reference. The production R axis uses the same physical motor and encoder as reference motor B: pins 16/15 on TCA channel 1, which BEDMANUALJOG also uses as `BED_MOTOR = 1`. Production flips the H-bridge polarity and also drops the encoder inversion. The two flips cancel, so positive PID output still increases the count in both sketches (section E, Test 2).

**The difference is everything around the PID.** The reference is a tight loop: read 4 encoders, run PID per motor, stop each motor that is within tolerance, and print every 500 ms. Production wraps the same maths in a state machine with six confirmed bugs. Together they explain why R misses its target, hunts and oscillates.

| # | Confirmed bug (production) | Effect on R |
|---|---|---|
| 1 | **Motors were not stopped when the target was reached.** `STATE_MOTION_PID` went to `STATE_MOTION_DWELL` without calling `driveMotor(…,0)`, so the last PWM (≥ 65) stayed applied for the 50 ms dwell. The serial `R` command takes the same path. (orig L1879-1882) | R coasts past every target. In the model, a 90° move ends 300-390 counts off. Each print segment starts from an overshoot. |
| 2 | **All axes were driven until all axes were in tolerance.** Combined with the 65-PWM floor, any axis already in its ±5-count window was kicked out again with at least 65 PWM. The reference stops each motor individually. (orig L1879-1886, L1628-1638) | R hunts around its target whenever Z or E is still moving, or never settles. |
| 3 | **The PID loop was throttled by serial output.** Each iteration printed about 156 characters: three `Serial.printf` calls. At 115200 baud that is about 13.5 ms, so the loop ran at about 70 Hz against roughly 1 kHz in the reference. Each sample also ran an SD write/flush on the motion core (`sdLoggerProcess()`, orig L1915). (orig L1868-1875) | With the 65 floor, R moves far more than the 11-count window between samples, so it can't land in tolerance. Long and jittery dt also corrupts the D term. |
| 4 | **Integral windup.** The integral booted at 100 on every axis and integrated during the whole move (no active zone), clamped at ±1000. With Ki 0.18 that is up to 180 PWM of windup. The serial `R` command also left `integral`, `prevError` and `lastTimePID` stale, so its first dt could be many seconds. (orig L190, L1054-1056, L1325-1332) | The first R command after boot saturates I immediately. Large moves overshoot by hundreds of counts while the integral unwinds. |
| 5 | **Derivative kick at the start of every segment.** `prevError` was reset to 0 and `lastTimePID` was reset immediately before the first PID step, so dt was about 1 ms and D = 0.35·e/0.001. For a 13-count segment that gives an output of 4602, i.e. full 255 PWM. (orig L1834-1838) | Every 1 mm segment starts with a full-power jolt. |
| 6 | **A failed I2C read was treated as angle 0.** `readAS5600Register16()` returns 0 on failure and the accumulator used it. A failure while the shaft is near 2048 adds or loses a full **4096-count revolution permanently**. Elsewhere it causes a transient jump of up to 2048 counts. The reference skips failed reads (`readAS5600RawAngle()` returns `false`). (orig L767-781, L826-858) | Sudden R jumps and permanent loss of position. A fuzz test with 5% failures drifted 12 revolutions (Test 1). |

Secondary confirmed issues:

7. **Stale setpoints from the serial test commands.** Homing moves Z to 680 counts but left `setpoint[1] = 0`, so the next `R 90` also drove Z 10 mm down. (orig L1699-1741, L1325-1347)
8. **E gated R/Z completion, and every line reset E.** `generateCartesianSegments()` was called with `startE = 0.0f`, so each line's first segment pulled E back toward 0. (orig L1782-1784)
9. **No motion timeout.** The reference has 15 s. Production could hunt or hang forever, for example with a missing encoder.
10. **Blocking work while motors were energised.** `tryConnectWiFi()` (up to 9 s), `mqttReconnect()` (up to 2 s) and `checkAllEncoders()` (every 30 s) were gated only on `isPrinterActive()`. That excludes manual jogs and homing. During those calls the last PWM was held open-loop.
11. **Bed spin at the centre.** At r = 0, `atan2(0,0) = 0` snapped the bed toward 0° (up to 180°) for no positional benefit. (orig L306-321)

### Not root causes (verified)

- **PWM generation.** Both sketches use `analogWrite` at 1 kHz, 8-bit. ESP32Servo 3.2.1 on the S3 uses MCPWM for the servo (`ESP32PWM pwm{false}`), and core 3.3.12 picks LEDC timers by frequency, so the servo can't share a channel or timer with the motors.
- **Wraparound arithmetic.** It is identical to the reference.
- **R/Z sign chains.** Both are correct (section E).

### Open item: you decided to keep 19/19 for now

`R_MOTOR_PULLEY_DIAMETER_MM = 19` and `R_BED_DIAMETER_MM = 19` give a 1:1 bed-to-motor ratio, so `R 90` commands 1024 motor counts. Other sources disagree:

| Source | R constants | Ratio |
|---|---|---|
| `cosmic3d_poler/Config.h`, `TEST_RESULTS.csv`, `test_pid_and_dynamics` | 401 / 19 | 21.1:1 (240.13 counts per bed degree) |
| `BEDMANUALJOG` | 26.2 mm motor pulley | — |

If the bed is belt-driven, the bed moves 1/ratio of the commanded angle. Run the BEDMANUALJOG calibration and set the constants from `COUNTS_PER_BED_ROTATION`. Both `bedAngleToMotorCounts()` and `captureAndLogMotion()` read the same two constants.

### Open item: swing-arm compensation (reported, not implemented, as you chose)

`radialMmToServoAngle()` uses chord geometry, α = 2·asin(r/2R): the nozzle on an arm of length R = 200 pivoting at distance R from the bed centre. In that geometry the nozzle's polar angle about the bed centre changes with α. `TEST_RESULTS.csv` reflects this: all 22 rows match the following within 2 counts, using 401/19 and holding the previous angle at r = 0:

`bed = atan2(y,x) + 90° + α/2`

For example, (50,0): 90 + 7.18 = 97.18° × 240.13 = 23336 counts.

Production uses plain `atan2(y,x)`. With varying radius, prints are twisted by α/2: 1.4° at r = 10 mm, 14.5° at r = 100 mm, 30° at r = 200 mm. The sign and offset depend on the physical swing and rotation directions and can't be determined from software. Verify on the printer first: print a radial line and check whether it comes out curved.

---

## B. Difference matrix

| Subsystem | Working PID test (JEST) | Production (before) | Difference | Impact | Classification |
|---|---|---|---|---|---|
| Encoder reading | `readAS5600RawAngle(&a)` returns `bool`; masked & 0x0FFF | `readRawAngle()` returns 0 on failure; not masked | Failure is indistinguishable from angle 0 | Phantom jumps; permanent ±4096 errors | **Confirmed bug (#6)** — fixed |
| Encoder accumulation | `count += diff*dir`; `encoderAngleValid[]` baseline | Same, via `rawAccumulator/GEAR_RATIO` (=1); no validity flag | No baseline validity; failed init read became a 0 baseline | First sample could jump up to 2048 | **Confirmed bug** — fixed |
| Wraparound | ±2048 fold | Identical; the "spurious jump" check is unreachable | None functional | — | No issue |
| Encoder direction | Motor B (16/15, ch1) inverted | Index 1 (Z = 14/7, ch0) inverted; R not inverted | Inversion moved to the other motor | Cancels with the pin swap (see Motor pin mapping) | Intentional / no issue (verified) |
| Motor pin mapping | +output: pin[0]=0, pin[1]=PWM; B={16,15}, A={14,7} | +output: pin1=PWM, pin2=0; R={16,15}, Z={14,7} | H-bridge polarity reversed on both | Sign chain is still negative feedback on both axes | Intentional / no issue |
| PWM generation | `analogWrite` 1 kHz, 8 bit | Same; servo on MCPWM | None | — | No issue |
| PID calculation | P+I+D; integral only within ±100 counts, ±1500 clamp | P+I+D; always integrates, ±1000 clamp, boots at 100 | Windup | Overshoot, slow settling | **Confirmed bug (#4)** — R zone 100, boot 0; Z/E unchanged |
| PID timing | ~1 kHz, prints every 500 ms | ~70 Hz (156 chars/iter) + SD writes on core 1; `millis()` dt | ~14× slower, jittery | Cannot land in ±5 counts | **Confirmed bug (#3)** — fixed |
| Derivative | Large first dt hides the kick (accidentally) | `prevError=0` + dt≈1 ms | Kick at each segment | Full-PWM jolt per segment | **Confirmed bug (#5)** — bumpless |
| Minimum PWM | 45 | 65 (E 190) | Higher floor | Larger limit-cycle risk | Potential risk — **not changed** (load-dependent) |
| Maximum PWM | 160 | 255 | Higher | Faster approach / more overshoot | Potential risk — **not changed** (load-dependent) |
| Tolerance / stop | Per-motor stop and PID reset in ±5 | Drives all axes until all are in ±5 | Arrived axes re-kicked | Hunting | **Confirmed bug (#2)** — fixed |
| Motor stopping at reach | `stopAllMotors()` | Not stopped before 50 ms DWELL | Coast | Overshoot every move | **Confirmed bug (#1)** — fixed |
| Target generation | Direct counts from serial | IK → setpoint; serial `R`/`Z` left other setpoints and PID state stale | Stale state | Unexpected Z motion, windup | **Confirmed bug (#4, #7)** — fixed |
| Gear ratio | n/a (counts) | 19/19 = 1:1 | Other sources say 401/19 or 26.2 mm | Bed may move 1/21 of commanded | **Probable bug** — kept per your choice |
| Coordinate conversion | n/a | `atan2` + shortest-step accumulation; absolute rounding | Centre snap; no swing-arm term | Needless spin at r=0; α/2 twist | Centre: **confirmed**, fixed. Swing: **probable**, reported |
| Interpolation | n/a | 1 mm segments (max 32/line), 50 ms dwell; E from 0 | E reset per line | E stalls segment completion | **Confirmed bug (#8)** — fixed. Segment clamp: risk |
| Homing | n/a | R bypassed (zero here); Z seeks limit; failed reads became baseline 0 | Phantom baseline; setpoints not synced | Jump; Z moved by `R` | **Confirmed** — fixed |
| Position init | Read, then `valid=true` | Read without validity | as above | as above | Fixed |
| Safety | 15 s timeout, range limits | None for encoder loss or timeout | Missing | Hang or open-loop drive | **Confirmed (#9)** — timeout + feedback-loss abort added |
| Blocking ops | None | WiFi 9 s / MQTT 2 s / diagnostics during jog & homing | Open-loop PWM hold | Run-away moves | **Confirmed (#10)** — `isMotionBusy()` gate |

---

## C. Modified files

| File | Change |
|---|---|
| `cosmic3d-led-test-esp-32_S3/mk9-as5600pid-implementation.ino` | All fixes below. Architecture, state machine, MQTT/SD/heater features and your gains are unchanged. |
| `cosmic3d-led-test-esp-32_S3/MotionMath.h` (new) | Pure helpers used by the firmware: `as5600WrapDelta`, `encoderTrackSample`, `pidStep`, `pwmMagnitude`, `bedDegToMotorCounts`, `advanceBedAngle`. |
| `cosmic3d-led-test-esp-32_S3/cosmic3d-led-test-esp-32_S3.ino` | WiFi retry gated on `isMotionBusy()` instead of `isPrinterActive()`. |
| `tests/test_motion_math.py` (new) | Validation suite (section E). |

Not touched: `JEST_PID_2M.ino`, `SDLogger.*`, the `.bak` file, your uncommitted Kp/Ki/Kd edits. Nothing was committed.

---

## D. Technical changes (before → after)

1. **Encoder read and accumulation** (`updateEncoderFromAS5600`, `readRawAngleChecked`, `baselineEncoder`)
   - Before: a failed read was used as angle 0, and `lastAngle` was advanced to it.
   - After: a failed read is skipped and leaves `lastAngle` untouched.
   - After 5 consecutive failures the axis sets `encoderFault[]`, motion aborts, and the next good read re-baselines with no jump.
   - Axes whose encoder wasn't found at init behave as before (count frozen). R or Z without feedback now refuses closed-loop motion instead of driving open-loop.
2. **PID** (`calculatePID` → `pidStep`)
   - Same formula.
   - R only: integral active zone of 100 counts, as in the reference.
   - Integral boots at 0.
   - dt comes from `micros()` and is clamped to 0.2–50 ms.
   - `resetAxisPID()` is bumpless: `prevError = current error`.
   - Z and E keep always-integrate and the same clamp.
3. **Per-axis servo** (`servoAxisToTarget`): an axis within ±5 counts is stopped and its PID reset while the others continue, as in the reference `executeMotionControl()`.
4. **Stop before dwell**: `stopAllMotorsSilent()` runs when all axes are reached, before `STATE_MOTION_DWELL`.
5. **Loop rate**
   - In-motion status is limited to one line per 250 ms.
   - The `sdLoggerProcess()` call on core 1 is removed; the core-0 logger task already services the queue.
   - Per-loop "motors stopped" prints in PAUSED and MANUAL are removed.
   - The IK debug output is now one readable line per segment (it used to print two unlabelled numbers run together).
6. **Serial `R <deg>` / `Z <mm>`** (`startDirectAxisMove`)
   - Refreshes the encoders, holds the other axes at their current position, and resets the PID.
   - Returns to IDLE when the target is reached.
   - Refused during an active or paused print, or when feedback is invalid.
7. **Supervision**
   - 15 s timeout in `MOTION_PID`, `MANUAL_XYZ` and `HOMING_STANDOFF` → `abortMotion()`, which stops, closes the file, goes IDLE and logs.
   - Encoder-loss abort in the same states.
   - RESUME re-arms the timeout and PID history.
8. **Homing**: encoders re-baselined with the checked read; `setpoint[]` synced to the homed position.
9. **Kinematics**: `advanceBedAngle()` holds the bed angle for r < 0.01 mm. Otherwise it gives exactly the old atan2 and shortest-step result.
10. **E interpolation**: starts from `currentE`, not `0.0f`.
11. **Blocking ops**: `isMotionBusy()` is true in print states, homing states, or whenever any motor PWM ≠ 0. It gates WiFi retry, MQTT reconnect and the 30 s diagnostics.

R calculation (unchanged, single call site): `counts = lround(bedDeg/360 × (R_BED/R_MOTOR) × 4096)`. With the current 19/19 constants, 1° → 11, 90° → 1024 and 360° → 4096 counts.

### Shared changes that alter Z behaviour

These are listed explicitly because Z was already working.
- Z within tolerance is now stopped while R is still moving (previously it was kept being driven).
- No derivative kick at segment start or at the standoff start. For the standoff this is moot, since P alone saturates.
- dt uses `micros()`, clamped to 50 ms.
- 15 s timeout on the Z standoff.
- Encoder-loss abort.
- Homing sets `setpoint[1] = 680`.

Z pins, inversion, gains, floor, integral law, counts/mm, homing seek direction and standoff target are byte-identical (checked by tests).

---

## E. Validation report

| Check | Result |
|---|---|
| Baseline compile (before changes), `esp32:esp32:esp32s3`, core 3.3.12, arduino-cli 1.2.0 | ✅ 1,091,428 B flash (83%) |
| Compile after changes (same configuration) | ✅ 1,093,360 B flash (83%, +1,932 B), 85,328 B RAM; no new warnings. The final one-line `as5600Ready` guard in `controlledEncoderFault()` was added after this build and has **not** been compiled. |
| Build configuration | Generic `esp32s3` defaults; the repo has no sketch.yaml. The ~70 Hz old-loop estimate assumes UART at 115200 with CDC On Boot disabled. With native USB CDC and no monitor attached it can be worse. |
| `--warnings all` on touched files | Only warnings that were already there (one unused `status` variable). The `%d`/long printf warnings in the segment print were fixed. |
| `python -I tests/test_motion_math.py` | ✅ 80 passed / 0 failed |

Test coverage (the requested tests 1–8):
1. **Wraparound.** 4090→4094→2→6 gives +4/+4/+4, and the reverse gives −4/−4/−4. Ten revolutions in each direction accumulate exactly. Failure injection: the old logic loses one revolution (+100 becomes −3996) and drifted 12 revolutions under a 5% failure fuzz; the new logic is exact. Fault latch and clean re-baseline also checked.
2. **Direction.** The sign chain of each axis is derived from the working reference wiring. *This assumes the reference wiring is what is installed on the printer.* The ±500 closed-loop check only tests that the controller converges; the model plant moves with the output sign by construction.
3. **Conversion.** Independent arithmetic matches for 0…±1080°. 401/19 reproduces the 21612 counts per 90° used in your Python test.
4. **Accuracy and kinematics.** Short-way crossing of the +X axis, ± moves, repeated targets, 3 laps each way back to exactly 0, no rounding drift, and the centre hold. The old code spun the bed +90° at the centre.
5. **PID (model-based, assumed plant).** In the model, the corrected loop's final error is ≤ 3 counts for steps of ±11 to 4096 counts. The old structure is 33–388 counts off, and it still misses by 44 counts at the faster loop rate. That isolates bug #1 as independent of bug #3. Windup and derivative-kick checks also pass.
6. **Multi-axis.** Per-axis stop, and other axes held during `R` tests. Checked statically.
7. **Safety.** Timeout and feedback-loss abort present in all three closed-loop states; reconnect and diagnostics gated. Checked statically.
8. **Z regression.** Constants and code snippets byte-identical. Z PID arithmetic is identical to the original for the same inputs.

**Requires the physical printer:**
- Every step response and settling result.
- The actual loop rate (measure with a GPIO toggle).
- Physical rotation direction.
- Bed ratio.
- Swing-arm compensation sign.
- Behaviour with Z and R moving together.
- An I2C fault (unplug an encoder while moving).
- Full homing.

---

## F. Remaining risks

1. **Retuning will probably be needed.** The PID now runs at roughly 10–15× the previous rate. Your R gains (4.0 / 0.18 / 0.35) were tuned on the slow loop. Start from the reference motor-B values (4.5 / 0.05 / 0.35) if R is too lively. Retune on hardware; nothing was retuned here.
2. **PWM limits.** The floor of 65 and max of 255 (reference: 45 and 160) were left alone because the bed load differs from the bench test. If R still limit-cycles inside ±5 counts, try lowering the floor toward 45 first, then capping max PWM at 160.
3. **Bed ratio (19/19) and swing-arm α/2** are unverified (section A). If the ratio becomes 401/19, `R 360` is about 86k counts and may exceed the 15 s `MOTION_TIMEOUT_MS`, so re-check the timeout at the same time.
4. **E without an encoder.** Any segment with an E change now aborts after 15 s (previously it hung forever with E at 190 PWM). If E is not closed-loop on your machine, E needs its own handling.
5. **Remaining sources of loop-time jitter:**
   - `runHeaterControl()` blocks about 6.4 ms every 500 ms (64 ADC samples).
   - Setup prints, `enterHybridMode()` and `startSoftAP()` on WiFi loss.
   - Per-segment DWELL prints (motors are stopped then).
6. **Z homing seek has no timeout.** The limit switch is the only exit. This is unchanged and noted.
7. **SD logging.** `sdLoggerFlush()` and `sdLoggerClose()` still call `sdLoggerProcess()` on core 1, so the batch-buffer race is narrowed, not eliminated. With the per-loop core-1 call removed, the idle auto-flush only happens when records arrive. `sdLoggerFlush()` and close still flush. If power is lost while idle, up to about 1 s of log can be lost.
8. **Manual jog during a paused print.** The jog changes `currentX/Y` and the bed angle while `setpoint[]` keeps the old segment target. This existed before the change and was not changed.
9. **Recovering from a feedback fault.** The count re-baselines but loses whatever moved during the outage. Re-home after any `[ENC] … feedback lost`.
