# Poler3DPrint - Polar 3D Printer Firmware, Kinematics & Motion Control Suite

This directory contains the complete modular firmware, kinematics solvers, PID motion controllers, diagnostic suites, and test artifacts for the Cosmic3D Polar 3D printer.

## Directory Structure

- **`cosmic3d-led-test-esp-32_S3/`**:
  - `mk9-as5600pid-implementation.ino`: High-performance closed-loop PID motion engine with AS5600 magnetic rotary encoders, synchronized R/Theta/Z axes, smooth trajectory profiles, and anti-jerk acceleration limits.
  - `MotionMath.h`: Coordinated motion mathematics, feedrate vector scaling, multi-axis interpolation, and kinematic rate limiting.
  - `cosmic3d-led-test-esp-32_S3.ino`: Top-level ESP32-S3 firmware with captive portal, WiFi management, and non-blocking background motion integration.
  - `SDLogger.cpp` / `SDLogger.h`: High-speed binary and CSV logging to onboard microSD for closed-loop telemetry.

- **`skew_rotator_esp32s3/` & `skew_rotator_gui.html`**:
  - `skew_rotator_esp32s3.ino`: Dedicated ESP32-S3 firmware for precision rotary antenna/polarization skew alignment.
  - `skew_rotator_gui.html`: Interactive web-based calibration and manual control interface.

- **`JEST_PID_2M/` & `BEDMANUALJOG/`**:
  - Multi-motor PID tuning routines and manual bed jog firmware for hardware calibration and staging.

- **`tests/` & Reports**:
  - `COORDINATED_MOTION_REPORT.md`: Comprehensive engineering report on coordinated trajectory generation, multi-axis synchronization, and velocity profiling.
  - `R_AXIS_INVESTIGATION_REPORT.md`: Root-cause diagnosis and correction documentation for R-axis positional stability.
  - `TEST_RESULTS.csv`: Empirical benchmark data.
  - `test_motion_math.py` & `test_coordinated_motion.py`: Full simulation and mathematical verification suites.

- **`polar400_*.gcode`**:
  - Test print paths, square tests, circle tests, and linear calibration trajectories specifically mapped for polar coordinate kinematics.

- **CAD & Mechanical Exports**:
  - `cad_export/`, `exports_csd_revA/`, `exports_ku_band_feed_horn/`: Validated STEP and STL mechanical assembly exports.
