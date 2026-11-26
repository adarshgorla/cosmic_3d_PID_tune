; ==========================================================
; Cosmic Polar 400 - 100mm Y-Axis Line with Intermediate Waypoints
; Kinematics:
;   10 mm steps along Y (0 -> 100 mm -> 0 mm)
; Path:
;   1. Initialize metric units & absolute positioning
;   2. Home all axes (G28)
;   3. Raise Z to 5 mm (clearance)
;   4. Linear move along Y: 0 -> 100 mm in 10 mm increments
;   5. Return along Y: 100 -> 0 mm in 10 mm increments
;   6. Raise Z & safe finish
; ==========================================================
G21         ; Set units to millimeters
G90         ; Absolute positioning
G28         ; Home all axes

; --- Pre-test Z Clearance ---
G1 Z5 F300  ; Lift Z to 5 mm

; --- Forward Path: Y 0 -> 100 mm (10 mm increments) ---
G1 X0 Y0 F600
G1 X0 Y10 F600
G1 X0 Y20 F600
G1 X0 Y30 F600
G1 X0 Y40 F600
G1 X0 Y50 F600
G1 X0 Y60 F600
G1 X0 Y70 F600
G1 X0 Y80 F600
G1 X0 Y90 F600
G1 X0 Y100 F600

; --- Return Path: Y 100 -> 0 mm (10 mm increments) ---
G1 X0 Y90 F600
G1 X0 Y80 F600
G1 X0 Y70 F600
G1 X0 Y60 F600
G1 X0 Y50 F600
G1 X0 Y40 F600
G1 X0 Y30 F600
G1 X0 Y20 F600
G1 X0 Y10 F600
G1 X0 Y0 F600

; --- Safe Finish ---
G1 Z10 F300 ; Lift Z after test
G28         ; Return all axes to home
M84         ; Disable motors

