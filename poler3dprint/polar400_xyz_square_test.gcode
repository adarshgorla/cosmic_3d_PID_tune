; ==========================================================
; Cosmic Polar 400 - 20mm x 20mm Square Test (1mm Increments)
; Kinematics: 1 mm steps along perimeter (80 waypoints)
; Path:
;   1. Home all axes (G28)
;   2. Raise Z to 5 mm (clearance)
;   3. Trace square in 1 mm steps:
;      Side 1: (0,0) -> (20,0)
;      Side 2: (20,0) -> (20,20)
;      Side 3: (20,20) -> (0,20)
;      Side 4: (0,20) -> (0,0)
;   4. Raise Z to 10 mm & safe finish
; ==========================================================
G21         ; Set units to millimeters
G90         ; Absolute positioning
G28         ; Home all axes

; --- Pre-test Z Clearance ---
G1 Z5 F300  ; Raise Z by 5 mm

; --- Side 1: (0, 0) -> (20, 0) in 1 mm steps ---
G1 X0 Y0 F600
G1 X1 Y0 F600
G1 X2 Y0 F600
G1 X3 Y0 F600
G1 X4 Y0 F600
G1 X5 Y0 F600
G1 X6 Y0 F600
G1 X7 Y0 F600
G1 X8 Y0 F600
G1 X9 Y0 F600
G1 X10 Y0 F600
G1 X11 Y0 F600
G1 X12 Y0 F600
G1 X13 Y0 F600
G1 X14 Y0 F600
G1 X15 Y0 F600
G1 X16 Y0 F600
G1 X17 Y0 F600
G1 X18 Y0 F600
G1 X19 Y0 F600
G1 X20 Y0 F600

; --- Side 2: (20, 0) -> (20, 20) in 1 mm steps ---
G1 X20 Y1 F600
G1 X20 Y2 F600
G1 X20 Y3 F600
G1 X20 Y4 F600
G1 X20 Y5 F600
G1 X20 Y6 F600
G1 X20 Y7 F600
G1 X20 Y8 F600
G1 X20 Y9 F600
G1 X20 Y10 F600
G1 X20 Y11 F600
G1 X20 Y12 F600
G1 X20 Y13 F600
G1 X20 Y14 F600
G1 X20 Y15 F600
G1 X20 Y16 F600
G1 X20 Y17 F600
G1 X20 Y18 F600
G1 X20 Y19 F600
G1 X20 Y20 F600

; --- Side 3: (20, 20) -> (0, 20) in 1 mm steps ---
G1 X19 Y20 F600
G1 X18 Y20 F600
G1 X17 Y20 F600
G1 X16 Y20 F600
G1 X15 Y20 F600
G1 X14 Y20 F600
G1 X13 Y20 F600
G1 X12 Y20 F600
G1 X11 Y20 F600
G1 X10 Y20 F600
G1 X9 Y20 F600
G1 X8 Y20 F600
G1 X7 Y20 F600
G1 X6 Y20 F600
G1 X5 Y20 F600
G1 X4 Y20 F600
G1 X3 Y20 F600
G1 X2 Y20 F600
G1 X1 Y20 F600
G1 X0 Y20 F600

; --- Side 4: (0, 20) -> (0, 0) in 1 mm steps ---
G1 X0 Y19 F600
G1 X0 Y18 F600
G1 X0 Y17 F600
G1 X0 Y16 F600
G1 X0 Y15 F600
G1 X0 Y14 F600
G1 X0 Y13 F600
G1 X0 Y12 F600
G1 X0 Y11 F600
G1 X0 Y10 F600
G1 X0 Y9 F600
G1 X0 Y8 F600
G1 X0 Y7 F600
G1 X0 Y6 F600
G1 X0 Y5 F600
G1 X0 Y4 F600
G1 X0 Y3 F600
G1 X0 Y2 F600
G1 X0 Y1 F600
G1 X0 Y0 F600

; --- Post-test Z Lift ---
G1 Z10 F300 ; Raise Z by another 5 mm (to 10 mm height)

; --- Safe Finish ---
G28         ; Return all axes to home
M84         ; Disable motors
