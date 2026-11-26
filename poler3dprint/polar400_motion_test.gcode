; ==========================================================
; Cosmic Polar 400 - Motion Test G-code (No Extrusion)
; Kinematics:
;   R     = Rotating build plate / bed angle (degrees)
;   T     = Radial head position / arm reach (mm)
;   Z     = Vertical axis height (mm)
; ==========================================================
G21         ; Set units to millimeters
G90         ; Absolute positioning
G28         ; Home all axes

; --- Test 1: R Axis (Bed Rotation) ---
G1 R10 F300 ; Rotate bed +10 deg at low speed
G1 R0 F300  ; Return bed to 0 deg

; --- Test 2: Theta Axis (Radial Arm Movement) ---
G1 T15 F400 ; Move radial arm outward 15 mm from center
G1 T0 F400  ; Return arm to center (0 mm)

; --- Test 3: Z Axis (Vertical Movement) ---
G1 Z8 F300  ; Move Z up 8 mm
G1 Z0 F300  ; Return Z down to 0 mm

; --- Test 4: Combined R + Theta Movement ---
G1 R10 T15 F300 ; Coordinated move: rotate bed 10 deg + arm outward 15 mm
G1 R0 T0 F300   ; Return bed and arm to home position

; --- Safe Finish ---
G28         ; Return all axes to home
M84         ; Disable stepper/DC motors
