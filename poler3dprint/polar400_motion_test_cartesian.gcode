; ==========================================================
; Cosmic Polar 400 - Cartesian Form for gcodeintoxyzandmqtt.py
; Kinematics mapping in firmware/bridge:
;   Radius r = sqrt(X^2 + Y^2) -> Servo angle (Theta arm)
;   Angle phi = atan2(Y, X)    -> Motor encoder (Bed rotation R)
;   Height Z  = Z              -> Z motor
; ==========================================================
G21         ; Metric units
G90         ; Absolute positioning
G28         ; Home all axes

; --- Test 1: Theta Radial Arm (Outward 15 mm, then Inward) ---
G1 X15 Y0 F400   ; Arm swings outward to r = 15 mm (bed stays at 0 deg)
G1 X0 Y0 F400    ; Arm returns to center r = 0 mm

; --- Test 2: R Bed Rotation (+10 deg swing at 15 mm radius, then return) ---
G1 X15 Y0 F400        ; Position arm at 15 mm radius
G1 X14.77 Y2.60 F300  ; Bed rotates +10 deg (15*cos(10), 15*sin(10))
G1 X15 Y0 F300        ; Bed returns to 0 deg
G1 X0 Y0 F400         ; Arm returns to center

; --- Test 3: Z Axis (Up 8 mm, then Down) ---
G1 Z8 F300       ; Z moves up 8 mm
G1 Z0 F300       ; Z moves back down to 0 mm

; --- Test 4: Combined R + Theta (Outward 15 mm + 10 deg rotation) ---
G1 X14.77 Y2.60 F300  ; Arm moves outward to 15 mm while bed rotates 10 deg
G1 X0 Y0 F300         ; Return to center

; --- Safe Finish ---
G28         ; Home all axes
M84         ; Disable motors
