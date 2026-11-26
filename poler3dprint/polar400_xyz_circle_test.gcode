; ==========================================================
; Cosmic Polar 400 - 20mm Diameter Circle Motion Test (No E)
; Kinematics:
;   Diameter: 20 mm (Radius: 10 mm, centered at X10 Y0)
;   Starting reference: X0 Y0
;   Z: Kept constant at 5 mm during circular motion
; Path:
;   1. Home axes (G28)
;   2. Raise Z to 5 mm
;   3. Approximate 20 mm circle via smooth 24-point linear moves
;   4. Return to X0 Y0 starting point
;   5. Finish safely
; ==========================================================
G21         ; Set units to millimeters
G90         ; Absolute positioning
G28         ; Home all axes

; --- Set constant Z height for circular motion ---
G1 Z0 F300  ; Lift Z to 5 mm

; --- 20 mm Diameter Circle (24 Segments, Constant Z=5) ---
G1 X0.00 Y0.00 F600   ; Start at (0, 0)
G1 X0.34 Y2.59 F600
G1 X1.34 Y5.00 F600
G1 X2.93 Y7.07 F600
G1 X5.00 Y8.66 F600
G1 X7.41 Y9.66 F600
G1 X10.00 Y10.00 F600
G1 X12.59 Y9.66 F600
G1 X15.00 Y8.66 F600
G1 X17.07 Y7.07 F600
G1 X18.66 Y5.00 F600
G1 X19.66 Y2.59 F600
G1 X20.00 Y0.00 F600  ; Opposite edge (Diameter = 20 mm)
G1 X19.66 Y-2.59 F600
G1 X18.66 Y-5.00 F600
G1 X17.07 Y-7.07 F600
G1 X15.00 Y-8.66 F600
G1 X12.59 Y-9.66 F600
G1 X10.00 Y-10.00 F600
G1 X7.41 Y-9.66 F600
G1 X5.00 Y-8.66 F600
G1 X2.93 Y-7.07 F600
G1 X1.34 Y-5.00 F600
G1 X0.34 Y-2.59 F600
G1 X0.00 Y0.00 F600   ; Return to starting point (0, 0)

; --- Safe Finish ---
G1 Z10 F300 ; Lift Z after circular test
G28         ; Return all axes to home
M84         ; Disable motors

