; ==========================================================
; Cosmic Polar 400 - XYZ Motion Test (No Extrusion)
; Movements:
;   X: 0 -> 100 -> 0
;   Y: 0 -> 100 -> 0
;   Z: 0 -> 100 -> 0
; ==========================================================
G21         ; Set units to millimeters
G90         ; Absolute positioning
G28         ; Home all axes

; --- Test 1: X Axis Movement ---
G1 X100 F600 ; Move X to 100 mm
G1 X0 F600   ; Return X to 0 mm

; --- Test 2: Y Axis Movement ---
G1 Y100 F600 ; Move Y to 100 mm
G1 Y0 F600   ; Return Y to 0 mm

; --- Test 3: Z Axis Movement ---
G1 Z100 F300 ; Move Z up to 100 mm
G1 Z0 F300   ; Return Z down to 0 mm

; --- Test 4: Combined X & Y Movement ---
G1 X100 Y100 F600 ; Move diagonally to X100 Y100
G1 X0 Y0 F600     ; Return to center X0 Y0

; --- Safe Finish ---
G28         ; Return all axes to home
M84         ; Disable motors
