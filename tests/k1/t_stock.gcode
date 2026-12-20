SET_KINEMATIC_POSITION X=110 Y=110 Z=10
G90
G4 P100
G1 X110 Y40 F6000
G1 X110 Y180 F5700
G1 X110 Y40 F5700
G1 X40 Y40 F6000
G1 X180 Y180 F5700
G1 X40 Y180 F5700
G1 X180 Y40 F18000
G1 X110 Y110 F3000
M400
; Klipper batch mode may exit before the serial output is fully
; written; a final dwell keeps the last moves in the output
G4 P3000
M400
