"""TineeBee airframe dimensions (mm). x = right, y = forward, z = up.
Origin: centre of the flight-controller board, on its upper face (= underside of the frame)."""
import math
# --- layout
AX, AY   = 36.0, 29.5            # half motor spacing left-right / front-rear
YC       = -3.1                  # motor centre relative to the board centre (puts the CG at the motor centre)
# --- propeller guard
PROP_R   = 27.5                  # 55 mm propeller
GAP      = 1.3                   # blade tip to guard
RI       = PROP_R + GAP
T        = 0.84                  # two 0.42 mm lines
H_RING   = 11.5
N_WIN, W_WIN, Z_WIN0, Z_WINV = 20, 8.0, 1.2, 3.9      # windows per ring, width, bottom, top of the straight part (then a 45 deg gable)
# --- motor mount (8520 coreless, can 8.5 x 20)
MOTOR_D, MOTOR_L = 8.5, 20.0
BORE     = 8.75                  # clearance bore, six crush ribs reduce it to RIB_D
RIB_D    = 8.36
Z_MTOP   = 6.0                   # height of the motor's front face
H_SLEEVE = 6.8
LIP_D    = 6.95                 # opening above the motor; reached by a 45 degree cone, so it prints without support
Z_CONE   = 5.9                  # the cone starts here; the motor edge (8.5) rests on it at z = 6.0
# --- struts
SPOKE_T, SPOKE_H = 0.84, 4.6
ARM_T, ARM_H     = 1.26, 5.2
CROSS_T, CROSS_H = 1.26, 4.4
SIDE_T, SIDE_H   = 0.84, 3.4
# --- board
PCB_T    = 0.8
PCB_W, PCB_L = 30.0, 66.0
HOLE_F   = (12.2, 29.9)          # mounting holes (left/right symmetric)
HOLE_R   = (12.4, -20.7)
BOSS_D, BOSS_H, SCREW_CLR, HEAD_D = 6.2, 3.0, 2.3, 4.5
# --- camera pocket (OV2640 24-pin module, head 9 x 9)
CAM_W, CAM_Z0 = 9.0, 3.0         # head width, lower edge height
CAM_Y0, CAM_DEPTH = 35.05, 3.0   # rear face of the slot, slot depth
CAM_LENS_D = 8.5
# --- battery (OVONIC 500 mAh 58.3 x 18.2 x 7.5 or GNB 660 58 x 18 x 7.8)
BAT = (18.2, 58.3, 7.5)
BAY_HW   = 9.5                   # half width inside
Z_BTOP   = -6.6                  # top of the bay walls
Z_FLOOR  = -15.5; T_FLOOR = 0.8
BAY_Y0, BAY_Y1 = -42.0, 16.7
# --- flow module MTF-02P 21.6 x 16 x 6.5
FLOW = (21.6, 16.0, 6.5); FLOW_PCB = 1.2
POCKET_HW, POCKET_Y0, POCKET_Y1 = 11.0, 17.54, 33.94
FLOW_Y = (POCKET_Y0+POCKET_Y1)/2
# --- feet
FOOT_Z0, FOOT_H = -17.8, 8.4
Z_MBOT = Z_MTOP - MOTOR_L
MOTORS = {'FL':(-AX, YC+AY), 'FR':(AX, YC+AY), 'RL':(-AX, YC-AY), 'RR':(AX, YC-AY)}
