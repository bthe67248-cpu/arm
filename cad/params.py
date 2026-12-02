"""All dimensions in mm. Change numbers here, then rerun build.py.

Frames
  base / world : x forward (reach), y left, z up, z=0 is the table top, yaw axis at x=y=0.
  link frames  : origin on the joint axis, x along the link at joint angle 0 (arm fully stretched
                 forward and level), y = joint axis side, z up.
  servo local  : origin on the output axis at the case mid-plane, Z = output axis (horn at +Z),
                 Y = toward the end of the case nearest the horn, X = Y x Z.
"""

# ---------------- HD1910M servo (Feetech HD-1910-C001) ----------------
# 34 x 20 x 23 mm case. Horn axis 9.5 mm from the near case end is DERIVED from XGO-Duck parts
# (no official drawing found) -> print fit_coupon.stl and check before printing the rest.
SERVO = dict(
    W=20.0,            # local X
    y_top=9.5,         # case end nearest horn axis (local +Y)
    y_bot=-24.5,       # far case end (local -Y)
    T=23.0,            # local Z, case thickness
    horn_d=16.0, horn_t=3.0,      # output horn (25T spline), local +Z side
    idler_d=16.0, idler_t=3.0,    # secondary (idler) horn, local -Z side
    holes=[(8.0, 7.5), (-8.0, 7.5), (8.0, -22.5), (-8.0, -22.5)],  # case screw holes, both Z faces
    horn_r=6.0,        # horn screw holes on 12 mm PCD (use 4 of the 8)
    horn_center_d=7.0, # clearance for the M2.5 horn screw head
    mass_kg=0.021,
)
HALF_T = SERVO['T'] / 2          # 11.5
HORN_FACE = HALF_T + SERVO['horn_t']   # 14.5 from case mid-plane to horn outer face

# ---------------- screws, inserts, bearings ----------------
M2_CLEAR = 2.4      # clearance hole for M2
M2_CSK_D = 4.2      # countersink top diameter (M2 flat head ~3.8)
M2_PILOT = 1.75     # pilot for M2 self-tapping into printed plastic
M2_HEAD_CB = 4.2    # counterbore for M2 pan head (4.0 head); keeps a web to the 7 mm horn-centre hole
M3_CLEAR = 3.4
M3_HEAD_CB = 6.2    # counterbore for M3 socket head
M3_INSERT_D = 4.0   # heat-set insert hole (M3 x 5.7 x 4.6 style inserts; check your insert's spec)
M3_INSERT_L = 6.0
M3_NUT_AF = 5.7     # nut trap across flats (M3 nut is 5.5)
M3_NUT_SLOT_AF = 5.8   # side-entry captive-nut slot: width across the nut's flats (M3 nut 5.5 AF, sags a little when bridged)
M3_NUT_SLOT_T = 2.8    # slot thickness along the screw (M3 nut 2.4 thick)
# captive nuts in the base-side parts (they replace the heat-set inserts there)
TOWER_NUT_DEPTH = 8.4  # tower_upper screws: nut centre under the block top (M3x16 from the 4 mm flange, tip at top - 12)
MAST_CLAMP_WALL = 1.5  # base_block mast clamp: plastic left between the nut slots and the mast socket
MAST_CLAMP_DY = 4.0    # the two clamp screws sit +-4 mm off the mast centre line so their nut channels don't overlap
CLAMP_WALL = 11.5      # mast_corner / a010_holder tube clamps: M3x12 head seat -> tube socket face (tip ends 0.5 mm inside the socket, pressing the tube)
CORNER_NUT_IN = CLAMP_WALL - 2.4   # nut centre this far in from the outer face (the nut's far face stays 1.2 mm short of the socket face)
YAW_CSK_WALL = 2.7     # base_block: M2x6 countersunk yaw case screws, seat this far under the servo (3.3 mm into the case)
B608 = dict(d=8.0, D=22.0, B=7.0, bore_fit=22.05, inner_race_od=11.5)

# ---------------- pair layout ----------------
PAIR_C = 15.0                      # servo centres at y = +/-15 (idler horns 1 mm apart)
PAIR_CASE_OUT = PAIR_C + HALF_T    # 26.5  horn-side case face
PAIR_HORN = PAIR_C + HORN_FACE     # 29.5  horn outer face
WALL_T = 2.5                       # cradle wall on the case face (M2x6 countersunk into the case)
YOKE_T = 4.0                       # link plates on the horns
YOKE_IN = PAIR_HORN                # 29.5
YOKE_OUT = PAIR_HORN + YOKE_T      # 33.5
LINK_H = 22.0                      # link plate height
HUB_R = 12.0                       # plate hub radius around a horn

# ---------------- base / yaw stack (z values absolute, table top = 0) ----------------
BP_T = 6.0                         # base plate thickness, tower stands on z = 6
Z0 = BP_T
def rel(z):                        # tower-relative -> absolute
    return Z0 + z
TOWER = dict(
    floor_t=3.5,                   # servo idler face sits on this
    top=40.0,                      # tower_lower top rim (rel)
    flange_t=4.0,                  # tower_upper flange (rel 40..44)
    cav_x=(-25.0, 10.0), cav_y=10.5,
    wall=3.0,
    cols=[(-29.0, 15.0), (-29.0, -15.0), (14.0, 15.0), (14.0, -15.0)], col_d=9.0,
    housing_d=32.0,
    lower_bearing=(42.0, 49.0), lip=(49.0, 53.0), upper_bearing=(53.0, 60.0),
)
YAW_SERVO_MID = rel(TOWER['floor_t'] + HALF_T)       # 21.0 abs
COUPLER = dict(z0=rel(29.5), t=4.0, d=19.0, dog_h=4.0, dog_r=(6.8, 9.4), dog_half_deg=22.0)
SHAFT = dict(z_bot=rel(34.0), body_top=rel(40.0), body_d=19.0, notch_h=4.5, notch_r=6.4,
             notch_half_deg=25.0, collar=(rel(40.0), rel(42.0)), collar_d=11.5,
             top=rel(64.0), d_flat=6.6, nut=(rel(38.5), rel(40.9)), recess_d=7.0)   # nut: the M3x30 bolt ends 1.5 mm past it
SPACER_608 = dict(od=11.5, id=8.2, L=4.0)   # same as the 4 mm lip, so the bolt clamps the inner races without preload
TURNTABLE = dict(ring=(rel(60.0), rel(61.0)), plate=(rel(61.0), rel(67.0)),
                 x=(-29.0, 14.0), half_w=29.0, socket_top=rel(64.5))
PAD_H = 3.5                         # servo pads (clear the M3x30 bolt head)
H_SHOULDER = TURNTABLE['plate'][1] + PAD_H + SERVO['W'] / 2   # 86.5

# ---------------- link lengths ----------------
L2 = 110.0     # shoulder axis -> elbow axis
L3 = 100.0     # elbow axis -> wrist pitch axis
BLOCK_X = (-35.0, -25.5)            # rear block of a cradle, relative to its servo axis
BLOCK_SCREW_X = -30.25
SPACER_X0 = 45.0                    # link spacer starts here (x), 10 long, screws at +5
SPACER_X0_FOREARM = 40.0
YOKE_NUT_Y = 24.4                   # |y| of the captive M3 nuts in the spacers and cradle rear blocks: M3x12 from the plate's
                                    # outer face (|y| 33.5), nut pulled onto the slot face at 25.8, tip at 21.5 (1.9 past the nut)

# ---------------- wrist / roll / gripper ----------------
WRIST_C = 0.0                       # single wrist servo centred
WRIST_WALL_TRIM_R = 14.5
WB_IN, WB_OUT = 14.65, 18.65        # wrist bracket plates; 0.15 off the horn faces so they slide over the horns
WB_CROSS_X = (17.0, 20.0)           # cross plate in wrist frame
ROLL_MID_X = WB_CROSS_X[1] + HALF_T # 31.5 roll servo case mid-plane (x in wrist frame)
ROLL_FACE_X = ROLL_MID_X + HORN_FACE  # 46.0 roll horn face = roll frame origin

# ---------------- two-finger gripper (roll frame: x = tool axis, z = camera side, y = closing direction) ----------------
# Two fingers on 16-tooth gears that mesh, so they close together. The servo drives the left finger
# (y < 0) through its horn; the right finger turns on a printed bushing around an M3 screw.
GEAR = dict(m=1.5, z=16, backlash=0.25)          # pitch radius 12 -> finger pivots 24 mm apart
GEAR_R = GEAR['m'] * GEAR['z'] / 2               # 12
PIVOT_X = 30.0
PIVOT_L = (PIVOT_X, -GEAR_R)                     # left finger = gripper servo axis (axis along z)
PIVOT_R = (PIVOT_X, GEAR_R)
FINGER_Z = (-9.0, -4.0)                          # gear / arm layer (prints flat on z = -9)
PAD = dict(tip_x=92.0, len=30.0, t=6.0, z=(-9.0, 9.0), parallel_at_mm=30.0)   # pads centred on the tool axis; square to each other at a 30 mm gap
TCP_X = 79.0                        # tool centre point on the tool axis (roll frame): 13 mm in from the fingertips
GRIP_SERVO_Z = FINGER_Z[0] - HORN_FACE           # -23.5 gripper servo case mid-plane
FLOOR_Z = (GRIP_SERVO_Z + HALF_T, FINGER_Z[0] - 0.15)   # (-12.0, -9.15) floor under the fingers, on the servo top face
COVER_Z = (FINGER_Z[1] + 0.15, FINGER_Z[1] + 3.15)      # (-3.85, -0.85) cover over the fingers, carries the camera
GRIP_Y = (-31.0, 21.0)                           # frame / cover width
GRIP_FRONT_X = 44.0                              # frame floor and cover end here; the tall finger parts start past it
GRIP_POSTS = [(11.0, -27.0), (11.0, 17.0)]       # cover screws (M3x8 into captive nuts)
GRIP_POST_NUT_Z = -7.6                           # nut centre in the posts (slot z -9.0..-6.2, just above the floor, slides in from the post's +x face)
PIVOT_PIN = dict(d=6.9, bore=7.2, top_gap=0.3)    # right finger turns on its own printed pin, which stands up into a blind bore in the cover
POST_BOSS = 2.0                                  # cover screw heads sit on 2 mm bosses so the M3x12 tips end inside the floor, not under it
# ---------------- camera on the gripper (Grove Vision AI V2 + XIAO ESP32 + OV5647-62) ----------------
VAI = dict(L=40.0, W=20.0, t=1.2)    # Vision AI V2 board (Seeed KiCad outline), XIAO plugs on its back
XIAO = dict(L=21.0, W=17.8)          # XIAO ESP32S3/C3 footprint
CAMBOARD = dict(w=25.0, h=24.0, hole_dx=21.0, hole_dz=12.5, lens_from_ribbon=9.6)
CAM_TILT_DEG = 12.0                  # down from the tool axis: jaw tip just in the bottom of the frame

# ---------------- overhead mast (20 x 20 aluminium tube or 2020 extrusion) ----------------
TUBE = 20.0
TUBE_FIT = 20.5
MAST_XY = (-100.0, -60.0)          # back-right corner, so the arm can swing back past it
BOOM_Z = 455.0                       # boom centre line height (arm straight up reaches ~431)
A010_X = 120.0                       # A010 above this x (94 % of the reachable table in view, review)
A010 = dict(w=40.7, h=23.25, t=10.5) # Sipeed MaixSense A010 body (lens face 40.7 x 23.25), estimate
A010_LENS_Z = 425.0
A010_Y = 0.0                         # cradle hangs on an arm from the boom (boom is at MAST_XY[1])
MAST_LEN = 436.0                     # cut lengths of the 20x20 tube
BOOM_LEN = 250.0

# ---------------- base block (one solid print: replaces the plate and the lower tower) ----------------
# Holds the yaw servo in a pocket and the mast in a socket. Mostly behind the yaw axis, where the arm never
# reaches (yaw is limited to +-115). Its sides do cost close picks beside the base (closest table pick
# 140-150 mm at yaw +-75..115, 80 mm straight ahead; out/joint_ranges.json). Printed solid so it is heavy
# enough to stand without screws or clamps, on four stick-on rubber feet.
BLOCK = dict(x=(-125.0, 40.0), y=(-100.0, 100.0), r=10.0, top=46.0)   # top = rel(TOWER top): tower_upper sits on it
FEET = dict(d=20.0, h=5.0, recess_d=21.0, recess=1.0, inset=18.0)   # 4 stick-on rubber/silicone feet, 20 mm x ~5 mm, in 1 mm recesses
BLOCK_INFILL = 1.0                   # printed solid (100 % infill); see NOTES for lighter options
FOOT_XY = [(x, y) for x in (BLOCK['x'][0] + FEET['inset'], BLOCK['x'][1] - FEET['inset'])
           for y in (BLOCK['y'][0] + FEET['inset'], BLOCK['y'][1] - FEET['inset'])]
FOOT_LIFT = FEET['h'] - FEET['recess']   # the block stands this far above the table on its feet
BASE = dict(x=BLOCK['x'], y=BLOCK['y'], r=BLOCK['r'])   # footprint used by the tipping check
SLOT_CLEAR = 0.15                    # per side, single-servo slots (printed slots come out undersize)

# ---------------- joint limits (deg), used by the sim, IK and control config ----------------
JOINT_LIMITS = {'yaw': (-115, 115),    # forearm clears the mast; less cable wind-up
                'upper': (-15, 100), 'fore': (-128, 20),  # elbow plates collide at -132; IK is elbow-up only
                'wrist': (-90, 105), 'roll': (-95, 95),   # roll kept off the encoder seam (gripper is symmetric)
                'jaw': (0, 32)}                           # 0 = fingertips touching, 32 = about 50 mm between the pad roots

# ---------------- mass model ----------------
PLA_DENSITY = 1.24e-3   # g/mm^3
# printed-part mass: see mass.py (walls + skins solid, 30-50 % infill)
