"""All dimensions in mm. Change numbers here, then rerun build.py.

Frames
  base / world : x forward (reach), y left, z up, z=0 is the table top, yaw axis at x=y=0.
  link frames  : origin on the joint axis, x along the link at joint angle 0 (arm fully stretched
                 forward and level), y = joint axis side, z up.
  servo local  : origin on the output axis at the case mid-plane, Z = output axis (horn at +Z),
                 Y = toward the end of the case nearest the horn, X = Y x Z.
"""
import math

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
TOWER_NUT_DEPTH = 5.6  # tower_upper screws: nut centre under the base top (M3x12 socket head on the 4 mm flange: tip at top - 8, 1.2 mm past the nut, 4.2 mm of plastic over the slot)
MAST_CLAMP_WALL = 1.5  # base_block mast clamp: plastic left between the nut slots and the mast socket
MAST_CLAMP_DY = 4.0    # the two clamp screws sit +-4 mm off the mast centre line so their nut channels don't overlap
CLAMP_WALL = 11.0      # mast_corner / a010_holder tube clamps: M3x12 head seat -> tube socket face (tip ends 1.0 mm inside the socket: 0.75 mm into a centred 20 mm tube, 0.5 mm into one pushed to the far wall; was 11.5, which left no stroke to press the tube with the head seated)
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
    housing_d=34.0,                # was 32: +35 % bending stiffness of the housing wall; 0.8 mm left to the M3 screw heads at (14, 15)
    lower_bearing=(42.0, 49.0), lip=(49.0, 53.0), upper_bearing=(53.0, 60.0),
)
YAW_SERVO_MID = rel(TOWER['floor_t'] + HALF_T)       # 21.0 abs
# Yaw drive coupler: an in-plane Oldham (one layer). Horn hub (two tooth pairs on the x axis) -> floating cross disc (four stubs) -> shaft flange (two tooth pairs on the y axis).
# The x stubs slide in the hub's pairs (free along x, held along y), the y stubs slide in the shaft's pairs (free along y, held along x): the disc takes any axis offset of +-stroke
# and always bears on BOTH teeth of the loaded side (a couple), so no single tooth can carry the stall torque (the v2 two-dog coupler did, in 79 % of builds).
COUPLER = dict(z0=rel(29.5), t=4.0, d=27.4, tooth_top=rel(36.7), tooth_x=(8.6, 12.2), tooth_y=(2.8, 7.7), end_x=(12.2, 14.0), rmax=13.7)   # hub teeth + closed end walls (U pockets)
YAWO = dict(z=(rel(33.7), rel(36.6)), r=7.6, stub_w=5.4, stub_r=11.0, clear=0.10, stroke=0.6, fil=1.0, cham=0.4, cup_r=14.8)
SHAFT = dict(z_bot=rel(36.95), tooth_z0=rel(33.7), body_top=rel(40.0), body_d=27.6, tooth_x=(2.8, 7.7), tooth_y=(8.6, 12.2), end_y=(12.2, 14.0), rmax=13.7,
             collar=(rel(40.0), rel(42.0)), collar_d=11.5,
             top=rel(64.0), d_flat=6.6, nut=(rel(38.5), rel(40.9)), recess_d=7.0)   # nut: the M3x30 bolt ends 1.5 mm past it; the recess is its way in from below
SPACER_608 = dict(od=11.5, id=8.2, L=4.0)   # same as the 4 mm lip, so the bolt clamps the inner races without preload
TURNTABLE = dict(ring=(rel(60.0), rel(61.0)), plate=(rel(61.0), rel(67.0)),
                 x=(-29.0, 14.0), half_w=29.0, socket_top=rel(64.5))
PAD_H = 3.5                         # servo pads (clear the M3x30 bolt head)
H_SHOULDER = TURNTABLE['plate'][1] + PAD_H + SERVO['W'] / 2   # 86.5 (v2 value restored: the shoulder axis stands on the same height as in v2)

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
# (y < 0) through its horn; the right finger turns on a pin printed into it, in a blind bore in the cover.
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
GRIP_POSTS = [(11.0, -27.0), (11.0, 17.0)]       # cover screws (M3x12 into captive nuts)
GRIP_POST_NUT_Z = -7.6                           # nut centre in the posts (slot z -9.0..-6.2, just above the floor, slides in from the post's +x face)
PIVOT_PIN = dict(d=6.9, bore=7.2, top_gap=0.3)    # right finger turns on its own printed pin, which stands up into a blind bore in the cover
POST_BOSS = 2.0                                  # cover screw heads sit on 2 mm bosses so the M3x12 tips end inside the floor, not under it
# ---------------- camera on the gripper (Grove Vision AI V2 + XIAO ESP32 + OV5647-62) ----------------
VAI = dict(L=40.0, W=20.0, t=1.2)    # Vision AI V2 board (Seeed KiCad outline), XIAO plugs on its back
XIAO = dict(L=21.0, W=17.8)          # XIAO ESP32S3/C3 footprint
CAMBOARD = dict(w=25.0, h=24.0, hole_dx=21.0, hole_dz=12.5, lens_from_ribbon=9.6)
CAM_SCREW = dict(board_t=1.0, board_hole_d=2.2, boss_h=3.0, plate_t=3.0)   # OV5647 board on its 4 bosses: M2x6 countersunk, head on the board (cone seats in the 2.2 mm board hole), self-tapping into the 1.75 mm pilot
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

# ---------------- base (v2): thin plate + tower core + mast column, taped or clamped to the desk ----------------
# One print, flat on its bottom face, no supports, 100 % infill. A 5 mm plate carries a solid core around the yaw servo
# pocket (the tower, 46 mm high) and a column around the mast socket. In front the plate is a disc segment of radius NOSE_R
# around the yaw axis over the arm's yaw range (+-NOSE_ARC_DEG): the arm picks down to 80 mm reach and the object stands on the
# desk, not on the plate, so the disc stops 12 mm short of that. Behind the yaw range the plate is a wide, thicker bar
# (+-100 mm, REAR_T) that carries the mast, gives tape or clamps a long lever and works as a counterweight. It is NOT meant
# to stand free for fast moves: stick double-sided foam tape under it or clamp / screw it down. Free-standing limits: v2_reports/base.md.
TAPE_T = 1.0                         # double-sided foam tape under the plate: the base stands this far above the desk
FOOT_LIFT = TAPE_T                   # (name kept: the sim, guide and joint_ranges lift the base by this much)
PLATE_T = 5.0
REAR_T = 12.0                                                   # thickness of the rear bar (behind the arm's reach): ballast + stiffness
NOSE_R = 68.0                                                   # front disc radius around the yaw axis
NOSE_ARC_DEG = 115.0                                            # the disc spans +-this angle (the yaw limit)
BAR = dict(x=(-125.0, -62.0), y=(-100.0, 100.0), r=8.0)         # rear bar
CORE = dict(x=(-42.0, 28.0), y=(-34.0, 34.0), r=6.0)            # tower core around the yaw pocket (full height); FEA: wider core = stiffer tower
NOSE_END = (NOSE_R * math.cos(math.radians(NOSE_ARC_DEG)), NOSE_R * math.sin(math.radians(NOSE_ARC_DEG)))   # (-28.7, 61.6): arc end


def _outline(step_deg=3.0):
    """Plate outline (x, y) mm, counter-clockwise (bar corners not rounded here: <= 2.3 mm effect)."""
    x0, x1 = BAR['x']; y0, y1 = BAR['y']
    ex, ey = NOSE_END
    pts = [(x0, y0), (x1, y0), (x1, -ey), (ex, -ey)]
    n = int(2 * NOSE_ARC_DEG / step_deg)
    for i in range(1, n):
        a = math.radians(-NOSE_ARC_DEG + i * 2 * NOSE_ARC_DEG / n)
        pts.append((NOSE_R * math.cos(a), NOSE_R * math.sin(a)))
    pts += [(ex, ey), (x1, ey), (x1, y1), (x0, y1)]
    return pts


BASE_OUTLINE = _outline()
MAST_COL = dict(x=(-121.0, -78.0), y=(-82.0, -38.0), r=4.0)   # column around the mast socket (full height); 12 mm walls: FEA, boom tip moves 0.1 mm per 5 N bump instead of 0.25
GUSSET = dict(t=3.0, L=30.0, H=30.0, y=(-16.0, 16.0))            # 3 mm webs behind the core: core rear face -> plate
CLAMP_HOLES = [(-112.0, 86.0), (-112.0, -92.0), (-70.0, 86.0), (-70.0, -92.0), (30.0, 41.0), (30.0, -41.0)]   # M4 / No.6 wood screws into the desk
CLAMP_HOLE_D, CLAMP_HEAD_D, CLAMP_HEAD_DEPTH = 4.5, 9.0, 2.2
BLOCK = dict(x=(-125.0, NOSE_R), y=(-100.0, 100.0), r=BAR['r'], top=46.0)   # bounding box of the printed base; top = rel(TOWER top): tower_upper sits on it
BLOCK_INFILL = 1.0                   # printed solid (100 % infill)
FOOT_XY = []                         # no rubber feet any more (kept so older scripts still import)
BASE = dict(x=BLOCK['x'], y=BLOCK['y'], r=BLOCK['r'])   # bounding box, only used by old scripts: see BASE_OUTLINE for the footprint
# Double-sided foam mounting tape under the plate. The strengths and moduli are ASSUMED generic household values (no datasheet):
# tension = pull-off strength normal to the tape, shear = in-plane. Tape is a foam layer: E, G are its moduli.
TAPE = dict(t_mm=TAPE_T, tension_N_cm2=5.0, shear_N_cm2=10.0, E_MPa=0.5, G_MPa=0.15, safety=3.0)
TAPE_PADS = [(-122, -82, 58, 97), (-122, -82, -97, -58), (-38, 8, -34, 34), (8, 46, 8, 44), (8, 46, -44, -8),
             (-121, -78, -58, -38)]   # recommended tape rectangles (x0, x1, y0, y1) mm under the plate: 98 cm2, see v2_reports/base.md
             # (base.md had the core pad x -38..28, y +-30 and the mast-column pad y -82..-38: both overlapped other pads, 18 cm2 counted twice; the core pad now stops at x 8, the nose pads' edge, and the column pad starts at the rear pad's edge, y -58)
SLOT_CLEAR = 0.15                    # per side, single-servo slots (printed slots come out undersize)

# ---------------- joint limits (deg), used by the sim, IK and control config ----------------
JOINT_LIMITS = {'yaw': (-115, 115),    # forearm clears the mast; less cable wind-up
                'upper': (-15, 100), 'fore': (-128, 20),  # elbow plates collide at -132; IK is elbow-up only
                'wrist': (-90, 105), 'roll': (-95, 95),   # roll kept off the encoder seam (gripper is symmetric)
                'jaw': (0, 32)}                           # 0 = fingertips touching, 32 = about 50 mm between the pad roots

# ---------------- mass model ----------------
PLA_DENSITY = 1.24e-3   # g/mm^3
# printed-part mass: see mass.py (walls + skins solid, 30-50 % infill)

# ---------------- shoulder 2:1 spur reduction (v3, second layout: one pinion per servo, outboard, gear sectors in the upper-arm plates) ----------------
# Frames: yaw-link frame (x forward, y left, z up, yaw axis at 0); |y| means "each side, mirrored".
# Each shoulder servo (centres y = +-PAIR_C, horns OUTWARD, as in v2, but the cases turned to extend FORWARD from the horn axis) drives its OWN pinion:
#   horn -> Oldham coupling (hub, floating disc; |y| 29.5..41.7, see SH_OLD) -> pinion (one print, pocket and channel in its inner face, teeth |y| 35..47, journal through two 608 in the outer cheek).
# The upper-arm plate carries a 32T gear sector in the same print (teeth at |y| 35..47, directly above the pinion's) and turns on one 608 at the end of a
# fixed pin that stands on the cheek. The torque path is tooth -> plate: no keyed or pressed joint anywhere.
# Servo angle = -SH_RATIO * (q2 - SH_Q2_TIMING) + SH_SERVO_MID (the pinion turns the opposite way to the arm; both servos the same way, mirrored sign as for any pair).
# sim / control code must read these numbers from here, never hard-code them.
SH_RATIO = 2.0                                    # servo turns per shoulder turn
SH_EFF = 0.95                                     # efficiency per spur mesh (assumption: printed PLA teeth, bushed/bearing journals); joint torque = SH_RATIO * SH_EFF * servo torque
SH_GEAR = dict(m=1.5, z_pinion=16, z_gear=32, x_pinion=0.3,    # x_pinion: profile shift of the pinion (no undercut, thicker root); gear unshifted
               face=12.0, backlash=0.15, pa_deg=20.0)
def _inv(a): return math.tan(a) - a
def _centre_distance(m, z1, z2, x1, x2, pa_deg):
    """Operating centre distance of a profile-shifted pair (involute function inversion)."""
    a0 = math.radians(pa_deg); v = _inv(a0) + 2 * (x1 + x2) * math.tan(a0) / (z1 + z2)
    lo, hi = 0.1, 1.2
    for _ in range(80):
        mid = (lo + hi) / 2
        lo, hi = (mid, hi) if _inv(mid) < v else (lo, mid)
    return m * (z1 + z2) / 2 * math.cos(a0) / math.cos(mid)
SH_CENTER_DIST = _centre_distance(SH_GEAR['m'], SH_GEAR['z_pinion'], SH_GEAR['z_gear'], SH_GEAR['x_pinion'], 0.0, SH_GEAR['pa_deg'])   # 36.431: pinion axis behind the shoulder axis
SH_PINION_X = -SH_CENTER_DIST                     # pinion axis x in the yaw frame (z = H_SHOULDER)
SH_PINION_TIP = SH_CENTER_DIST - (SH_GEAR['m'] * SH_GEAR['z_gear'] / 2 - 1.25 * SH_GEAR['m']) - 0.25 * SH_GEAR['m']   # pinion tip radius: leaves the 0.25 m root clearance to the gear (13.93)
SH_Q2_TIMING = 42.5                               # deg: the pose at which the marked pinion tooth meets the marked gear gap (middle of -15..100)
SH_SERVO_MID = 2048                               # servo count at that pose (nominal; the real zero is read once, see v3_reports/shoulder.md)
SH_GEAR_ARC = (58.75, 216.25)                     # upper-arm gear: teeth span these angles in the upper-arm frame (from +x toward +z); mesh angle = 180 - q2
# y layout, |y| (mm), the same on both sides.  Stack from the servo outward: case face 26.5 / wall 26.5..29.0 / horn 26.5..29.5 / Oldham hub 29.5..32.5 + tongues ..34.8
# (disc 32.6..38.8 around them, pinion pocket floor 39.2, channel floor 41.7) / arm plate 29.5..33.5 / sector web ..35 / gear + pinion teeth 35..47 / 2 mm gap / cheek 49..65
SH_Y = dict(cpl_in=29.5, cpl_t=3.0,              # Oldham hub on the horn (29.5..33.0), its tongue segments to 35.5
            plate_in=29.5, plate_out=33.5,       # arm plate (= YOKE_IN / YOKE_OUT)
            web_out=35.0,                        # gear sector web top = bottom of the teeth layers (pinion inner face, 2.0 above the hub)
            face=12.0,                           # tooth face width (pinion and gear), 35..47
            gear_in=35.0, gear_out=47.0,
            boss=2.0,                            # pinion boss / pin boss between the gear faces and the cheek (the bearings' stop)
            cheek_in=49.0,                       # inner face of the cheek (2.0 axial gap to the gear and pinion faces)
            brg_w=7.0,                           # 608 width
            pocket_end=49.0 + 14.2,              # pinion bearing pocket: two 608 against the closed end wall
            cheek_out=65.0,                      # outer face of the cheek (end wall 1.8)
            pl_floor=39.6, pl_recess=38.1)       # arm plate bearing pocket floor, recess under the inner race
# Oldham coupling between each shoulder servo horn and its pinion (replaces the v3 first-pass 4-dog coupler, whose torque went through one or two dogs under
# the printed-part axis offset; see fea/REPORT.md).  Three printed pieces, torque on two PAIRS of opposite faces, so an axis offset of any size and direction
# only slides the middle disc and puts no radial load on the servo shaft (misalign.py: at most 32 N friction at hold, 87 N at stall):
#   hub (on the horn, 2 x M2x6)  : disc r 12 (y 29.5..32.5) with two tongue segments on the x axis of the 'pinion' frame, radial 4.2..10.0, 5.4 wide, 2.3 high (to y 34.8)
#   middle disc (loose)          : body r 9.2, y 32.6..38.8, with a 1.8 thick flange r 12.4 on its horn side (the hub's tongue contact reaches r 10, so the disc's groove walls are
#                                  that long); groove across the horn-side face (hub tongue, 2.45 deep, 1.0 fillet in the floor), two tongue segments on the z axis on the pinion-side face;
#                                  5.0 hole for the M3x30 shank (0.9 stroke needs it); prints ON ITS RIM
#   pinion                       : stadium pocket r 9.4, 0.9 stroke along z (floor y 39.2) for the disc body, channel across the pocket floor (down to y 41.7) for the disc's tongue;
#                                  M3 nut below the channel, reached through a round 3.5 access hole in the channel
# Two stages in series (hub tongue sliding in the disc groove, disc tongue sliding in the pinion channel): the hub stage takes the offset along x, the pin stage along z (stroke 0.9).
# The tongue segments leave the centre free (M3x30 tip at |y| 33.1, horn screw head).  Fit clearance 0.10 per side (groove = tongue + 0.20); added lash 1.41 deg at the joint (8.2 mm at the tool).
SH_OLD = dict(tongue_w=5.4, clear=0.10, tongue_h=2.3, r_in=4.2, r_out=8.0,   # r_out: pinion-stage tongue outer radius (the hub stage uses hub_rout)
              hub_r=12.0, hub_rout=10.0, hub_screws=((0.0, 6.0), (0.0, -6.0)),        # (x, z) of the two M2x6 (12 mm PCD, 90 deg off the hub tongue: the 45 deg holes would hit it)
              disc_r=9.2, flange_r=12.4, flange_t=1.8, gfil=1.0, disc_y=(32.6, 38.8), groove_depth=2.45, hole_d=5.0, nut_access_r=3.5,
              pocket_r=9.4, stroke=0.9, pocket_floor=39.2, chan_floor=41.7, chan_half_len=9.0,
              contact_len=1.5, fil=0.5, cham=0.6, tip=0.4)   # FEA: tongue contact patch length, outer end of each segment (the bound for corner contact; see fea/REPORT.md)   # stroke: axis offset the coupling accepts (misalign.py worst 0.9)
SH_SCREW = dict(len=30.0, head_h=3.0, head_d=5.5,        # one steel M3x30 socket-head screw along each pinion axis (clamps the printed layers of the journal in compression)
                nut_af=5.8, nut_t=2.8,                    # hex pocket for the M3 nut in the pinion's inner face (|y| 35 .. 37.8), nut seats on its ceiling
                hole=3.1, cheek_hole=6.4,                  # 3.1 mm axial hole: printed holes come out 0.1-0.2 undersize, so the shank is a snug fit (it makes the journal a steel-cored composite in bending)
                fillet=0.4)                               # 45 deg fillet at the journal root (boss -> journal step)            # axial hole through the pinion; head hole through the cheek's end wall (head 63.1 .. 66.1, 1.1 proud of the cheek face)
SH_SERVO_C = PAIR_C                               # servo centre |y| (v2 pair)
SH_HUB_R = 14.0                                   # plate hub radius around the bearing pocket (r 11.03 + 3.0)
SH_WEB_R = 22.0                                   # sector web radius (just under the gear root 22.125)
SH_PIN_X = 0.0
SH_CHEEK_X0 = -72.0                               # rear end of the cheeks and of the turntable's rear beam
SH_BEAM_X = (-76.0, -52.0)                        # rear beam of the turntable (carries the cheek feet)
SH_BEAM_TOP = 80.0                                # z of the beam top (plate 67..73, beam 67..80)
SH_FLANGE_T = 3.0                                 # cheek foot flange (z 80..83), the M3x12 heads sit on it
SH_FLANGE_X1 = -54.5                              # front end of the cheek foot flange (the beam runs on to SH_BEAM_X[1])
SH_KEY = dict(x=(-70.0, -55.0), depth=3.0, clear=0.05)   # tongue under the cheek's rear block, in a groove along y in the beam top (open at the beam's outer end): it takes the cheek's moment about z
SH_CHEEK_BOLTS = ((-69.0, 42.0), (-58.5, 42.0))   # cheek foot screws (x, |y|), vertical, M3 nuts in the beam (slot centre 6.2 under the beam top)

# ---------------- servo test stand (new, does not touch any arm part): cad/test_stand.py, cad/check_test_stand.py, practice/pc_arm/bench.py ----------------
# Stand frame: x along the lever at 0 deg (forward), y = servo output axis (horn at +y), z up, table top z = 0, output axis at x = y = 0, z = STAND['H_AX'].
# The servo stands on its end (case long axis vertical, local Y up, local Z = +y), between two 2.5 mm walls exactly like the arm's single-servo cradles
# (SLOT_CLEAR per side, M2x6 countersunk case screws at SERVO['holes']). The lever lies on the horn like a link plate (4 mm, 4 x M2x6 csk on the 12 mm circle).
STAND = dict(
    H_AX=40.0,                       # output axis height above the table: the lever can swing to -15 deg and a kitchen scale 10..30 mm high still fits under the foot
    FLOOR_T=2.0,
    WALL_X=13.0, WALL_TOP=52.0,      # wall half width (x) and top (z): covers the case screws at z = H_AX + 7.5 with a 4.5 mm web
    SHELF=(13.5, 15.5), SHELF_W=4.0, # case end rests on two 4 mm shelves (z 13.5..15.5) so the cable can drop between them: z = H_AX - 24.5 = 15.5 is the case end
    LIP_H=4.0,                       # side lips on the shelf (x = +-(W/2 + SLOT_CLEAR)): the case width gauge
    TRAVEL_DEG=(-15.0, 40.0),        # lever travel the stand allows (table / scale below, pointer scale above); the software never goes outside
    SCALE_DEG=(-15, 42),             # angle scale range
    SCALE_R=(41.0, 50.0), NEEDLE_R=48.5,   # scale band radii (comb on the outer edge) and needle tip radius
    LEVER_HOLES=(25.0, 50.0, 75.0, 100.0), LEVER_HOLE_D=3.4,
    LEVER_R=(12.0, 5.5), LEVER_L=100.0, LEVER_T=YOKE_T,
    FOOT_R=100.0, FOOT_D=9.0,        # stall foot: a 4 mm radius bump whose lowest point is FOOT_D below the lever centre line, at FOOT_R along it
    RING=dict(bore=SERVO['horn_d'] + 0.6),   # horn-axis gauge hole: 0.3 mm radial play over the 16 mm horn
    # stand footprint (x0, x1, y0, y1) mm: the three tape groups under the floor (see check_test_stand.py)
    FLOOR=dict(rear=(-54.0, -14.0, -38.0, 26.0), rear_window=(-48.0, -20.0, -30.0, 6.0),
               mid=(-14.0, 16.0, -38.0, 26.0), ski=(16.0, 64.0, -38.0, 26.0)),
    TAPE_NCM2=5.0, TAPE_SAFETY=3.0,  # the BOM's tape: 5 N/cm2 pull-off, the same safety factor as params.TAPE
    TABLE_EDGE_X=16.0,               # hanging tests: the table edge runs across the stand at the front of the mid group
)
