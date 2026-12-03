"""Mass model: printed parts at a chosen infill (walls + skins solid), bought parts from online weights.

Printed part mass = density * (shell + infill * (volume - shell)), with
shell = side faces x WALL_MM + top/bottom faces x SKIN_MM, in the part's print orientation,
capped at the part volume (thin plates come out nearly solid, which is what a slicer does).
"""
import math
import numpy as np

PLA_DENSITY = 1.24e-3        # g/mm^3, PLA
WALL_MM = 1.2                # 3 perimeters x 0.4 mm nozzle (recommended print setting)
SKIN_MM = 0.8                # 4 top / 4 bottom layers x 0.2 mm
INFILLS = (0.30, 0.50)       # the range John prints at; 0.50 is the heavy case used for torque
SOLID_PARTS = {'yaw_cross': 1.0, 'horn_coupler': 1.0, 'yaw_shaft': 1.0, 'base_block': 1.0, 'tower_upper': 1.0,
               'pinion_L': 1.0, 'pinion_R': 1.0, 'shoulder_coupler_L': 1.0, 'shoulder_coupler_R': 1.0, 'shoulder_oldham_L': 1.0, 'shoulder_oldham_R': 1.0}   # printed solid on purpose (base: stiff and heavy where it matters, ~ 270 g; v3 shoulder: the pinions with their teeth, Oldham pockets and journals, and the Oldham hubs and discs)


def R_axis(axis, deg):
    a = math.radians(deg); axis = np.array(axis, float) / np.linalg.norm(axis)
    K = np.array([[0, -axis[2], axis[1]], [axis[2], 0, -axis[0]], [-axis[1], axis[0], 0]])
    return np.eye(3) + math.sin(a) * K + (1 - math.cos(a)) * K @ K


# same print orientations as build.py (kept here so the sim does not need cadquery)
PRINT_R = {
    'upper_arm_plate_L': R_axis((1, 0, 0), 90), 'upper_arm_plate_R': R_axis((1, 0, 0), -90),
    'shoulder_cheek_L': R_axis((1, 0, 0), -90), 'shoulder_cheek_R': R_axis((1, 0, 0), 90),
    'pinion_L': R_axis((1, 0, 0), 90), 'pinion_R': R_axis((1, 0, 0), -90),
    'shoulder_coupler_L': R_axis((1, 0, 0), 90), 'shoulder_coupler_R': R_axis((1, 0, 0), -90),
    'shoulder_oldham_L': R_axis((1, 0, 0), 90), 'shoulder_oldham_R': R_axis((1, 0, 0), -90),
    'forearm_plate_L': R_axis((1, 0, 0), 90), 'forearm_plate_R': R_axis((1, 0, 0), -90),
    'gripper_frame': R_axis((0, 1, 0), -90), 'gripper_cover': np.eye(3),
    'mast_corner': R_axis((1, 0, 0), 135), 'a010_holder': R_axis((1, 0, 0), 135),
    'timing_rest': R_axis((1, 0, 0), 90),                                              # assembly aid (cad/timing_rest.py), NOT in the arm's totals
    'stand_lever': R_axis((1, 0, 0), 90), 'stand_gauge': R_axis((1, 0, 0), 180),      # servo test stand (cad/test_stand.py); NOT in the arm's mass totals
}


def print_mass_g(name, mesh, infill):
    """mesh in mm (trimesh). Returns (grams, solid fraction of the part)."""
    R = PRINT_R.get(name, np.eye(3))
    n = mesh.face_normals @ R.T
    t = np.where(np.abs(n[:, 2]) > 0.7, SKIN_MM, WALL_MM)
    shell = float((mesh.area_faces * t).sum())
    V = float(mesh.volume)
    f = min(1.0, shell / V)
    fill = SOLID_PARTS.get(name, infill)
    return PLA_DENSITY * V * (f + (1 - f) * fill), f


# ---- bought parts, grams, with where the number came from ----
SERVO_G = 21.0      # HD-1910-C001 / HD1910M supplier sheet A/0 (2026-09-07): 21 +/- 2 g (quoted in the XGO-Duck BOM)
BOUGHT = {
    'hd1910m_servo':        (21.0, 'Feetech HD-1910-C001 supplier sheet, 21 +/- 2 g (via XGO-Duck docs/BOM.md); retailers list no weight'),
    'grove_vision_ai_v2':   (11.0, 'Botland listing 0.011 kg; an Amazon listing gives about 9 g; Seeed lists none'),
    'xiao_esp32s3':         (4.0, 'Distrelec gross weight 4 g incl. package (board is lighter); +1 g for the U.FL antenna'),
    'xiao_antenna':         (1.0, 'estimate, small U.FL patch antenna'),
    'ov5647_62':            (3.0, 'PiShop: just over 3 g bare; OpenELab gives 20 g but that is a packaged estimate'),
    'ov5647_ffc_mount':     (2.0, 'estimate: short 15-pin FFC, foam tape, zip tie, 4 M2 standoffs'),
    'maixsense_a010':       (10.0, 'CNX Software spec list: about 10 g (40.7 x 23.25 x 10.5 mm)'),
    'bearing_608zz':        (12.0, 'NSK datasheet 12.2 g, SKF 12.1 g, Solarbotics 11.2 g'),
    'tube_20x20x1.5_per_mm': (0.30, 'Hubo 0.299 kg/m, Zalonis 0.30 kg/m; 111 mm^2 x 2.7 g/cc = 0.30 g/mm'),
    'm2x6_screw':           (0.15, 'steel M2x6, calculated'),
    'm3_screw':             (0.8, 'steel M3x12 socket head, calculated'),
    'm3x30_screw_nut':      (2.3, 'steel M3x30 + nut, calculated'),
    'm3x12_16_screw':       (1.1, 'steel M3x12 socket head, calculated (older name, the tower and mast screws are M3x12 now)'),
    'm3x12_alu_screw':      (0.37, '7075 aluminium M3x12 socket head, calculated (2.81 g/cm3, about a third of steel)'),
    'm3_nut':               (0.4, 'steel M3 hex nut DIN 934, 5.5 AF x 2.4, calculated'),
    'servo_lead_150mm':     (2.0, 'estimate: 3 x 26 AWG x 150 mm + two 2.0 mm housings'),
    'cam_power_pair_per_m': (12.0, 'two 22 AWG silicone wires, ~6 g/m each (typical listings); 5 V feed to the camera stack'),
}
