"""Task 3: camera FFC across wrist pitch and roll - path length, service loop and fatigue-strain estimates (hand calculations, no sim).
Ribbon: 15-pin 1.0 mm pitch FFC (w = 16 mm, t = 0.30 mm for the usual PET/tin-copper type; 0.12 mm for a polyimide flex type), or 22-pin 0.5 mm (w = 11.5 mm)."""
import math, json, sys, os
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'cad'))
from params import *
import parts as P
out = {}
# --- path lengths in mm (along the arm), from CAD parameters
cam_c = list(P.CAM_C)
out['camera_board_centre_roll_frame_mm'] = [round(float(v), 1) for v in cam_c]
paths = {
    'boards on forearm (x 14..52): tray end -> wrist pitch axis': (L3 + 0) - 52.0,                  # forearm frame: pitch axis at x = L3 = 100
    'pitch loop (service loop over the wrist, bend radius 10)': 2 * math.pi * 10 * 0.75,
    'wrist bracket top: pitch axis -> roll horn face': ROLL_FACE_X,
    'roll crossing helix (r = 15, +-95 deg -> 190 deg of wrap = 0.53 turn)': 2 * math.pi * 15 * 190 / 360,
    'gripper cover: roll horn face -> camera': abs(cam_c[0]) + 10.0,
}
out['path_mm'] = {k: round(v, 1) for k, v in paths.items()}
out['total_ribbon_mm'] = round(sum(paths.values()), 0)
# --- twist (straight ribbon twisted theta over length l): edge strain = sqrt(1 + (w theta / 2 l)^2) - 1
def twist_strain(w, th_deg, l):
    return math.sqrt(1 + (w * math.radians(th_deg) / (2 * l)) ** 2) - 1
tw = {}
for w, nm in ((16.0, '15-pin 1.0 mm (16 mm wide)'), (11.5, '22-pin 0.5 mm (11.5 mm wide)'), (8.0, 'folded to 8 mm')):
    for l in (46, 80, 120, 200):
        tw[f'{nm}, twist length {l} mm'] = round(100 * twist_strain(w, 95, l), 2)
out['twist_edge_strain_pct_at_roll_pm95'] = tw
# --- bend (flat ribbon around radius R): eps = t / (2 R)
out['bend_strain_pct'] = {f'R={R} mm, t={t} mm': round(100 * t / (2 * R), 2) for R in (8, 10, 15) for t in (0.30, 0.12)}
out['guideline'] = 'copper foil in flex: about 0.2-0.5 % strain for >1e5 cycles (rule of thumb, rolled-annealed Cu on polyimide); cheap tin-copper PET FFC is made for static or occasional flex'
print(json.dumps(out, indent=1))
json.dump(out, open('results_ffc.json', 'w'), indent=1)
