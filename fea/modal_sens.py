"""Frequency sensitivities of the beam-network model: servo stiffness, plastic stiffness, mass changes. Writes results/modal_sens.json."""
import json, os
import numpy as np
import modal as MD
Cd = MD.load_C()
def f12(Cd_, kscale=1.0, dm=None, payload=50.0):
    r = MD.report(Cd_, kscale=kscale, dm=dm, payload_g=payload)['plastic_and_servo']['modes']
    return [m['f_Hz'] for m in r[:4]]
out = {'baseline': f12(Cd)}
out['servo_stiffness_x2'] = f12(Cd, 2.0)
out['servo_stiffness_x0.5'] = f12(Cd, 0.5)
out['plastic_E_x2 (C/2)'] = f12({k: (None if v is None else v / 2) for k, v in Cd.items()})
out['links_5.6g_lighter (upper-2.2, fore-2.1, roll-1.3)'] = f12(Cd, dm={'upper': -2.2, 'fore': -2.1, 'roll': -1.3})
out['payload_0g'] = f12(Cd, payload=0.0)
out['payload_100g'] = f12(Cd, payload=100.0)
json.dump(out, open(os.path.join(MD.RES, 'modal_sens.json'), 'w'), indent=1)
print(json.dumps(out, indent=1))
