"""Check of the beam-network frequency model: CalculiX *FREQUENCY of the upper-arm link (clamped at the proximal horns, point
masses at the distal servo patches) against f = 1/(2 pi) sqrt(1/((m_tip + 0.24 m_link) C_zz)) from the same link's static 6x6 flexibility.
    python validate_modal.py [h]   (writes results/validate_modal.json)"""
import sys, json, math, os
import numpy as np
import fe, models

h = float(sys.argv[1]) if len(sys.argv) > 1 else 3.0
M, itfs, masses = models.pair_link('upper', h=h)
m_each = 0.15e-3            # tonne per servo patch (0.15 kg each: 0.3 kg of servo + payload hanging off the elbow)
M.masses = [('distA', m_each), ('distB', m_each)]
freqs = M.solve([], tag=f'modal_upper_h{h}', modal=4)
r = json.load(open(os.path.join(fe.HERE, 'results', 'upper_arm_h3.0.json' if h == 3.0 else 'upper_arm.json')))
C = np.array(r['compliance_6x6'])
m_link = sum(b.mass_g for b in M.bodies.values()) * 1e-3          # kg
mt = 2 * m_each * 1e3                                              # kg
out = dict(h=h, fe_freqs_Hz=[round(f, 2) for f in freqs], m_link_kg=round(m_link, 4), m_tip_kg=mt)
for nm, k in (('bend_z', 2), ('bend_y', 1), ('axial_x', 0)):
    for mm, lab in ((mt, 'tip_only'), (mt + 0.24 * m_link, 'with_0.24m_link')):
        out[f'f_{nm}_{lab}_Hz'] = round(1 / (2 * math.pi) * math.sqrt(1.0 / (C[k, k] * 1e-3 * mm)) , 2)   # C mm/N -> m/N
json.dump(out, open(os.path.join(fe.HERE, 'results', 'validate_modal.json'), 'w'), indent=1)
print(json.dumps(out, indent=1))
