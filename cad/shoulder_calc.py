"""Hand calcs for the v3 shoulder (Lewis, bearings, pin/journal, Oldham faces, cheek). Run: python shoulder_calc.py"""
import math
from params import SH_GEAR, SH_CENTER_DIST
m = SH_GEAR['m']; b = SH_GEAR['face']
rp = 16 * m / 2; rb1 = rp * math.cos(math.radians(20)); rb2 = 32 * m / 2 * math.cos(math.radians(20))
aw = math.degrees(math.acos((rb1 + rb2) / SH_CENTER_DIST))
r1 = rb1 / math.cos(math.radians(aw))            # operating pitch radius, pinion
PLA_S, PLA_F = 40.0, 20.0
cases = {'(a) 100 g hold, 0.44 N.m/side': 0.44, '(b) one servo stall 1.18 N.m': 1.18}
print(f'operating pressure angle {aw:.2f} deg, pinion operating pitch radius {r1:.3f} mm')
for name, T in cases.items():
    Wt = T * 1000 / r1; Fn = Wt / math.cos(math.radians(aw))
    out = [f'{name}: Wt {Wt:.1f} N, Fn {Fn:.1f} N']
    for tag, Y in (('pinion', 0.296), ('gear', 0.365)):
        s = Wt / (b * m * Y)
        out.append(f'{tag} {s:.1f} MPa SF static {PLA_S/s:.2f} fatigue {PLA_F/s:.2f}')
    print('; '.join(out))
    # pinion shaft: bearings A (inboard, x=14.0 from tooth centre) / B; tooth centre at y 41, bearings 49-56, 56-63
    # tooth centre y 41, bearing centres y 52.5 and 59.5 (7 mm apart)
    # two bearings 7 mm apart: lever arms from tooth centre dA=14.5 dB=21.5 -> reactions
    RB = Fn * 11.5 / 7.0; RA = Fn + RB
    print(f'   bearing reactions A {RA:.0f} N (inboard), B {RB:.0f} N (outboard)  vs 608 static ~1370 N')
    M = Fn * 8.0    # journal bending at the bearing face (tooth centre y 41 to y 49)
    d = 8.0
    sb = 32 * M / (math.pi * d**3); tau = 16 * T * 1000 / (math.pi * d**3)
    vm = math.sqrt(sb**2 + 3 * tau**2)
    print(f'   journal d8 at bearing A: bending {sb:.1f} MPa, torque shear {tau:.1f} MPa, von Mises {vm:.1f} MPa, SF {PLA_S*0.6/vm:.2f} (0.6 layer derate)')
    # fixed pin d8 on the cheek (cantilever, load Fn at gear mid-plane ~12 mm from cheek face)
    Mp = Fn * 6.0; sp = 32 * Mp / (math.pi * 8**3)
    print(f'   plate pin bending {sp:.1f} MPa (pin printed lying in cheek layers), arm bearing load {Fn:.0f} N')
    # Oldham coupling: two stages in series, each a couple of two loaded faces at the contact radius (hub stage 9.25, pin stage 7.25 mm: the shortest engagement, see fea/misalign.py)
    for stage, rc in (('hub', 9.25), ('pin', 7.25)):
        print(f'   Oldham {stage} stage: {T * 1000 / (2 * rc):.1f} N on each of 2 faces (contact radius {rc} mm), no radial load on the servo shaft')
    # cheek couple
    cpl = Wt * (rb1 + rb2) / math.cos(math.radians(aw)) * 0 + Fn * (rb1 + rb2)
    print(f'   cheek tooth-force couple {cpl/1000:.2f} N.m -> flange screw tension ~{cpl / 14.5:.0f} N (couple over a 14.5 mm lever)')
# cheek stiffness at the pivot (out-of-plane), cantilever from the 3 mm flange/beam, L = 48
E = 3000.0; I = 16 * 16**3 / 12 * 0 + 4100.0; L = 48.0
for F in (20.0, 100.0):
    print(f'cheek tip deflection under {F:.0f} N: {F*L**3/(3*E*I):.2f} mm (+~0.8 mm tongue slack)')
