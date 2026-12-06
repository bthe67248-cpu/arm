"""FE builders for the yaw in-plane Oldham coupler (hub on the horn, floating cross disc, shaft flange with its teeth).
Load: torque T passes hub -> cross -> shaft through four contact patches per interface (a couple on each interface), each on the
OUTER-LIMIT engagement (the stub overlaps the tooth only over x = tooth start .. stub tip - stroke, i.e. the shortest engagement the offset allows), so the patch is the worst case.
    python run_yaw.py hub|cross|shaft [--h mm] [--tag t]
"""
import math
import numpy as np
import fe
from fe import Model, Interface, cyl_sel, any_sel
from params import *
import parts as P
import models as MD

C_ = COUPLER; O_ = YAWO; S_ = SHAFT
TIP = 0.3
X0 = C_['tooth_x'][0]                           # tooth start (hub, along x) = shaft tooth start along y
X1 = O_['stub_r'] - O_['stroke']                # stub tip at the largest slide that shortens the engagement
XC = 0.5 * (X0 + X1)                            # contact lever arm
WS = O_['stub_w'] / 2
YI = C_['tooth_y'][0]                           # inner face of a tooth (= stub half width + clear/2 at the stub)
ZC = (O_['z'][0] + TIP, O_['z'][1] - TIP)       # contact height: the stub's flank less the edge breaks
ZM = 0.5 * (ZC[0] + ZC[1])


def _sel(axis, val, lo, hi, zs, other, tol=0.03):
    """nodes on the plane coordinate[axis] = val, along-the-tooth coordinate(other axis index) in [lo, hi] (taken on |.|), z in zs"""
    a = axis; b = 1 - axis
    return lambda Pn: (np.abs(Pn[:, a] - val) <= tol) & (np.abs(Pn[:, b]) >= lo - 1e-6) & (np.abs(Pn[:, b]) <= hi + 1e-6) & (np.sign(Pn[:, b]) == other) & (Pn[:, 2] >= zs[0] - 1e-6) & (Pn[:, 2] <= zs[1] + 1e-6)


def hub_model(h=0.9, tag='yaw_hub'):
    b = MD.body('horn_coupler', h=h, hmin=0.25)
    M = Model(tag, [b])
    z0 = C_['z0']; z1 = z0 + C_['t']
    pts = [(6 * math.cos(math.radians(a)), 6 * math.sin(math.radians(a)), z0) for a in (0, 90, 180, 270)]
    under = lambda Pn: (np.abs(Pn[:, 2] - z0) <= 0.03) & (np.hypot(Pn[:, 0], Pn[:, 1]) >= SERVO['horn_center_d'] / 2 - 0.05) & (np.hypot(Pn[:, 0], Pn[:, 1]) <= SERVO['horn_d'] / 2 + 0.05)
    M.rigid_patch('horn', (0, 0, z0), [('horn_coupler', any_sel(*[cyl_sel(p, (0, 0, 1), 2.6, -0.05, C_['t'] + 0.05) for p in pts], under))], fix='all')
    # hub tooth at +x on the y < 0 side (inner face y = -YI) and its twin at -x on the y > 0 side: the stub pushes them -y / +y
    t1 = lambda Pn: (np.abs(Pn[:, 1] + YI) <= 0.03) & (Pn[:, 0] >= X0 - 1e-6) & (Pn[:, 0] <= X1 + 1e-6) & (Pn[:, 2] >= ZC[0] - 1e-6) & (Pn[:, 2] <= ZC[1] + 1e-6)
    t2 = lambda Pn: (np.abs(Pn[:, 1] - YI) <= 0.03) & (Pn[:, 0] <= -X0 + 1e-6) & (Pn[:, 0] >= -X1 - 1e-6) & (Pn[:, 2] >= ZC[0] - 1e-6) & (Pn[:, 2] <= ZC[1] + 1e-6)
    M.rigid_patch('t1', (XC, -YI, ZM), [('horn_coupler', t1)])
    M.rigid_patch('t2', (-XC, YI, ZM), [('horn_coupler', t2)])
    return M, [Interface('t1', (XC, -YI, ZM), ['t1']), Interface('t2', (-XC, YI, ZM), ['t2'])], {'t1': [1], 't2': [1]}, dict(xc=XC)


def shaft_model(h=0.9, tag='yaw_shaft_o'):
    s = S_
    b = MD.body('yaw_shaft', h=h, hmin=0.25)
    M = Model(tag, [b])
    zt = rel(TOWER['upper_bearing'][1])
    flats = lambda Pn: (np.abs(Pn[:, 0]) >= s['d_flat'] / 2 - 0.02) & (Pn[:, 2] >= zt - 1e-6) & (Pn[:, 2] <= s['top'] + 1e-6)
    M.rigid_patch('top', (0, 0, zt), [('yaw_shaft', flats)], fix='all')
    # shaft tooth at y > 0 on the x < 0 side (inner face x = -YI), twin at y < 0 on the x > 0 side (face x = +YI): the stub pushes them -x / +x
    t1 = lambda Pn: (np.abs(Pn[:, 0] + YI) <= 0.03) & (Pn[:, 1] >= X0 - 1e-6) & (Pn[:, 1] <= X1 + 1e-6) & (Pn[:, 2] >= ZC[0] - 1e-6) & (Pn[:, 2] <= ZC[1] + 1e-6)
    t2 = lambda Pn: (np.abs(Pn[:, 0] - YI) <= 0.03) & (Pn[:, 1] <= -X0 + 1e-6) & (Pn[:, 1] >= -X1 - 1e-6) & (Pn[:, 2] >= ZC[0] - 1e-6) & (Pn[:, 2] <= ZC[1] + 1e-6)
    M.rigid_patch('t1', (-YI, XC, ZM), [('yaw_shaft', t1)])
    M.rigid_patch('t2', (YI, -XC, ZM), [('yaw_shaft', t2)])
    return M, [Interface('t1', (-YI, XC, ZM), ['t1']), Interface('t2', (YI, -XC, ZM), ['t2'])], {'t1': [0], 't2': [0]}, dict(xc=XC)


def cross_model(h=0.5, tag='yaw_cross'):
    b = MD.body('yaw_cross', h=h, hmin=0.2)
    M = Model(tag, [b])
    # hub side: x stubs, faces y = -WS at +x (force +y), y = +WS at -x (force -y); shaft side: y stubs, faces x = -WS at +y (force +x), x = +WS at -y (force -x)
    g1 = lambda Pn: (np.abs(Pn[:, 1] + WS) <= 0.03) & (Pn[:, 0] >= X0 - 1e-6) & (Pn[:, 0] <= X1 + 1e-6) & (Pn[:, 2] >= ZC[0] - 1e-6) & (Pn[:, 2] <= ZC[1] + 1e-6)
    g2 = lambda Pn: (np.abs(Pn[:, 1] - WS) <= 0.03) & (Pn[:, 0] <= -X0 + 1e-6) & (Pn[:, 0] >= -X1 - 1e-6) & (Pn[:, 2] >= ZC[0] - 1e-6) & (Pn[:, 2] <= ZC[1] + 1e-6)
    p1 = lambda Pn: (np.abs(Pn[:, 0] + WS) <= 0.03) & (Pn[:, 1] >= X0 - 1e-6) & (Pn[:, 1] <= X1 + 1e-6) & (Pn[:, 2] >= ZC[0] - 1e-6) & (Pn[:, 2] <= ZC[1] + 1e-6)
    p2 = lambda Pn: (np.abs(Pn[:, 0] - WS) <= 0.03) & (Pn[:, 1] <= -X0 + 1e-6) & (Pn[:, 1] >= -X1 - 1e-6) & (Pn[:, 2] >= ZC[0] - 1e-6) & (Pn[:, 2] <= ZC[1] + 1e-6)
    M.rigid_patch('g1', (XC, -WS, ZM), [('yaw_cross', g1)]); M.rigid_patch('g2', (-XC, WS, ZM), [('yaw_cross', g2)])
    M.rigid_patch('p1', (-WS, XC, ZM), [('yaw_cross', p1)]); M.rigid_patch('p2', (WS, -XC, ZM), [('yaw_cross', p2)])
    R_ = O_['r']
    def near(pt):
        pt = np.asarray(pt, float)
        def f(Pn):
            bn = np.unique(b.bf_nodes.ravel())
            d = np.linalg.norm(Pn[bn] - pt, axis=1)
            sel = np.zeros(len(Pn), bool); sel[bn[np.argmin(d)]] = True
            return sel
        return f
    zm = 0.5 * (O_['z'][0] + O_['z'][1])
    pts = [(R_ * math.cos(math.radians(a)), R_ * math.sin(math.radians(a)), zm) for a in (45, 135, 225)]
    M.rigid_patch('s1', pts[0], [('yaw_cross', near(pts[0]))], fix=[1, 2, 3])
    M.rigid_patch('s2', pts[1], [('yaw_cross', near(pts[1]))], fix=[2, 3])
    M.rigid_patch('s3', pts[2], [('yaw_cross', near(pts[2]))], fix=[2])
    itfs = [Interface('g1', (XC, -WS, ZM), ['g1']), Interface('g2', (-XC, WS, ZM), ['g2']), Interface('p1', (-WS, XC, ZM), ['p1']), Interface('p2', (WS, -XC, ZM), ['p2'])]
    return M, itfs, {'g1': [1], 'g2': [1], 'p1': [0], 'p2': [0]}, dict(xc=XC)
