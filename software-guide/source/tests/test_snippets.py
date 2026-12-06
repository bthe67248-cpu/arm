import sys, math, itertools
sys.path.insert(0, '/home/user/guide/snippets')
import numpy as np
from feetech_bus import *
from fake_servos import FakeServoPort
import joint_map as jm
import arm_kinematics as ak

# --- protocol known answer: PING ID1 = FF FF 01 02 01 FB
assert build_packet(1, PING) == bytes.fromhex('FFFF010201FB'), build_packet(1,PING).hex()
# read present position of id 1: FF FF 01 04 02 38 02 checksum
p = build_packet(1, READ, bytes([56, 2]))
assert p.hex() == 'ffff0104023802' + format((~(1+4+2+56+2))&0xff,'02x'), p.hex()
print('read pkt', p.hex(' '))
# write goal 2048 to id 1
print('write pkt', build_packet(1, WRITE, bytes([42]) + u16(2048)).hex(' '))
# sync write len rule: LEN = (L+1)*N + 4
sw = build_packet(BROADCAST_ID, SYNC_WRITE, bytes([42,2, 1])+u16(1000)+bytes([2])+u16(3000))
assert sw[3] == (2+1)*2+4, sw[3]
print('sync write', sw.hex(' '))
assert sign_magnitude(0x8005) == -5 and sign_magnitude(5) == 5
assert sign_magnitude(0x0405, 10) == -5

fake = FakeServoPort(ids=(1,2,3,4,5,6,7,8))
bus = FeetechBus(None, ser=fake)
assert bus.ping(1) and not bus.ping(9)
bus.set_torque(1, True)
bus.move_many({1: 1000, 2: 3000})
assert bus.read_position(1) == 1000 and bus.read_position(2) == 3000 and bus.read_position(3) == 2048
r = bus.sync_read(56, 2, [1,2,3])
assert r == {1: u16(1000), 2: u16(3000), 3: u16(2048)}, r
st = bus.status(1); assert st['volts'] == 6.0 and st['temp_C'] == 25, st
# set id flow
bus.write(1, ADDR_LOCK, bytes([0])); bus.write(1, ADDR_ID, bytes([9]))
# fake keeps dict by old key; emulate re-key
fake.mem[9] = fake.mem.pop(1)
bus.write(9, ADDR_LOCK, bytes([1])); assert bus.ping(9)
print('driver + fake OK')

# --- joint map
t = jm.joints_to_targets({'shoulder': math.radians(30)})
assert t == {2: 1764, 3: 2332}, t
assert abs(math.degrees(jm.joint_angle_from_ticks('shoulder', t)) - 30) < 0.1
# clamp
c = jm.ServoCfg(1, +1, 2048, 1000, 3000); assert jm.rad_to_ticks(c, 10) == 3000
g = jm.ServoCfg(1, +1, 2048, ratio=2.0); assert jm.rad_to_ticks(g, math.radians(10)) - 2048 == round(2*10*4096/360)
print('joint map OK')

# --- kinematics: IK -> FK round trip
rng = np.random.default_rng(0)
n_ok = 0
for _ in range(5000):
    x, y, z = rng.uniform(-0.35, 0.35), rng.uniform(-0.35, 0.35), rng.uniform(-0.1, 0.5)
    phi = rng.uniform(-math.pi/2, 0.3)
    for eu in (True, False):
        q = ak.ik(x, y, z, phi, elbow_up=eu)
        if q is None: continue
        p, ph = ak.fk(q)
        assert np.allclose(p, [x, y, z], atol=1e-9), (p, x, y, z)
        assert abs(ph - phi) < 1e-9
        n_ok += 1
print('IK round trips', n_ok)
# elbow up means elbow above the shoulder-wrist line
q = ak.ik(0.25, 0, 0.10, 0.0, elbow_up=True)
elbow_z = ak.D1 + ak.L1*math.sin(q[1]); wrist_z = ak.D1 + ak.L1*math.sin(q[1]) + ak.L2*math.sin(q[1]+q[2])
line_z_at_elbow = ak.D1 + (wrist_z-ak.D1) * (ak.L1*math.cos(q[1]))/(ak.L1*math.cos(q[1])+ak.L2*math.cos(q[1]+q[2]))
assert elbow_z > line_z_at_elbow, 'elbow_up convention wrong'
print('elbow up check OK, q deg', np.degrees(q).round(2))
# DH FK equals geometric FK (position), and tip x-axis pitch matches phi
for _ in range(500):
    q = rng.uniform(-2, 2, 5)
    T = ak.fk_dh(q)
    p, ph = ak.fk(q)
    assert np.allclose(T[:3,3], p, atol=1e-12), (T[:3,3], p)
    # tip x axis direction: (cos phi cos q1, cos phi sin q1, sin phi)
    xa = T[:3,0]
    assert np.allclose(xa, [math.cos(ph)*math.cos(q[0]), math.cos(ph)*math.sin(q[0]), math.sin(ph)], atol=1e-12)
print('DH == geometric OK')
# numeric IK converges
qn, err = ak.ik_numeric(np.array([0.20, 0.05, 0.05]), q0=[0, 0.5, -1.0, -0.5])
assert err < 1e-5, err
print('numeric IK OK', err)
# main example values
q = ak.ik(0.20, 0.05, 0.05, phi=-math.pi/2)
print('example deg', np.degrees(q).round(1), ak.fk(q)[0].round(4))
