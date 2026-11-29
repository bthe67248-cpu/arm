import sys, io, json, math, base64
sys.path.insert(0, '/home/user/guide/snippets')
import numpy as np, cv2
from scipy.spatial.transform import Rotation as Rot

# ---------- hand-eye (eye-to-hand) recovers T_base_cam
import hand_eye as he
rng = np.random.default_rng(3)
def rand_T(rs=1.0, ts=0.2):
    T = np.eye(4); T[:3,:3] = Rot.from_rotvec(rng.normal(size=3)*rs).as_matrix(); T[:3,3] = rng.normal(size=3)*ts; return T
T_base_cam = rand_T(); T_base_cam[:3,3] = [0.25, 0.0, 0.6]
T_grip_marker = rand_T(0.3, 0.03)
A, B = [], []
for _ in range(15):
    Tbg = rand_T(1.0, 0.1); Tbg[:3,3] += [0.2, 0, 0.15]
    A.append(Tbg); B.append(he.invert(T_base_cam) @ Tbg @ T_grip_marker)
est = he.calibrate_eye_to_hand(A, B)
assert np.allclose(est, T_base_cam, atol=1e-6), (est, T_base_cam)
print('hand-eye eye-to-hand OK')

# ---------- marker_pose on a rendered marker
K = np.array([[600,0,320],[0,600,240],[0,0,1]], float); dist = np.zeros(5)
mk = cv2.aruco.generateImageMarker(cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50), 7, 200)
mk = cv2.copyMakeBorder(mk, 40, 40, 40, 40, cv2.BORDER_CONSTANT, value=255)  # 280x280, marker 200 px
# place marker of side 0.03 m at z=0.4 facing camera: marker px size = 600*0.03/0.4 = 45 px; scale image 280 -> 63
img = np.full((480, 640), 255, np.uint8)
s = 45/200.0
M = np.array([[s,0,320-140*s],[0,s,240-140*s]], float)
img = cv2.warpAffine(mk, M, (640,480), borderValue=255)
T = he.marker_pose(img, K, dist, 0.03)
assert T is not None
print('marker t =', T[:3,3].round(4), 'z-axis', T[:3,2].round(3))
assert abs(T[2,3]-0.4) < 0.01 and abs(T[0,3]) < 0.003 and abs(T[1,3]) < 0.003
assert T[2,2] < -0.99, 'marker z should point back at camera'

# ---------- camera calibration on synthetic views
import calibrate_camera as cc
sq_px = 40
board = np.full(((cc.PATTERN[1]+1)*sq_px + 80, (cc.PATTERN[0]+1)*sq_px + 80), 255, np.uint8)
for r in range(cc.PATTERN[1]+1):
    for c in range(cc.PATTERN[0]+1):
        if (r+c) % 2 == 0:
            board[40+r*sq_px:40+(r+1)*sq_px, 40+c*sq_px:40+(c+1)*sq_px] = 0
Ktrue = np.array([[500,0,320],[0,500,240],[0,0,1]], float)
import tempfile, os
tmp = tempfile.mkdtemp(); paths = []
m_per_px = cc.SQUARE_M / sq_px
for i in range(14):
    R = Rot.from_euler('xyz', [rng.uniform(-0.5,0.5), rng.uniform(-0.5,0.5), rng.uniform(-0.3,0.3)]).as_matrix()
    t = np.array([rng.uniform(-0.05,0.0), rng.uniform(-0.04,0.0), rng.uniform(0.35,0.5)])
    # board pixel (x,y) -> board metres ((x-40)*m, (y-40)*m) so inner corner (0,0) is at metres origin + 1 square
    S = np.array([[m_per_px,0,-(40+sq_px)*m_per_px],[0,m_per_px,-(40+sq_px)*m_per_px],[0,0,1]])
    H = Ktrue @ np.column_stack([R[:,0], R[:,1], t]) @ S
    view = cv2.warpPerspective(board, H, (640,480), borderValue=128)
    p = os.path.join(tmp, f'v{i}.png'); cv2.imwrite(p, view); paths.append(p)
rms, K, d, n = cc.calibrate(paths)
print('calib: used', n, 'rms', round(rms,3), 'fx fy', K[0,0].round(1), K[1,1].round(1), 'cx cy', K[0,2].round(1), K[1,2].round(1))
assert n >= 10 and abs(K[0,0]-500) < 10 and abs(K[1,1]-500) < 10

# ---------- A010 parser with a synthetic frame
import a010
class FakePort:
    def __init__(self, data): self.buf = bytearray(data)
    def read(self, n): out = bytes(self.buf[:n]); del self.buf[:n]; return out
    def write(self, d): pass
    def reset_input_buffer(self): pass
pix = (np.arange(10000) % 256).astype(np.uint8)
def make_frame(include_tail_in_len):
    body = bytes(16) + pix.tobytes()
    L = len(body) + (2 if include_tail_in_len else 0)
    head = b'\x00\xff' + L.to_bytes(2,'little')
    chk = sum(head + body) & 0xFF
    return head + body + bytes([chk, 0xDD])
for inc in (True, False):
    cam = a010.A010(None, ser=FakePort(b'\x12\x34garbage' + make_frame(inc)))
    f = cam.read_frame()
    assert f.shape == (100,100) and (f.ravel() == pix).all()
print('A010 parser OK (both length conventions)')
assert abs(a010.to_mm(np.array([255]))[0] - 2500) < 1
assert a010.to_mm(np.array([100]), unit=5)[0] == 500
xyz = a010.pixel_to_xyz(49.5, 49.5, 600); assert np.allclose(xyz, [0,0,600])
dm = np.full((100,100), 600.0); dm[40:60,40:60] = 550
assert a010.object_height_mm(dm, (40,40,60,60), 600) == 50
print('A010 helpers OK, FX FY', round(a010.FX,1), round(a010.FY,1))

# ---------- Vision AI reader with fake lines
import vision_ai as va
jpg = cv2.imencode('.jpg', np.zeros((8,8,3),np.uint8))[1].tobytes()
lines = [b'\r{"type": 0, "name": "INVOKE", "code": 0, "data": {"model": {"id": 1}}}\n',
         b'\r{"type": 1, "name": "INVOKE", "code": 0, "data": {"count": 1, "boxes": [[120, 90, 40, 30, 88, 0]], "image": "' + base64.b64encode(jpg) + b'"}}\n',
         b'\r{"type": 1, "name": "INVOKE", "code": 0, "dat\n',
         b'\r{"type": 1, "name": "INVOKE", "code": 0, "data": {"count": 0, "boxes": []}}\n']
class LinePort:
    def __init__(self, lines): self.lines = list(lines); self.sent = []
    def readline(self):
        if not self.lines: raise StopIteration
        return self.lines.pop(0)
    def write(self, d): self.sent.append(d)
cam = va.VisionAI(None, ser=LinePort(lines)); cam.start()
assert cam.ser.sent == [b'AT+INVOKE=-1,0,1\r']
ev = cam.events()
d1 = next(ev); assert va.boxes(d1) == [(120, 90, 40, 30, 88, 0)] and va.jpeg(d1) == jpg
d2 = next(ev); assert va.boxes(d2) == []
print('Vision AI reader OK')
