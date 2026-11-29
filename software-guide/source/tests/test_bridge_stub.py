# Smoke test servo_bridge.py with stub rclpy + fake servos (catches logic/name errors)
import sys, types, math
sys.path.insert(0, '/home/user/guide/snippets')
import feetech_bus, joint_map, fake_servos
pkg = types.ModuleType('arm_driver'); pkg.__path__ = []
sys.modules['arm_driver'] = pkg
sys.modules['arm_driver.feetech_bus'] = feetech_bus
sys.modules['arm_driver.joint_map'] = joint_map
pkg.feetech_bus = feetech_bus; pkg.joint_map = joint_map
FAKE = fake_servos.FakeServoPort(ids=range(1, 9))
_orig_init = feetech_bus.FeetechBus.__init__
def _init(self, port, baud=1_000_000, timeout=0.02, echo=False, ser=None):
    _orig_init(self, port, baud, timeout, echo, ser=FAKE)
feetech_bus.FeetechBus.__init__ = _init

class Param:
    def __init__(self, v): self.value = v
class Logger:
    def info(self, m, **k): print('INFO', m)
    def warn(self, m, **k): print('WARN', m)
    def error(self, m, **k): print('ERR', m)
class Clock:
    def now(self):
        class T:
            def to_msg(self): return 'stamp'
        return T()
class Node:
    def __init__(self, name): self.name=name; self.pubs=[]; self.subs=[]; self.timers=[]
    def declare_parameter(self, n, v): return Param(v)
    def create_publisher(self, t, topic, q):
        p = types.SimpleNamespace(topic=topic, msgs=[]); p.publish = p.msgs.append; self.pubs.append(p); return p
    def create_subscription(self, t, topic, cb, q): self.subs.append((topic, cb))
    def create_timer(self, period, cb): self.timers.append((period, cb))
    def get_logger(self): return Logger()
    def get_clock(self): return Clock()
    def destroy_node(self): pass
rclpy = types.ModuleType('rclpy'); rclpy_node = types.ModuleType('rclpy.node'); rclpy_node.Node = Node
rclpy.node = rclpy_node
sys.modules['rclpy'] = rclpy; sys.modules['rclpy.node'] = rclpy_node
class JointState:
    def __init__(self): self.header = types.SimpleNamespace(stamp=None); self.name=[]; self.position=[]
sm = types.ModuleType('sensor_msgs'); smm = types.ModuleType('sensor_msgs.msg'); smm.JointState = JointState
sys.modules['sensor_msgs'] = sm; sys.modules['sensor_msgs.msg'] = smm

import servo_bridge
n = servo_bridge.ServoBridge()
assert n.subs[0][0] == '/servo/joint_commands' and n.pubs[0].topic == '/servo/joint_states'
cmd = JointState(); cmd.name = ['shoulder', 'elbow', 'not_a_joint']; cmd.position = [0.5, -1.0, 9.0]
n.on_command(cmd)
n.timers[0][1]()
msg = n.pubs[0].msgs[-1]
d = dict(zip(msg.name, msg.position))
print({k: round(v, 3) for k, v in d.items()})
assert abs(d['shoulder'] - 0.5) < 0.002 and abs(d['elbow'] + 1.0) < 0.002 and abs(d['base_yaw']) < 1e-9
# torque enabled on all 8
assert all(FAKE.mem[i][40] == 1 for i in range(1, 9))
# NaN commands (sent before controllers start) and unknown-only names are ignored
nan = JointState(); nan.name = ['shoulder', 'elbow']; nan.position = [float('nan'), float('nan')]
n.on_command(nan)
only = JointState(); only.name = ['not_a_joint']; only.position = [1.0]
n.on_command(only)
n.timers[0][1](); d = dict(zip(n.pubs[0].msgs[-1].name, n.pubs[0].msgs[-1].position))
assert abs(d['shoulder'] - 0.5) < 0.002, d
print('bridge stub test OK')
