import sys, json, math, os, tempfile
sys.path.insert(0, '/home/user/guide/snippets')
import numpy as np
import teach_replay as tr, track
from feetech_bus import FeetechBus
from fake_servos import FakeServoPort
import builtins, time
time.sleep = lambda s: None
fake = FakeServoPort(ids=range(1, 9)); bus = FeetechBus(None, ser=fake)
assert abs(tr.min_jerk(0)) < 1e-12 and abs(tr.min_jerk(1) - 1) < 1e-12 and abs(tr.min_jerk(0.5) - 0.5) < 1e-12
# teach: simulate user moving servo 2 between saves
answers = iter(['', '', 'q']); moves = iter([2500, 1500])
def fake_input(prompt):
    a = next(answers)
    if a == '':
        fake.mem[2][56:58] = int(next(moves)).to_bytes(2, 'little')
    return a
builtins.input = fake_input
p = os.path.join(tempfile.mkdtemp(), 'wp.json')
tr.teach(bus, p)
pts = json.load(open(p)); assert pts[0]['2'] == 2500 and pts[1]['2'] == 1500
assert all(fake.mem[i][40] == 0 for i in range(1, 9))
tr.replay(bus, p, seconds_per_move=0.2)
assert bus.read_position(2) == 1500 and all(fake.mem[i][40] == 1 for i in range(1, 9))
print('teach/replay OK')
# tracker
t = track.Tracker()
for _ in range(30):
    t.update_detection({'boxes': [[120, 110, 20, 20, 90, 0], [50, 50, 10, 10, 95, 1]]})
assert np.allclose(t.goal, track.pixel_to_table(120, 110), atol=1e-3), t.goal
outs = [t.step() for _ in range(5)]
assert all(o is not None for o in outs)
assert np.linalg.norm(t.cmd - np.array([0.22, 0])) <= 5 * track.MAX_STEP + 1e-9
for _ in range(200): t.step()
assert np.allclose(t.cmd, t.goal, atol=1e-9)
print('tracker OK, final targets', outs[-1])
