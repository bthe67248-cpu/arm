"""Lesson 15: practice giving servos their numbers with the guide's real set_id.py, on pretend servos.

    python lesson15_set_id.py 1 11       old number, new number
    python lesson15_set_id.py            shows the mistakes you can make
"""
import contextlib
import io
import os
import runpy
import sys

sys.dont_write_bytecode = True
SNIPPETS = r"C:\dev\arm_check\software-guide\snippets"
sys.path.insert(0, SNIPPETS)
import feetech_bus as fb
import fake_servos as fs


class Port(fs.FakeServoPort):
    """Pretend servos that really take a new number, and only when their memory is unlocked."""
    def __init__(self, ids=(1,), quirk=False):
        super().__init__(ids)
        self.quirk = quirk
        for m in self.mem.values():
            m[fb.ADDR_LOCK] = 1

    def write(self, data):
        if self.quirk:                                  # some HD-1910s miss the first message after a pause
            self.quirk = False
            self.log.append(bytes(data))
            return
        before = {k: bytes(v) for k, v in self.mem.items()}
        super().write(data)
        if data[4] == fb.WRITE and data[5] < 40 and data[5] != fb.ADDR_LOCK:
            m = self.mem.get(data[2])
            if m is not None and before[data[2]][fb.ADDR_LOCK] == 1:
                m[:] = before[data[2]]                  # locked: the servo says ok but ignores it
        self.mem = {m[fb.ADDR_ID]: m for m in self.mem.values()}


def run(port, old, new):
    fb.serial.Serial = lambda *a, **k: port
    argv, sys.argv = sys.argv, ["set_id.py", "COM5", str(old), str(new)]
    out = io.StringIO()
    try:
        with contextlib.redirect_stdout(out):
            runpy.run_path(os.path.join(SNIPPETS, "set_id.py"))
    except AssertionError as e:
        return f"refused: {e}"
    finally:
        sys.argv = argv
    return out.getvalue().strip()


if len(sys.argv) == 3:
    try:
        old, new = int(sys.argv[1]), int(sys.argv[2])
    except ValueError:
        sys.exit("Give two numbers: the old one and the new one, for example 1 11")
    if not 0 < new < 254:
        sys.exit("A servo's number must be 1 to 253.")
    p = Port((1,))
    print("one factory servo on the bus, number 1")
    print("   ", run(p, old, new))
    print("    servos now:", sorted(p.mem), " memory locked again:", all(m[fb.ADDR_LOCK] == 1 for m in p.mem.values()))
else:
    print("all eight, one at a time:")
    for new in (11, 21, 22, 31, 32, 41, 51, 61):
        p = Port((1,))
        r = run(p, 1, new)
        print(f"    1 -> {new}: {r}; now {sorted(p.mem)}, locked again: {p.mem[new][fb.ADDR_LOCK] == 1}")
    print("wrong old number:            ", run(Port((7,)), 1, 11))
    print("number already used:         ", run(Port((1, 11)), 1, 11))
    print("nothing plugged in:          ", run(Port(()), 1, 11))
    p = Port((1,), quirk=True)
    print("first message missed:        ", run(p, 1, 11), "| run it again:", run(p, 1, 11))
    p = Port((1, 2))
    p.mem[2][fb.ADDR_ID] = 1
    print("two factory servos at once:   NOT simulated. Both answer together and the bytes mix up, so plug in ONE servo only.")
