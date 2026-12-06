# Lessons 8 to 10: talking to servos, pairs, and finding bugs

```powershell
cd "C:\path\to\arm\practice\lessons"
```

Nothing in these lessons needs a servo, and nothing is sent anywhere.

---

## Lesson 8: Servo messages

Every message is a row of bytes (numbers 0 to 255, usually written in hex):

```text
FF FF   ID   LENGTH   INSTRUCTION   PARAMETERS...   CHECKSUM
```

- `FF FF` means "a message starts here".
- `LENGTH` is the number of parameters + 2.
- `INSTRUCTION`: 1 = are you there (ping), 2 = read, 3 = write, 0x83 = write to many servos at once.
- `CHECKSUM` catches damage: add up everything after `FF FF`, flip every bit, keep the low 8 bits.

**By hand:** ping servo 1. ID 1, length 2, instruction 1. The sum is 4. Flipping the bits of 4 gives 251, which is `FB`. So the message is `FF FF 01 02 01 FB`.

**Numbers over 255** take two bytes, low one first: 2048 = 8 × 256 + 0, so `00 08`.

See three real messages taken apart:

```powershell
C:\dev\arm_venv\Scripts\python.exe lesson08_decode.py
```

Now damage one byte and decode it yourself:

```powershell
C:\dev\arm_venv\Scripts\python.exe lesson08_decode.py ff ff 01 02 01 fa
```

### Write it

```powershell
notepad my_packets.py
```

```python
def checksum(body):
    """body = every byte after FF FF, without the checksum."""
    return ...                      # sum it, flip the bits with ~, keep the low 8 bits with & 0xFF


def word(v):
    """A number 0..65535 as two bytes, low one first."""
    return bytes([..., ...])        # v & 0xFF is the low byte, v >> 8 is the high byte


def packet(servo, instruction, params):
    body = bytes([servo, len(params) + 2, instruction]) + params
    return ...                      # FF FF (b"\xff\xff"), then body, then the checksum as one byte: bytes([...])


def parse(reply):
    """Take a reply apart: FF FF ID LENGTH ERROR PARAMS... CHECKSUM.
    Returns (servo, error, params), or None if it is too short or damaged."""
    if len(reply) < 6 or len(reply) < reply[3] + 4:
        return None
    end = reply[3] + 4              # where the message stops
    body = reply[2:end - 1]
    if checksum(body) != reply[end - 1]:
        return None
    return ...                      # (reply[2], reply[4], the bytes from 5 up to end - 1)
```

```powershell
C:\dev\arm_venv\Scripts\python.exe lesson08_check.py
```

**You should see** `checksum: right`, `word: right`, `packet: right`, `parse: right`, and `Your packets match Duet's.` If something's wrong, it shows the example that failed and a hint.

**Think about:** one wrong byte is always caught. Could *two* wrong bytes slip through? (Add 1 to one byte and take 1 from another.)

---

## Lesson 9: Pairs

The shoulder and elbow each have two servos facing each other. To turn the same way, their counts must go **opposite** ways around 2048.

```text
count = 2048 + sign x degrees x 4096/360 + trim
partner's count = 2 x 2048 - count
```

**The shoulder is geared 2:1** (printed pinion and sector). Its servo turns twice the arm angle, measured from the timing pose at 42.5 deg: `count = 2048 + sign x 2 x (degrees - 42.5) x 4096/360 + trim`. One count is then half a degree-step at the arm, trim counts are half as big, and a trim also preloads the gear lash. Your `my_pair.py` below is for a joint with a servo straight on it; `pairing.deg_to_counts` has `ratio` and `ref_deg` for the shoulder.

**Why it matters:** if the two disagree, they push against each other. Each count of difference is 2π/4096 rad, the servo pushes 8 N·m per radian (its `P` setting decides that, lesson 21), and half lands on the loaded one.

```powershell
notepad my_pair.py
```

```python
import math


def to_counts(deg, sign, trim):
    return round(...)               # the formula above


def to_degrees(count, sign, trim):
    return ...                      # the same formula backward


def partner(count):
    return ...                      # the other servo's count


def mismatch(a, b):
    """Servo 21 reads a (its sign is -1) and servo 22 reads b (sign +1). How many counts apart are they?"""
    return ...                      # turn both into the same direction, then subtract


def extra_torque(counts):
    """Extra N m on the loaded servo when the pair is this many counts apart."""
    return ...                      # 8 x the angle in radians, halved
```

```powershell
C:\dev\arm_venv\Scripts\python.exe lesson09_check.py
```

Now run the tests Duet wrote, which use pretend servos:

```powershell
C:\dev\arm_venv\Scripts\python.exe lesson09_run_tests.py
```

**You should see** `6 of 6 pass`.

**Break it on purpose.** Open the copy, find `return (~sum(body)) & 0xFF`, and delete the `~`:

```powershell
notepad C:\dev\arm_check\control\pairing.py
```

Run the tests again. You should drop to 5 of 6. (Only the message test notices, because the pretend servos use the same broken checksum. What does that tell you about testing a program with its own code?) **A test that can't fail tells you nothing.** Put the `~` back and check you're at 6 of 6.

---

## Lesson 10: Finding bugs

### The ones Duet's reviewers found

```powershell
C:\dev\arm_venv\Scripts\python.exe lesson10_bugs.py
```

**Look at bug 1.** The wrong roll sign is *invisible* at yaw 0, 45 and 90, and 44° off at 22. Why? (The error is twice the yaw, and the jaws are the same after a quarter turn of error.) What does that say about testing only round numbers?

**Bug 4 is still partly there.** A 180° swing in 0.6 s overshoots to 116.9°, past the 115° limit, because the servo can't brake that hard. So don't swing faster than 1 s.

### The ones found in this chat

`safer_pairing.py` is a layer on top of Duet's code that:
- listens while it moves, and stops and **holds** when a servo reports a fault or goes quiet;
- eases a joint back from past its limit;
- remembers a failed zeroing and refuses to start;
- stands the arm up in the park pose (shoulder 100, elbow -10; v3 has no spring, so a low pose drops) before switching off (`park_and_off`);
- uses the right stiffness (`k_servo`).

```powershell
C:\dev\arm_venv\Scripts\python.exe lesson10_safer_tests.py
```

```powershell
C:\dev\arm_venv\Scripts\python.exe lesson09_run_tests.py safer
```

| | Duet's | Safer |
|---|---|---|
| Fault during a move | Not noticed, keeps driving | Stops within 0.04 to 0.10 s and holds |
| A wire falls out | Not noticed | Stops after 0.76 s |
| Starting 10° past a limit | 170 to 311°/s | 8 to 10°/s |
| Zeroing failed, 8 counts off | Starts anyway | Refuses until zeroed again |
| Switching off | Falls at 1.4 m/s | Lowered first: 0.4 m/s |
| Duet's own tests | 6 of 6 | 6 of 6 |

**It has only been tested in simulation, and it isn't a cure-all:** while a servo keeps reporting a fault, `park_and_off` can't lower the arm, and the only choices are holding or dropping. Two things it can't know: whether your servos report faults the way the fake ones do, and whether a servo in overload goes limp by itself.

### The number everything depends on

The gravity help assumes each servo pushes 8 N·m per radian. *Newer (lesson 21): XGO published it. It depends on the servo's `P` setting and the voltage: about 0.84 at P = 5 and 6.0 V, about 8 at P = 48. The PC programs read both and set this by themselves, so you don't have to measure it. The exercise is still a good one.*

```powershell
C:\dev\arm_venv\Scripts\python.exe lesson10_stiffness.py
```

| Real stiffness | Level arm at power-on, help set for 8 | Help set for the real value | No help |
|---|---|---|---|
| 5 | sags 1.8° | 0.5° | 4.1° |
| 8 | sags 0.3° | 0.3° | 2.7° |
| 20 | **jumps up 1.8°** | 0.1° | 1.2° |

**How you could measure it** (an exercise, one servo on the bench, clamped, with a 100 mm arm on its horn):
1. Torque on, arm level. Read the position.
2. Hang a known weight on the end, and read it again.
3. Stiffness = torque ÷ angle. For 100 g at 100 mm: 0.0981 N·m. If it moved 8 counts: 8 × 2π/4096 = 0.01227 rad, so 0.0981 / 0.01227 = **8.0**.

**Think about:** one count is 0.088°. If the true answer is 8 counts but you could read 7 or 9, how far off could your stiffness be? What would you change to measure it better?
