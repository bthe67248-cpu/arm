# First power-up, when you have the hardware

Everything here was tested **in simulation only**. Nobody has run this on a real servo. Go slowly, and stop if anything is different from what it says.

## The one rule

**Cutting power makes the arm fall.** In simulation it reaches the table in about 0.2 s, from any pose, at up to 1.7 m/s.

- Keep hands and face out of its whole reach (about 35 cm around the base).
- Foam under the arm.
- Use `park` to lower it before switching off. Your stop button is the DPS-150's output button. It's for emergencies, and it **drops** the arm.

## Before any servo

1. Print and check `fit_coupon` first (lesson 1 tells you which numbers matter).
2. Set the DPS-150 with its output **off**: **6.0 V**, **5.0 A**, over-voltage **6.5 V**. Then output on, nothing connected, and check plus and minus with the meter **at the servo plug**. The plug is signal, VCC, GND, and all three wires are black, so go by position and check with the meter. Output **off** before you plug anything in.
3. Wiring: the plan of 28 November (three branches from the WAGOs, the FE-URT-1 for signal only).

## One servo at a time, on the bench

```powershell
cd "C:\dev\arm_check\software-guide\snippets"
```

The adapter's port is in Device Manager under Ports. Replace `COM5` with yours, plug in **one** servo, clamp it, and number it. Do all eight: 11, 21, 22, 31, 32, 41, 51, 61. Write the number on each servo.

```powershell
C:\dev\arm_venv\Scripts\python.exe set_id.py COM5 1 11
```

**You don't have to measure the stiffness.** The programs read each servo's `P` and the voltage, and XGO's numbers do the rest (lesson 21). But one thing nobody has published, so test it on **one** servo: does it obey the current limit?

```powershell
cd "C:\path\to\arm\practice\pc_arm"
```

Read its settings first (nothing moves):

```powershell
C:\dev\arm_venv\Scripts\python.exe bench.py COM5 11
```

Then let it hold, and twist the horn slowly until it gives way. It must stay near 0.6 A:

```powershell
C:\dev\arm_venv\Scripts\python.exe bench.py COM5 11 limit 0.6
```

**If it says it does NOT obey, stop here and ask.** And how much does it wiggle? 0.5° or less is what the maker promises:

```powershell
C:\dev\arm_venv\Scripts\python.exe bench.py COM5 11 play
```

## After assembly (build guide to step 46, zero each joint)

```powershell
cd "C:\path\to\arm\practice\lessons"
```

**1. Are all eight there?** Nothing moves.

```powershell
C:\dev\arm_venv\Scripts\python.exe safer_tool.py COM5 scan
```

Every servo should answer with about 6.0 V, and the gains of both servos of a pair must be the same. If nothing answers, add `--echo`.

**2. Do they turn the right way?** Torque is off, so hold the arm.

```powershell
C:\dev\arm_venv\Scripts\python.exe safer_tool.py COM5 watch
```

Move each joint by hand. Its number must go **up** the way the screen says. If one goes the wrong way, stop: its sign has to be changed in `arm_practice\arm_config.json` before anything moves. Ask before you edit it.

**3. Zero each joint** against a square. Six times: `yaw`, `shoulder`, `elbow`, `wrist_pitch`, `wrist_roll`, `gripper`. (The shoulder has the 2:1 gear, so 1° off at the arm is 2° at the servos and the two meshes' lash shows up as a pair mismatch: press the upright arm gently against its pose before zeroing, so both pinions sit on the same side of their teeth. 1° off is fine for the others: the calibration finds it. Yaw is the one it can't find, so do that one carefully.)

```powershell
C:\dev\arm_venv\Scripts\python.exe safer_tool.py COM5 zero --joint elbow
```

**4. Check the pairs**, at the zero pose and again after moving the joint by hand. Do `shoulder` and `elbow`.

```powershell
C:\dev\arm_venv\Scripts\python.exe safer_tool.py COM5 check --joint elbow
```

0 or 1 is good. A bigger number away from the zero pose means a wrong direction.

**5. First move.** Arm near home, foam down, everyone clear.

```powershell
cd "C:\path\to\arm\practice\pc_arm"
```

```powershell
C:\dev\arm_venv\Scripts\python.exe run_pc.py COM5 home
```

**What you should see:** it prints the limits (1.12 A shoulder, from the 0.7 N·m shoulder torque limit, 0.75 A elbow, 0.6 A the rest) and the stiffness it works with, about 8. Then a slow move, no jump, and it holds. A jump, a sag, or a stiffness far from 8: park it and ask.

**6. Let it weigh itself.** Two small moves up and down, and the arm's own weight tells the stiffness and the friction:

```powershell
C:\dev\arm_venv\Scripts\python.exe run_pc.py COM5 weigh
```

In the simulation: stiffness 6.5 to 7.5, and the gears hold back 0.09 to 0.14 N·m. **Friction over 0.2 N·m: stop and ask.** Twice the expected friction is the one thing that broke the arm in every test: with these limits it can't lift itself back up.

**7. Every time, before you switch off:**

```powershell
C:\dev\arm_venv\Scripts\python.exe run_pc.py COM5 park
```

**8. Only when all of that works**, in this order: `still`, then `teach.py` with the sliders, then `calibrate` (one trophy, no podium, about 12 minutes), then the podium. Hand mode last, with a hand ready to catch it.

## When it stops by itself

| It says | It means |
|---|---|
| `cannot follow` | too heavy for the current limit, or something is in the way. It holds. Never reach in |
| `pushes with ... A` | a servo works harder than its limit for 0.8 s |
| `is 66 C hot` | park it **now** (`run_pc.py COM5 park`): a servo that gets hotter goes limp, and the arm falls |
| `stopped answering` | a wire. Support the arm from the side, then look |
| `does not fit the servos' P and voltage` | you gave a `--stiffness`. Leave it out |

If a servo keeps reporting a fault, nothing can lower the arm. Make sure the foam is under it and everyone is clear, and use `safer_tool.py COM5 off`. It will fall onto the foam. A servo in overload may also go limp by itself, so never count on it holding.

## Stop and ask if

- a servo gets too hot to hold a finger on (after power is off and the arm is down),
- you smell something,
- the DPS-150 shows over 2 A while the arm is just holding, or its current limit lights up,
- `scan` shows under 5.5 V or over 6.5 V,
- a joint moves before you told it to.
