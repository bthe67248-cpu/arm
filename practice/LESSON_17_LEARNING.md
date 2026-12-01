# Lesson 17: Stacking, rows, and a policy that learned by itself

```powershell
cd "C:\path\to\arm\practice\vision_sim"
```

## Part 1: Block jobs

```powershell
C:\dev\arm_venv\Scripts\python.exe tasks.py stack3 5 watch
```

Jobs: `stack2`, `stack3`, `across2`, `across3` (left to right), `away2`, `away3` (going away from the arm). The number is which random table. `film` instead of `watch` saves a video.

Forty random tables each, judged by the truth (stacked and upright, or in line within 8 mm and 12°):

| Job | My script grabs | Learned policy grabs | Typical error (script / policy) |
|---|---|---|---|
| 2 high | 40 of 40 | 40 of 40 | 1.2 / 1.5 mm off center |
| 3 high | 40 of 40 | 40 of 40 | 1.2 / 1.5 mm |
| Row of 2, left to right | 40 of 40 | 40 of 40 | 0.2 / 0.4 mm crooked |
| Row of 3, left to right | 40 of 40 | 40 of 40 | 0.3 / 0.8 mm |
| Row of 2, going away | 40 of 40 | 38 of 40 | 0.1 / 0.2 mm |
| Row of 3, going away | 40 of 40 | 38 of 40 | 0.2 / 0.3 mm |

The misses in the rows going away: the spacing was off by 8 to 12 mm, and the arm said "done" anyway. The nearest spot is too close to the base for the wrist camera, so only the coarse A010 could check it.

**The trick for three high.** The wrist can't point straight down above about 75 mm. The third block has to be placed tilted, and a block grabbed at one tilt and placed at another lands crooked. So the arm first sets it down squared to itself, then grabs it again at the tilt it will be placed with.

## Part 2: A policy that learned

`tasks.py` follows rules I wrote. `rl_gpu.py` has no rules for grabbing: a small neural network learned it by trying **430 million times** on your GPU.

- **It sees:** the Vision AI's last boxes, the A010's rough guess, and where the servos say the gripper is (8 moments of memory).
- **It decides, 8 times a second:** move forward/back, sideways, down, turn, and whether to close.
- **It's tiny:** 50,117 numbers, 196 KB.

**Where it trained and where it was tested are different worlds**, which is how real robot policies are checked. Training was pure geometry with random errors. Testing was the full physics world with rendered pictures, gravity, sag and contact.

| Test in the physics world | Learned | My script |
|---|---|---|
| 100 random blocks picked up | 100 | 100 |
| Hidden errors twice as big | 40 of 40 | 37 of 40 |
| Camera blinded (it must fail) | 0 of 20 | |
| Detector misses 60 % | 23 of 24 | 14 |
| Boxes 25 % too big | 24 of 24 | 6 |
| 0.24 s more delay | 24 of 24 | 13 |
| Time to grab | 10 s | 14 s |

Watch it decide, step by step:

```powershell
C:\dev\arm_venv\Scripts\python.exe rl_test.py g12 one 7
```

Use it inside the block jobs:

```powershell
C:\dev\arm_venv\Scripts\python.exe tasks.py stack3 5 watch policy=g12
```

### Train your own (GPU)

```powershell
python -B rl_gpu.py 20 seed=12 fail=8 ent=0.001 lr=0.001 parts=8 name=mine
```

That's 20 minutes on the RX 9070, using the PyTorch that came with Unsloth Studio. Save your work first: this PC has bluescreened under load before. Then test it:

```powershell
C:\dev\arm_venv\Scripts\python.exe rl_test.py mine 40
```

### Three lessons from it failing first

1. **It learned to do nothing.** 29 million tries, 0 %. My reward paid a tiny bonus every step for being *far* from the block. Policies do what you pay for, not what you meant.
2. **It rushed.** At about 30 % it dove down without checking the turn, because being wrong was cheap. A bigger penalty and a longer memory fixed it.
3. **It knocked over a neighbor.** It trained with one block, so it doesn't know others exist. Now it's used only when nothing is within 65 mm, and the whole row is checked at the end.

## Part 3: On the UNO Q

```powershell
C:\dev\arm_venv\Scripts\python.exe make_uno_q.py g12
```

This writes the `uno_q` folder: the policy in plain C (`policy.h`), and in numpy. The C version matches to 0.000003 and takes 35 microseconds on this PC. On the UNO Q's slower cores I expect 5 to 10 times that, about 0.2 to 0.4 ms. It only has to decide every 120 ms.

On the board, measure it for real:

```bash
gcc -O2 policy_test.c -o policy_test -lm && ./policy_test
```

**Train on the PC, run on the UNO Q.** The split I'd use:

| Where | What |
|---|---|
| UNO Q, Linux side (4 cores, 4 GB) | the policy, the A010 reader, kinematics, the block jobs |
| UNO Q, microcontroller side | a watchdog that stops the servos if Linux goes quiet |
| Vision AI V2 | its own block detector |
| PC | training, simulation, your local AI model |

**Not done yet:** the arm code that would run there still uses MuJoCo for a few geometry sums (it has to be replaced by plain math, or MuJoCo installed on the board), the Wi-Fi link to the camera doesn't exist, and none of it has run on a UNO Q.

## Part 4: Your local AI model

**Could it learn the grabbing by RL? No.** Two reasons:
- It's far too big to train on this PC, and it takes seconds per answer. Grabbing needs a decision every 0.12 s.
- It isn't needed: 50 thousand numbers are enough, and they train in 20 minutes.

**What it's good at is being the boss:** you say what you want, it picks the jobs, the arm does them.

```powershell
C:\dev\arm_venv\Scripts\python.exe llm_boss.py "put the red block on the blue one" 6
```

It needs your model server running at `http://127.0.0.1:8080/v1`. The model can only choose from four jobs, and anything else is refused. I tested that with a stand-in: 16 of 16 bad answers were refused, and it recovered from two bad plans. **It has never talked to your real model**: that wasn't running, and I didn't start it, because the PC has bluescreened with it and the RAM has no passed test.

It could also help RL from the side: read the training log and suggest new reward numbers, then you train again. A person, or Claude, can do that too.

## What's still pretend

- **The Vision AI's detector** is a color finder. The stress test says the policy tolerates a bad one, but real mistakes (a shadow called a block) aren't in it.
- **Only the finger pads touch things** in the physics. I checked the other parts with the full CAD shapes in 12 jobs: one clip of the base block was found and fixed, and now none.
- **The learned skill covers 118 to 160 mm out**, one block at a time, gripper straight down, blocks 21 to 34 mm wide.
- **Nothing has run on the real arm.**

## Think about

1. Why train with errors bigger than the real ones?
2. The policy never sees which way the block is turned. How can it find out from a box? (Hint: what happens to the box while it turns the gripper?)
3. Design the training for "neighbors": what would you add to what it sees, and what would you punish?
