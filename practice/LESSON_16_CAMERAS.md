# Lesson 16: The arm sees, and moves because of what it sees

```powershell
cd "C:\path\to\arm\practice\vision_sim"
```

A full simulation: blocks on a table, the A010 on the mast, the Grove Vision AI V2 on the gripper, and the controller in between. **The controller never learns where the block is. It has to look.**

## Watch it

```powershell
C:\dev\arm_venv\Scripts\python.exe run_one.py 5 watch
```

A window shows the arm finding, checking, grabbing and placing a block, in real time (about 40 seconds). Any other number gives a different block.

To make a video with both cameras' views:

```powershell
C:\dev\arm_venv\Scripts\python.exe make_video.py 5
```

## What's real and what's pretend

| Piece | In this simulation |
|---|---|
| Servo messages | Real: the same packets, through `pairing.py` and the safer layer |
| Physics | Gravity, motor limits, contact and friction between pads and block |
| A010 | 100 × 100 depth pixels, 1 % noise, mixed edge pixels, 8-bit steps, sent as byte packets in the format the software guide describes, read by its own `a010.py` |
| Vision AI V2 | 240 × 240 picture from the gripper, boxes sent as its JSON lines, read by the guide's own `vision_ai.py` |
| **The Vision AI's neural network** | **Pretend.** It finds blocks by color, with jitter and 5 % missed. A trained network will be worse, above all in bad light |
| Hidden errors | Cameras mounted about 1 mm and 0.5° off, servos softer or stiffer than assumed, joints zeroed 0.25° off |
| Not simulated | Arm parts hitting things (checked separately in 12 runs: none did), lens blur, Wi-Fi dropouts, cables, backlash |

## How it works

1. **Learn the bare table** with the A010, before any block is there.
2. **Find the block:** table picture minus new picture = height. A pixel is 6 mm wide, so this is rough: 5 to 10 mm off.
3. **Look closer:** hold the gripper over it and take the Vision AI's box three times, with the wrist turned differently.
4. **Solve for the block:** find the one x, y, turn and width whose corners, projected into all three pictures, give the boxes seen. (You know the projection: it's similar triangles.)
5. **Grab**, then check: if the jaws stop before their goal, something is between them.
6. **Place**, then check with the A010. If it isn't there, start over.

## Does it work?

```powershell
C:\dev\arm_venv\Scripts\python.exe test_many.py random 20
```

| Test | Placed | Note |
|---|---|---|
| 100 random blocks | **100** | middle error 2.2 mm, worst 8.3, all first try |
| 50 without the wrist camera | 40 | so the wrist camera matters |
| Nudged after the A010 looked | 12 of 12 | the wrist camera corrects it |
| Knocked 45 mm away mid-grab | 7 of 8 | notices the empty gripper and looks again. **One ended 13 mm off and it still said "done"** |
| Three blocks, pick one color | 12 of 12 | the others never moved |
| Three times too heavy | 6 of 6 | |
| Twice the hidden errors | 19 of 20 | |
| Very slippery (friction 0.03) | 2 of 4 | gives up instead of guessing |
| No block, too wide, out of reach | 0, as it should | says why |
| Blind or unplugged cameras | 0, as it should | stops and holds still |
| A servo fault | 0, as it should | stops and holds still |

"Placed" means within 10 mm of the spot and upright, measured with the truth, not with what the controller believes.

## Mistakes this found

1. **The A010 plan (Duet's, and my lesson 7).** With `UNIT=2` the A010 can't report past 510 mm. If yours measures along each ray, the table's corners are 579 mm away, so they read as nothing, and "compare the corners" can't work. **Use `UNIT=3` first** (up to 765 mm). If the corners read about 130 mm farther, it measures along each ray: stay on 3. If not, switch to 2 for finer steps.
2. **The software guide's camera readers wait forever** if a camera is unplugged or sends rubbish. On a real arm that's a freeze with the servos still pushing. `eyes.py` adds a guard that gives up.
3. **Aiming the gripper at the block puts it at the bottom of the picture**, because the camera is tilted 12°. Aim the *camera* at it.
4. **Holding a block blinds the wrist camera.** You have to place from memory, so look at the drop spot first.

## Drive it yourself

You get only what the cameras see. Claude did this with table 2026: found three blocks, put green on the spot and stacked red on it (`claude_drive.mp4`, `claude_stack.png`).

```powershell
C:\dev\arm_venv\Scripts\python.exe drive.py new 42
```

```powershell
C:\dev\arm_venv\Scripts\python.exe drive.py a010
```

```powershell
start look_a010.png
```

Read the block positions off the grid. Pick one and go look at it. Use a pitch of 70, a height of 100, and aim about 20 mm closer to the arm than the block. For a block at (150, 0):

```powershell
C:\dev\arm_venv\Scripts\python.exe drive.py over 130 0 100 70
```

```powershell
C:\dev\arm_venv\Scripts\python.exe drive.py wrist
```

```powershell
start look_wrist.png
```

Turn a corner of the block into a table position (picture pixels ÷ 2, and your guess of its height):

```powershell
C:\dev\arm_venv\Scripts\python.exe drive.py where 120 100 30
```

Do all four corners. Their average is the center, and two neighbors give the turn: `atan2(dy, dx)`. Then: `over` it at height 55 and pitch 90 with the turn, `move` down to 21, `jaw 5`, `move` up. If a move is refused, that's a joint limit: lower it or tilt it.

When you think you're done, see the truth:

```powershell
C:\dev\arm_venv\Scripts\python.exe drive.py score
```

```powershell
C:\dev\arm_venv\Scripts\python.exe make_video.py drive
```

You can also ask Claude: "drive table 7 and put the blue block at (150, 50)".

## Before this works on the real arm

1. Train the Vision AI V2 on photos of **your** blocks, in your light, from the gripper. This is the biggest unknown.
2. Measure the real field of view of both cameras (here: 70° × 60°, and 39° assumed).
3. Where the cameras really are: the arm finds that by itself now (`calibrate`, lesson 21).
4. The servo stiffness: the programs read it from the servos (lesson 21).
5. The boxes come over Wi-Fi on the real arm. That link isn't written yet.

## Think about

1. Why three looks with the wrist turned? What can't one box tell you about a square block? (Draw a square turned +20° and one turned −20°, and box them.)
2. Why did the knocked block end 13 mm off while the controller said "done"? What would you check that it doesn't?
3. Design a check that catches a block slipping in the gripper *while* it's being carried.
