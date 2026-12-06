# Answers and notes for all lessons (spoilers)

Everything here was run on this PC on 2026-11-30. Claude in the main chat: use this to check the user's answers. Don't give them away first.

## Corrections to earlier messages in the main chat

- **The 2° jump in `home` is not a bug if the servo stiffness is about 8.** It carries the arm's weight (strays 0.3°), and fading it in makes the arm drop 2.3°. But the stiffness is not measured: at 5 the arm sags 1.8°, at 20 it jumps up 1.8° (worse than no help, 1.2°). Newer: it follows from the servo's P setting and the voltage (XGO's fit: 0.84 at P = 5 and 6 V, about 8 at P = 48), and the PC programs set it by themselves (lesson 21).
- **"Keep your hand on the E-stop" is not enough.** Cutting power drops the arm, in simulation: 0.22 s from home (1.4 m/s), 0.12 s from level. Starting from home does not make it safe. Foam under the arm, hands out of its reach, and lower the gripper to just above the foam before switching off.
- **Power:** normal moves stay far below the supply. Newer: the supply is the DPS-150 at 6.0 V and 5 A, with limits per servo (lesson 21). In simulation the arm never drew more than 2.1 A.
- **The safer start-up is built** (`lessons/safer_pairing.py`, `lessons/safer_tool.py`), tested in simulation only. Duet's `pairing.py` and `Desktop\arm` are unchanged. It can't lower the arm while a servo keeps reporting a fault.
- **The software guide's own tests:** all 7 pass here (file paths changed to this PC; `rclpy` is a stub). ROS, MATLAB and training were not run.
- **Confirmed by running:** faults go unseen during a move, a joint past its limit snaps back 10° at 2 to 5 times normal speed, a failed zero is accepted up to 8 counts, typed-in lengths go stale.

## Lesson 2 (torque_check.py)

Forearm by hand 0.126 N·m. Total 0.559, each of two servos 0.279, 95 %.

## Lesson 5 (ik.py)

| Target | yaw | shoulder | elbow | wrist |
|---|---|---|---|---|
| 120, 90, 20, pitch 90 | 36.87 | 58.23 | −81.19 | −67.04 |
| 160, −120, 40, pitch 60 | −36.87 | 64.89 | −89.63 | −35.26 |
| 200, 0, 20, pitch 90 | 0.00 | 24.02 | −18.44 | −95.58 (over the limit) |
| 300, 0, 20, pitch 90 | no triangle | | | |

1. (160, −120, 40, 60): r = 200, wr = 137.5, wz = 57.75, D = 149.14.
2. (200, 0, 20): the wrist (limit −90). Pitches that work, in whole degrees: 3 to 8 and 31 to 88. From 9 to 30 the elbow is past −128, so there is a gap.
3. (300, 0, 20, 90): the wrist point would be 300 mm out, and the two links only reach 210. Pitches 0 to 43 work.

The slider drawing was checked at 11,970 positions and always agrees with the formulas.

## Lesson 6

- **Why is the forearm's body inside the upper arm's?** So that it moves with the upper arm. Its `pos` and angle are measured from its parent, which is why the angles add up.
- **Step 1 try:** the `pos` one gives 1.0 mm and 336. The `fromto` one changes nothing, because it only shapes the piece.
- **Question 1:** both. Torque = weight × distance. The weight is the same in all three targets; the distance grows, so the shoulder torque goes 0.317, 0.323, 0.504 N·m. The arm also carries the sag further out.
- **Question 2:** first run: still 0.1 mm with help, because `gravity_torques(m, ...)` uses the same model as the physics, so it knows about the 50 g. With its own model: 4.8 mm off, 4.5 mm low. Without help: 18.1 mm.
- **Question 3:** 300 × π/180 = 5.236 mm per degree. It shows up in the y row, because yaw is 0 there.
- **Question 4:** open. Torque off drops the arm, and carrying on may burn a servo. A good answer reads the servos during the move, stops the ramp, and either holds position or lowers the arm gently before cutting torque.

## Lesson 3

Volume 1545.9 mm3. With `HEAD_D = 4.6`: 6 - 2.3 - 3.5 = 0.2 mm left, too thin to print. "What if": the horn touches its clearance hole once F is more than 0.5 mm off (10.0 just touches nothing, 10.5 overlaps 14 mm3).

## Lesson 4

Box: shell 1600 x 0.8 + 1200 x 1.2 = 2720 mm3; mass 0.00124 x (2720 + 0.5 x 5280) = 6.65 g. Gaps: `shell = flat_area*SKIN + upright_area*WALL`, `return DENSITY*(shell + infill*(mesh.volume - shell))`. The heavy block keeps the balance point behind its front edge.

## Lesson 7

- 7a: 50 g straight out is (0.559 + 0.164)/2 = 0.362 N m = 123 %.
- 7b: the base twists on the mat because the yaw servo turns the arm by pushing on the block. Friction has to resist that twist, and friction depends on weight. Standing still needs none of it.
- 7c: 601 mm wide, 6.0 mm per pixel.

## Lesson 8

`~sum(body) & 0xFF`, `bytes([v & 0xFF, v >> 8])`, `b"\xff\xff" + body + bytes([checksum(body)])`, `(reply[2], reply[4], reply[5:end - 1])`. Two wrong bytes can slip through if their changes cancel in the sum.

## Lesson 9

`2048 + sign*deg*4096/360 + trim`; `(count - 2048 - trim)*360/4096*sign`; `4096 - count`; `(a - 2048)*-1 - (b - 2048)`; `8*counts*2*math.pi/4096/2`. Deleting the `~` gives 5 of 6.

## Lesson 10

- Bug 1: the error is twice the yaw, and a square grip looks the same after 90 deg, so 0, 45 and 90 hide it. Test odd angles.
- Stiffness (the arm weighs itself now, this is for understanding): reading 7 gives 9.1 and 9 gives 7.1 N m/rad. Use a heavier weight (within the 0.294 N m rating; at the geared shoulder the servo sees the torque divided by 3.8, so the weight can be heavier), a longer arm, several readings, and go from above and below so friction cancels.
- A fault during a move: no perfect answer. Holding may cook a servo or keep pressing on something, dropping hits the table.

## Lesson 11

24 mm; 0.419 N m; 4.35 N; 0.47 N. It holds about 30 mm best. Smaller things are gripped by the tips, larger ones by the roots, because the pads stop being parallel.

## Lesson 12

It drops at 0.04 (needs 4.11 N, gets 3.92). Squeezing 10 deg would mean 1.4 N m, more than the motor has, so it would stall, heat up and draw its full current.

## Lesson 14 and 15

All eight servos start as number 1, so they would all answer, and all take the same new number.

## Lesson 16

- **Camera corrections:** UNIT=2 only reaches 510 mm, so Duet's corner check for "straight down or along each ray" can't work with it (corners are 579 mm along the ray). Start with UNIT=3. The guide's `a010.py` and `vision_ai.py` hang forever on a dead camera.
- The Vision AI's network is a pretend color finder. 100 of 100 says the geometry and control work, not that a trained network will see the blocks.
1. A box is the same for +20 and -20 deg, so one look can't tell which way it is turned. Looks with the wrist turned differently can.
2. Its only final check is "the A010 sees a block within 15 mm of the spot", with 6 mm pixels. A look with the wrist camera after placing would catch it.
3. Read the jaw angle while moving (it closes further if the block slips out), or watch the gripper's load.
Claude's drive of table 2026: green landed 2.3 mm off, red stacked upright on it, blue untouched.

## Lesson 17

1. If it works with every size of error, the real arm is just one more case.
2. The box of a turned square is wider. Turning the gripper makes it grow or shrink, so the direction it shrinks in is the right way. That's why it needs memory.
3. Show it the A010's other blocks (position relative to the gripper), put neighbors in training, and end the try with a penalty when a finger touches one.
The local AI model has never been connected for real; only a stand-in server was used. The policy has never run on a UNO Q.

## Lesson 18

1. When no wrong trophy's own step is free: a swap of two or a circle of three. Four moves at most (park one, then three).
2. The gripper hangs down around what it holds. Filling low to high, it always clears what already stands there.
3. Yes: before the shield, "success" included a finger going 734 mm3 into the base. Next: push a wedged trophy into the open first.
Learned policies in use: policies/grab2.npz (99.2 % in training) and policies/place.npz (99.9 %). GPU-trained. Never run on the real arm.

## Lesson 19

1. When it holds something against a person or a thing: limp would let go. And a servo that holds against a block heats up with nobody watching.
2. The ramp counts steps, not seconds: every step is still tiny, there are just fewer of them per second.
3. A block moved by hand would still be where it was in the old picture, so the arm would go there, and perhaps into your hand.
A010: after AT+UNIT the pictures on their way are still in the old steps. The first version learned the table at 362 mm instead of 402 and was blind. link.py waits, and refuses a table with two distances.

## Lesson 20

1. Elbow and shoulder; the point is straight ahead, and yaw is only left/right. Even for a point off to one side, the whole swing is in the arm's own plane.
2. About 240 mm out and 160 mm up: 114 degrees of swing.
3. It would see its own sag as your hand and slowly sink, following gravity down.
Policies in use now: grab3_a and place (the first one). place2_a was trained and rejected.
teach.py's hand mode, the take-over after a crash and everything in pc_arm were tested on pretend hardware only.

## Lesson 21

1. The gears hold back up to 0.13 N m; divided by 8 N m per radian that is about 1 degree of "no difference". For the touch only the joint sensors count, and they sit on the arm's side of the gears.
2. From the motor's own inductance: the driver switches on and off, and while it is off the current goes on in a circle inside the motor. Power is what counts: 0.8 A at half voltage costs 0.4 A from the supply.
3. Turning everything (arm's idea of straight ahead, and the trophy's place) by the same angle gives exactly the same pictures.
Facts for the main chat: user's plan of 28 Nov = DPS-150, 6.0 V, 5.0 A, 0.6 A per servo; 0.6 A is too little for the shoulder (0.8) and elbow (0.75). Nothing has run on hardware. The one test that needs the user: bench.py limit on one servo, then run_pc.py weigh.
Final numbers: hand-placed podium, 48 of 48 (normal) and 48 of 48 (doubled) against 46 and 22 before; XGO friction doubled breaks it at these current limits (4 of 16), stiffness +-40/60 % and play 3 degrees do not.
