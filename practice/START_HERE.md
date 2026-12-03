# Robot arm lessons: start here

**Building the real arm?** The order of everything, from printing to a working arm, is in [GUIDE.md](GUIDE.md).

| # | Lesson | Where | You write |
|---|---|---|---|
| 1 | Servo size | [LESSONS_01_TO_04.md](LESSONS_01_TO_04.md) | measurements |
| 2 | Layout and torque | main chat | `torque_check.py` |
| 3 | CAD | [LESSONS_01_TO_04.md](LESSONS_01_TO_04.md) | `my_part.py` |
| 4 | Weights | [LESSONS_01_TO_04.md](LESSONS_01_TO_04.md) | `my_weigh.py` |
| 5 | Inverse kinematics | main chat | `ik.py` |
| 6 | MuJoCo | [LESSON_6_MUJOCO.md](LESSON_6_MUJOCO.md) | experiments |
| 7 | Lifting, tipping, camera | [LESSON_07_CHECKS.md](LESSON_07_CHECKS.md) | hand sums |
| 8 | Servo messages | [LESSONS_08_TO_10.md](LESSONS_08_TO_10.md) | `my_packets.py` |
| 9 | Pairs and tests | [LESSONS_08_TO_10.md](LESSONS_08_TO_10.md) | `my_pair.py` |
| 10 | Bugs and a safer start-up | [LESSONS_08_TO_10.md](LESSONS_08_TO_10.md) | answers |
| 11 to 13 | Gripper, cube, guide checker | [LESSONS_11_TO_13.md](LESSONS_11_TO_13.md) | your own mistake to catch |
| 14, 15 | git, software guide | [LESSONS_14_TO_15.md](LESSONS_14_TO_15.md) | a practice repo |
| 16 | Cameras: it sees and moves | [LESSON_16_CAMERAS.md](LESSON_16_CAMERAS.md) | drive it yourself |
| 17 | Stacking, rows, a learned policy | [LESSON_17_LEARNING.md](LESSON_17_LEARNING.md) | train your own |
| 18 | The podium: sorting, two more learned skills | [LESSON_18_PODIUM.md](LESSON_18_PODIUM.md) | print the parts |
| 19 | The arm on your PC | [LESSON_19_PC.md](LESSON_19_PC.md) | pull out cables |
| 20 | Teach it with Space, the still tip, more training | [LESSON_20_TEACH_AND_STILL.md](LESSON_20_TEACH_AND_STILL.md) | your own moves |
| 21 | Real servo numbers, current limits, an arm that calibrates itself | [LESSON_21_REAL_SERVOS.md](LESSON_21_REAL_SERVOS.md) | let it weigh itself |
| real arm | First power-up | [FIRST_POWER_UP.md](FIRST_POWER_UP.md) | |
| real arm | Test one servo on a printed stand (torque, speed, hold, free play, sizes) | [SERVO_TEST_STAND.md](SERVO_TEST_STAND.md) | `bench.py` jobs |

`ANSWERS_spoilers.md` has the answers. Try first.

## Folders

- `lessons`: programs for lessons 1, 3, 4 and 7 to 15
- `mujoco_lesson`: programs for lesson 6
- `vision_sim`: programs for lessons 16 to 18 and 21
- `pc_arm`: programs for lessons 19 to 21, and `bench.py` for the first servo (and `test_bench.py`)
- `podium_parts`: the podium and trophies to print
- `originals` (inside each): untouched copies, in case an edit goes wrong
- `C:\dev\arm_venv`: Python with everything installed
- `C:\dev\arm_check`: a copy of the arm you can break
- `Desktop\arm`: the real one. No lesson changes it.

## If something goes wrong

| You see | Do this |
|---|---|
| `No module named ...` | Use `C:\dev\arm_venv\Scripts\python.exe`, not `py` |
| `can't open file` | Wrong folder. Run the lesson's `cd` command again |
| `... is not here yet` | The file isn't written, isn't in `lessons`, or Notepad added `.txt` |
| `ellipsis` in an error | There's still a `...` for you to fill in |
| A program you edited is broken | Copy it back from `originals` |
| `C:\dev\arm_check` is broken | Lesson 14, "If you break the working copy" |
