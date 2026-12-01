# Lesson 19: The arm on your PC

Instead of the UNO Q, the PC runs everything: the servo adapter, the A010 and the Vision AI are three USB cables. **All of this was tested on pretend hardware only.** *Since lesson 21 the pretend servos have XGO's friction, gear play and delay, 6.0 V and current limits; the tests below were run again with them, and all 17 pass.*

```powershell
cd "C:\path\to\arm\practice\pc_arm"
```

## Why pretend hardware in its own program

Until now the arm and its world were one program, so time stopped whenever the arm was thinking. A real arm doesn't wait. `fake_usb.py` is a separate program that runs in real time and talks through byte streams, like COM ports. So a cable can be pulled out of it, and the arm's program can be killed in the middle of a move.

## Try it

Opens the pretend arm in a window and runs a job through the link (press Enter in the terminal at the end):

```powershell
C:\dev\arm_venv\Scripts\python.exe run_pc.py fake pick red watch
```

```powershell
C:\dev\arm_venv\Scripts\python.exe run_pc.py fake podium fix watch seed=6
```

## What can go wrong with a PC, and what happens

```powershell
C:\dev\arm_venv\Scripts\python.exe test_pc.py
```

| What goes wrong | What happened in the test |
|---|---|
| Program killed mid-move, 5 times | the arm froze where it was (0.06° in the next second) |
| Starting again after that | takes over the servos' own goals: 0.04° of movement |
| Servo cable pulled out mid-move | noticed at once, holds; nothing moves when it goes back in |
| You press stop | stopped in 0.01 s |
| One servo stops answering | noticed after 1.2 s, holds; connecting again is refused |
| A servo reports overload | noticed after 0.09 s, holds |
| One answer in ten is garbage | 4 moves, none stopped, none wrong |
| A010 freezes | noticed after about 3 s |
| Vision AI freezes | noticed after 3.0 s |
| Adapter that repeats what it's sent | detected by itself |
| Slow adapter (16 ms) | works, but a 2.0 s move takes 4.6 s |
| A joint can't keep up (too heavy for its current limit) | the move waits for it; after 2.5 s: "cannot follow", holds |
| A servo pushes more than its limit | after 0.8 s: "pushes with 1.2 A", holds |
| A servo gets hot | at 65 °C it stops; `park` still works up to 80 °C |
| A second program wants the arm | refused |
| Something blocks the arm | after the move: "yaw did not arrive: it is 83 degrees off", holds |
| The arm lies limp on the table | connecting moves nothing; start brings it home |

## What these tests found

1. **Old pictures.** The A010 sends 10 pictures a second whether or not anyone reads them. After 3 busy seconds the arm was looking at the past: it saw **0 of 2** blocks. Now a reader keeps only the newest, and every look starts with a fresh picture: 2 of 2.
2. **Echo.** Many adapters repeat what they're sent. The echo of a command arrived late and was taken for the answer to the next one, so the arm stopped with "servo stopped answering".
3. **A frozen Vision AI took 37 seconds** to notice.
4. **Taking over after a crash made the arm sag 1.9°**, because the start-up set each goal to where the joint *is*, and a joint under load is always a bit below its goal. Now it asks the servos for their goals and keeps them.

## The path guard

The physics only collides the finger pads, and a real arm has no collision check at all. `guard.py` puts 10,844 points on the real CAD shapes and checks them against the table, base, mast, A010 and the arm itself, before every move (2 ms a pose). Against the exact CAD overlap on 1,440 random poses: **0 missed**, 8 times too careful. It only knows those things: not your cup, not your hand, and not the podium.

## A podium job through the link, in real time

Judged by the truth, not by what the arm says, about 3.5 minutes each: with the new grab **7 of 7** different jobs worked (2 award, 2 fix, 2 heights, 1 crowded). Four of them, the ones run on the final code, ran while six simulations hogged the PC. Getting there took two more bugs, which only showed up in real time:

- **The table at 362 mm instead of 402.** The arm told the A010 to change from 3 mm to 2 mm steps and read pictures that were still in the old steps, so every trophy was invisible. Now it waits, and refuses a table with two different distances.
- **One byte at a time.** My camera reader was so slow on a busy PC that it fell seconds behind. The check above stopped the arm instead of letting it work blind.

```powershell
C:\dev\arm_venv\Scripts\python.exe test_podium_pc.py award 11
```

## On the real arm, later

Do [FIRST_POWER_UP.md](FIRST_POWER_UP.md) first. Then find which port is which, by unplugging (it sends nothing to any device):

```powershell
C:\dev\arm_venv\Scripts\python.exe find_ports.py learn
```

If moves take too long: Device Manager, Ports, your adapter, Port Settings, Advanced, **Latency Timer**, 1 ms. Not every adapter has that setting.

Start with `home` (replace `COM5`):

```powershell
C:\dev\arm_venv\Scripts\python.exe run_pc.py COM5 home
```

## What the PC can't do

- **Power off drops the arm.** A crash, a Windows update or an unplugged USB cable doesn't, because the servos hold by themselves. But then nobody watches them: a servo that pushes against something keeps pushing until its own overload protection lets go.
- The PC is kept awake while connected. It can still be switched off.
- **This PC has bluescreened under heavy load.** Don't train or run the big model while the real arm is holding something up.
- Reading the goal registers back (the take-over) is standard for this servo family, but nobody has tried it on your HD1910M. If the answer makes no sense (over 10° from the position), it starts the old way.

## Think about

1. The servos hold when the PC dies. When is that worse than going limp?
2. Why does a slow adapter make a move slower, instead of jerkier?
3. Pictures that are too old made the arm see nothing. How could they have made it do something worse?
