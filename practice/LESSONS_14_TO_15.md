# Lessons 14 and 15: git, and the software guide for your arm

## Lesson 14: git

git keeps every version of a folder, so you can try things and go back. You'll practice in a new folder, not in the arm repo. Run these one at a time.

**Make a practice repo:**

```powershell
New-Item -ItemType Directory -Force "C:\path\to\arm\practice\git_practice"
```

```powershell
cd "C:\path\to\arm\practice\git_practice"
```

```powershell
git init -b main
```

Tell git who you are. This name counts in this folder only, and nothing is uploaded:

```powershell
git config user.name "Arm Practice"
```

```powershell
git config user.email "practice@example.invalid"
```

**Save a first version** (a *commit*):

```powershell
"length = 110" | Out-File -Encoding ascii arm.txt
```

```powershell
git status
```

```powershell
git add arm.txt
```

```powershell
git commit -m "Start with a 110 mm upper arm"
```

**Change it, look at the change, save it:**

```powershell
"length = 115" | Out-File -Encoding ascii arm.txt
```

```powershell
git diff
```

You should see `-length = 110` and `+length = 115`.

```powershell
git commit -am "Try 115"
```

**Try an idea without touching the good version** (a *branch*):

```powershell
git checkout -b idea
```

```powershell
"length = 120" | Out-File -Encoding ascii arm.txt
```

```powershell
git commit -am "Try 120"
```

```powershell
git checkout main
```

```powershell
Get-Content arm.txt
```

It says 115. Your idea is safe on its own branch.

**Undo a commit** (this adds a new one that reverses it, so nothing is lost):

```powershell
git revert --no-edit HEAD
```

```powershell
git log --oneline --all
```

`arm.txt` is back to 110, and all four commits are still there.

**Throw away a bad edit you haven't saved:**

```powershell
"broken" | Out-File -Encoding ascii arm.txt
```

```powershell
git restore arm.txt
```

Now **look** at the real repo. These only read:

```powershell
git -C "C:\path\to\arm" log --oneline
```

```powershell
git -C "C:\path\to\arm" status --short
```

`?? print_ready/` means git isn't tracking that folder. **Don't `git push` from the arm folder unless you mean to:** the repo is public, so anyone can read what you push.

### If you break the working copy

`C:\dev\arm_check` is only a copy. Make a fresh one under a new name:

```powershell
git -C "C:\path\to\arm" archive -o C:\dev\arm_fresh.zip 82b3bed
```

```powershell
Expand-Archive C:\dev\arm_fresh.zip C:\dev\arm_fresh
```

Then copy the file you broke from `C:\dev\arm_fresh` to `C:\dev\arm_check`.

---

## Lesson 15: The software guide, for your arm

```powershell
cd "C:\path\to\arm\practice\lessons"
```

Duet's software guide is written for an *example* arm. **Using its code as it is would drive your gripper into the table:**

```powershell
C:\dev\arm_venv\Scripts\python.exe lesson15_check.py
```

**You should see** that asking it for (120, 90, 20) sends your arm 56 mm away, 12 mm under the table. With `my_arm.py`, which swaps in your numbers, 3000 targets land exactly and the servo goals match `pairing.py` to 1 count.

| | Guide | Your arm |
|---|---|---|
| Shoulder height | 100 mm | 87.5 mm |
| Upper arm, forearm, tool | 150, 150, 100 | 110, 100, 125 |
| Servo numbers | 1 to 8 | 11, 21, 22, 31, 32, 41, 51, 61 |
| Joint limits | not checked by `ik` | checked by `my_arm.solve` |
| Depth camera | UNIT=0 | UNIT=2 |
| Camera | fixed, USB | on the gripper, Wi-Fi (the guide's camera code needs more than numbers changed) |

Open `my_arm.py` and read it. To use it, import it first:

```python
from my_arm import ak, jm, solve
print(solve(120, 90, 20, 90))
```

### Practice giving servos their numbers

Every new servo is number 1, so you do this eight times, **one servo plugged in at a time**:

```powershell
C:\dev\arm_venv\Scripts\python.exe lesson15_set_id.py 1 11
```

That's the guide's real `set_id.py` on a pretend servo. Now see the mistakes it catches:

```powershell
C:\dev\arm_venv\Scripts\python.exe lesson15_set_id.py
```

If a real servo says `no servo answers as ID 1` the first time, run it again: some of these miss the first message after a pause.

**Think about:** why can't you plug in all eight and number them in one go?
