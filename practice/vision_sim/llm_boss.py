"""Your local AI model as the boss: you type a job in plain words, it picks the steps, the arm code does them.

    python llm_boss.py "stack the red one on the blue one" 5        (5 = which random table)

It talks to the model server on this PC (http://127.0.0.1:8080/v1, change with LLM_URL). The model never drives the
servos: it may only choose from the jobs below, and anything else it says is refused.
"""
import json
import os
import re
import sys
import urllib.request

URL = os.environ.get("LLM_URL", "http://127.0.0.1:8080/v1")
COLORS = ("red", "green", "blue")
RULES = """You plan jobs for a small robot arm with three blocks on a table: one red, one green, one blue.
Answer with ONE JSON object and nothing else: {"steps": [...], "say": "one short sentence to the user"}.
Each step is one of:
{"do": "stack", "colors": ["bottom", ..., "top"]}        2 or 3 different colors
{"do": "across", "colors": [...]}                         a row, first color on the left (seen from the arm)
{"do": "away", "colors": [...]}                           a row going away from the arm, first color nearest
{"do": "move", "color": "red", "x": 140, "y": -90}        x 100..165 is away from the arm, y -110..110, left is +
If the job cannot be done with these, use "steps": [] and say why. At most 4 steps."""


def ask(job, seen):
    body = dict(messages=[dict(role="system", content=RULES), dict(role="user", content=f"The cameras see: {json.dumps(seen)}\nJob: {job}")],
                max_tokens=1500, temperature=0.6, stream=False)
    if os.environ.get("LLM_MODEL"):
        body["model"] = os.environ["LLM_MODEL"]
    req = urllib.request.Request(URL + "/chat/completions", json.dumps(body).encode(), {"Content-Type": "application/json"})
    with urllib.request.urlopen(req, timeout=180) as r:
        return json.load(r)["choices"][0]["message"]["content"]


def check(text):
    """The plan, or a sentence saying what is wrong with it. Nothing the model says is trusted."""
    text = re.sub(r"<think>.*?</think>", "", text or "", flags=re.S)
    a, b = text.find("{"), text.rfind("}")
    if a < 0 or b < a:
        return None, "there is no JSON in the answer"
    try:
        p = json.loads(text[a:b + 1])
    except ValueError as e:
        return None, f"the JSON is broken: {e}"
    if not isinstance(p, dict) or not isinstance(p.get("steps"), list) or len(p["steps"]) > 4:
        return None, "it must be an object with a list of at most 4 steps"
    for s in p["steps"]:
        if not isinstance(s, dict):
            return None, "a step is not an object"
        if s.get("do") in ("stack", "across", "away"):
            c = s.get("colors")
            if not isinstance(c, list) or not 2 <= len(c) <= 3 or len(set(map(str, c))) != len(c) or any(k not in COLORS for k in c):
                return None, f"{s.get('do')} needs 2 or 3 different colors from {COLORS}"
        elif s.get("do") == "move":
            x, y = s.get("x"), s.get("y")
            if s.get("color") not in COLORS or any(isinstance(v, bool) or not isinstance(v, (int, float)) for v in (x, y)):
                return None, "move needs a color and numbers x and y"
            if not (100 <= x <= 165 and -110 <= y <= 110 and 105 <= (x*x + y*y)**0.5 <= 172):
                return None, f"({x}, {y}) is outside the area the arm can place in"
        else:
            return None, f"there is no job called {s.get('do')!r}"
    return p, None


def plan(job, seen, log=print, tries=3):
    note = ""
    for _ in range(tries):
        p, wrong = check(ask(job + note, seen))
        if p is not None:
            return p
        log(f"   the model's plan was refused: {wrong}")
        note = f"\n(Your last answer was refused: {wrong}. Try again.)"
    return None


def carry_out(arm, p, log=print):
    for s in p["steps"]:
        log(f"step: {s}")
        if s["do"] == "stack":
            ok = arm.stack(s["colors"])
        elif s["do"] in ("across", "away"):
            from tasks import ROWS
            ok = arm.row(s["colors"], ROWS[s["do"]][:len(s["colors"])], 90 if s["do"] == "across" else 0)
        else:
            ok = arm.row([s["color"]], [(float(s["x"]), float(s["y"]))], 90)
        if not ok:
            log("   that step failed, so the rest is not done")
            return False
    return True


def main(job, seed=5, log=print):
    from tasks import Builder, bring, make, np, random_table
    rng = np.random.default_rng(seed + 20000)
    w = make(random_table(rng), seed, 1.0, bool(rng.integers(2)))
    arm = Builder(w, log)
    arm.start()
    arm.learn_table()
    bring(w)
    seen = {c: dict(x=round(b["x"]), y=round(b["y"]), width=round(b["w"]), height=round(b["h"])) for c, b in arm.sort_by_color(list(COLORS)).items()}
    try:
        p = plan(job, seen, log)
    except OSError as e:
        sys.exit(f"The model server at {URL} does not answer ({e}). Start it first.")
    if p is None:
        log("No usable plan. The arm did nothing.")
        return False, w
    log(f"the model says: {str(p.get('say', ''))[:200]}")
    return carry_out(arm, p, log) and bool(p["steps"]), w


if __name__ == "__main__":
    if len(sys.argv) < 2:
        sys.exit(__doc__)
    ok, w = main(sys.argv[1], int(sys.argv[2]) if len(sys.argv) > 2 else 5)
    print("done" if ok else "not done")
    for b in w.truth():
        print(f"   the truth: {b['color']} at ({b['x']:.0f}, {b['y']:.0f}), bottom {b['z'] - b['h']/2:.0f} mm up")
