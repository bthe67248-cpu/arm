"""Which COM port is which? Unplug one thing, plug it back in, and see which port came and went. Sends nothing to any device.

    python find_ports.py              list the ports
    python find_ports.py learn        find the servo adapter, A010 and Vision AI one by one, and save ports.json
"""
import json
import os
import sys

from serial.tools import list_ports

FILE = os.path.join(os.path.dirname(os.path.abspath(__file__)), "ports.json")


def now():
    return {p.device: p for p in list_ports.comports()}


def learn(ask=input, look=now, say=print):
    found = {}
    for key, name in (("servos", "servo adapter"), ("a010", "A010"), ("vai", "Vision AI board")):
        if ask(f"\nUNPLUG the {name} from the PC, then press Enter (s = skip it): ").strip().lower() == "s":
            continue
        before = look()
        ask(f"Now PLUG the {name} IN, wait 3 seconds, then press Enter: ")
        new = sorted(set(look()) - set(before))
        if not new:
            say("   No new port appeared. Another cable (some only charge), or a missing driver?")
            continue
        pick = new[0]
        if len(new) > 1:
            say(f"   {len(new)} ports appeared: {', '.join(new)} (normal for the A010: usually only one of them sends pictures)")
            pick = ask(f"   Which one? (Enter = {new[0]}): ").strip().upper() or new[0]
            pick = pick if pick in new else new[0]
        if pick in found.values():
            say(f"   {pick} was already found as something else. Run learn again.")
            continue
        found[key] = pick
        say(f"   the {name} is {pick}")
    return found


if __name__ == "__main__":
    if "learn" in sys.argv:
        f = learn()
        json.dump(f, open(FILE, "w"), indent=1)
        print(f"\nsaved ports.json: {f}")
    else:
        ports = now()
        for d, p in sorted(ports.items()):
            print(f"{d:7} {p.description}")
        if not ports:
            print("No ports at all.")
        if os.path.exists(FILE):
            print("saved:", json.load(open(FILE)))
