"""Lesson 8: take a message apart, byte by byte. Nothing is sent anywhere.

    python lesson08_decode.py                      explains three examples
    python lesson08_decode.py ff ff 01 02 01 fb    explains yours
"""
from base import *
import pairing as P

NAMES = {1: "PING", 2: "READ", 3: "WRITE", 0x82: "SYNC READ", 0x83: "SYNC WRITE", 0x0B: "CALIBRATE"}
REGS = {5: "ID", 0x28: "torque on/off", 0x2A: "goal position", 0x37: "EEPROM lock", 0x38: "present position"}


def explain(b):
    print(b.hex(" "))
    if len(b) < 6 or b[:2] != b"\xff\xff":
        print("   not a message: it must start with ff ff and have at least 6 bytes\n")
        return
    sid, ln, ins, par = b[2], b[3], b[4], b[5:-1]
    print(f"   to servo {'everyone' if sid == 0xFE else sid}; length {ln} ({'right' if ln == len(b) - 4 else 'WRONG, should be ' + str(len(b) - 4)}); "
          f"instruction {NAMES.get(ins, hex(ins))}")
    if ins in (2, 3, 0x82, 0x83) and par:
        print(f"   register {par[0]} = {REGS.get(par[0], 'not in this lesson')}")
    if ins == 0x83 and len(par) > 1:
        n = par[1]
        for k in range(2, len(par), n + 1):
            d = par[k+1:k+1+n]
            extra = f" = goal {d[0] | d[1] << 8}, time {d[2] | d[3] << 8}, speed {d[4] | d[5] << 8}" if par[0] == 0x2A and len(d) == 6 else ""
            print(f"      servo {par[k]}: {d.hex(' ')}{extra}")
    elif par:
        print(f"   the rest: {par[1:].hex(' ') or '(nothing)'}")
    good = P.checksum(b[2:-1])
    print(f"   checksum: ~({' + '.join(str(x) for x in b[2:-1])}) & 255 = ~{sum(b[2:-1])} & 255 = {good} = {good:02x}, "
          + ("which matches" if good == b[-1] else f"but the message says {b[-1]:02x}: damaged") + "\n")


if len(sys.argv) > 1:
    try:
        explain(bytes(int(x, 16) for x in " ".join(sys.argv[1:]).replace(",", " ").split()))
    except ValueError:
        sys.exit("Give the bytes in hex with spaces, for example: ff ff 01 02 01 fb")
else:
    explain(P.packet(1, 1))
    explain(P.packet(21, P.READ, bytes([P.ADDR_PRESENT, 2])))
    both = b"".join(bytes([i]) + P.word(c) + P.word(0) + P.word(0) for i, c in ((21, 1385), (22, 2711)))
    explain(P.packet(P.BROADCAST, P.SYNC_WRITE, bytes([P.ADDR_GOAL, 6]) + both))
