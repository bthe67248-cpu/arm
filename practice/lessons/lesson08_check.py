"""Lesson 8: tests YOUR my_packets.py against Duet's pairing.py. No servo needed."""
import random
import traceback

from base import *
import pairing as P

if not os.path.exists(os.path.join(HERE, "my_packets.py")):
    sys.exit("my_packets.py is not here yet. Write it in lesson 8 first (and check it is not called my_packets.py.txt).")
try:
    import my_packets as M
except Exception:
    print("my_packets.py stopped with an error:\n")
    print(traceback.format_exc(limit=-1))
    sys.exit(1)


def call(name, *a):
    if not hasattr(M, name):
        sys.exit(f"my_packets.py has no function called {name}.")
    try:
        return getattr(M, name)(*a)
    except Exception as e:
        sys.exit(f"{name}{a} stopped with {type(e).__name__}: {e}")


def expect(what, got, want, hint):
    if isinstance(got, (bytearray, list)) and isinstance(want, bytes):
        got = bytes(got)
    if got != want:
        show = lambda v: v.hex(" ") if isinstance(v, bytes) else repr(v)
        sys.exit(f"{what}: you gave {show(got)}, expected {show(want)}.\nHint: {hint}")


random.seed(1)
expect("checksum of 01 02 01", call("checksum", bytes([1, 2, 1])), 0xFB, "add the bytes, flip every bit with ~, keep the low 8 bits with & 0xFF")
for _ in range(500):
    b = bytes(random.randrange(256) for _ in range(random.randrange(1, 30)))
    expect(f"checksum of {b.hex(' ')}", call("checksum", b), P.checksum(b), "the sum can be over 255: the & 0xFF goes last")
print("checksum: right")
for v in (0, 1, 255, 256, 2048, 4095, 65535):
    expect(f"word({v})", call("word", v), P.word(v), "low byte first: v & 0xFF, then v >> 8")
print("word: right")
expect("a ping to servo 1", call("packet", 1, 0x01, b""), bytes.fromhex("ffff010201fb"), "FF FF, then ID, then length = number of params + 2, then instruction, params, checksum")
for _ in range(500):
    a = (random.randrange(254), random.choice([1, 2, 3, 0x83]), bytes(random.randrange(256) for _ in range(random.randrange(20))))
    expect(f"packet{a}", call("packet", *a), P.packet(*a), "the checksum covers everything after FF FF")
print("packet: right")
for _ in range(500):
    sid, err, par = random.randrange(254), random.choice([0, 0, 0x20]), bytes(random.randrange(254) for _ in range(random.randrange(8)))
    body = bytes([sid, len(par) + 2, err]) + par
    reply = b"\xff\xff" + body + bytes([P.checksum(body)])
    got = call("parse", reply)
    expect(f"parse({reply.hex(' ')})", None if got is None else (got[0], got[1], bytes(got[2])), (sid, err, par), "byte 2 is the ID, 3 the length, 4 the error, then length - 2 bytes of params")
    bad = bytearray(reply)
    bad[-1] ^= 0x01
    expect(f"parse of a damaged reply {bytes(bad).hex(' ')}", call("parse", bytes(bad)), None, "work out the checksum yourself and return None if it is different")
for n in range(6):
    expect(f"parse of only the first {n} bytes", call("parse", bytes.fromhex("ffff010200fc")[:n]), None, "check that enough bytes arrived before reading them")
print("parse: right")
print("Your packets match Duet's.")
