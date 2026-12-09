"""Messages between the learner (xfer_train.py, GPU python) and the episode workers (xfer_learn.py worker, MuJoCo python):
4-byte length + an .npz (arrays, plus 'meta' = everything else as JSON). Only numpy here: both pythons can import it."""
import io
import json
import struct

import numpy as np

OBS_N = 35            # = xfer_learn.OBS_N (11 + 2 x 12)
DT = 0.12


def pack(d):
    arrays = {k: v for k, v in d.items() if isinstance(v, np.ndarray)}
    meta = {k: v for k, v in d.items() if not isinstance(v, np.ndarray)}
    arrays["meta"] = np.frombuffer(json.dumps(meta, default=float).encode(), np.uint8)
    b = io.BytesIO()
    np.savez(b, **arrays)
    return b.getvalue()


def unpack(b):
    z = np.load(io.BytesIO(b))
    d = {k: z[k] for k in z.files if k != "meta"}
    d.update(json.loads(bytes(z["meta"]).decode()))
    return d


def send(f, d):
    b = pack(d)
    f.write(struct.pack("<I", len(b)) + b)
    f.flush()


def recv(f):
    h = f.read(4)
    if len(h) < 4:
        return None
    n = struct.unpack("<I", h)[0]
    buf = b""
    while len(buf) < n:
        part = f.read(n - len(buf))
        if not part:
            return None
        buf += part
    return unpack(buf)
