"""Score pickup policies in the GPU world by kind of start: unaligned (turned to the arm's yaw, as after a failed alignment),
and a wrong first estimate (turned 15-40 deg off the block). Same scenes for every policy.
    <python with ROCm torch> -B rl_smooth_eval.py g12_640 g12s_w0 g12s_lo g12s_mid"""
import json, os, sys
import numpy as np
import torch
import rl_gpu

dev = "cuda" if torch.cuda.is_available() else "cpu"
rows = {}
for name in sys.argv[1:]:
    pi = rl_gpu.Policy().to(dev)
    z = np.load(os.path.join(rl_gpu.OUT, name + ".npz"))
    pi.load_state_dict({k: torch.tensor(z[k.replace(".", "_")]) for k in pi.state_dict()})
    s = rl_gpu.score(pi, dev, n=20000, seed=7, lag_lo=0.15, wrong=0.5, detail=True)
    rows[name] = s
    print(f"{name:12s} won {100*s['won']:5.1f} %  off {s['off']:.2f} mm  twist {s['skew']:.2f} deg  jerk {s['jerk']:.3f}  "
          + "  ".join(f"{k}: won {100*s[k]['won']:.1f} %, turn {s[k]['turn_deg']:.0f} deg (p90 {s[k]['turn_p90']:.0f}), flips {s[k]['flips']:.2f}, "
                      f"steps {s[k]['steps']:.1f}" for k in ("unaligned", "wrong") if k in s), flush=True)
json.dump(rows, open(os.path.join(rl_gpu.OUT, "..", "..", "..", "cad_v4", "out", "pickup", "smooth_gpu_eval.json"), "w"), indent=1)
