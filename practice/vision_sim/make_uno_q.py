"""Packs a learned policy for the Arduino UNO Q: plain C, no libraries, plus a speed test to run on the board.

    python make_uno_q.py g11            writes uno_q/policy.h, policy_test.c, policy.py and policy.npz
"""
import os
import shutil
import subprocess
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
name = sys.argv[1] if len(sys.argv) > 1 else sys.exit(__doc__)
z = np.load(os.path.join(HERE, "policies", name + ".npz"))
L = [(z[f"net_{k}_weight"].astype(np.float32), z[f"net_{k}_bias"].astype(np.float32)) for k in (0, 2, 4)]
out = os.path.join(HERE, "uno_q")
os.makedirs(out, exist_ok=True)
arr = lambda n, a: f"static const float {n}[{a.size}] = {{{','.join(f'{v:.8g}f' if '.' in f'{v:.8g}' or 'e' in f'{v:.8g}' else f'{v:.8g}.0f' for v in a.ravel())}}};\n"
h = "/* made by make_uno_q.py from " + name + ": do not edit */\n#include <math.h>\n"
for k, (W, b) in enumerate(L):
    h += arr(f"W{k}", W) + arr(f"B{k}", b)
sizes = [L[0][0].shape[1]] + [W.shape[0] for W, _ in L]
h += f"#define POLICY_IN {sizes[0]}\n#define POLICY_OUT {sizes[3]}\n"
h += """static void layer(const float *W, const float *b, const float *x, int nin, int nout, float *y, int last) {
    for (int i = 0; i < nout; i++) {
        float s = b[i];
        const float *w = W + (long)i*nin;
        for (int j = 0; j < nin; j++) s += w[j]*x[j];
        y[i] = last ? tanhf(s) : (s > 0 ? s : expm1f(s));
    }
}
"""
h += f"""static void policy(const float *x, float *out) {{
    static float a[{sizes[1]}], b[{sizes[2]}];
    layer(W0, B0, x, {sizes[0]}, {sizes[1]}, a, 0);
    layer(W1, B1, a, {sizes[1]}, {sizes[2]}, b, 0);
    layer(W2, B2, b, {sizes[2]}, {sizes[3]}, out, 1);
}}
"""
open(os.path.join(out, "policy.h"), "w", newline="\n").write(h)
open(os.path.join(out, "policy_test.c"), "w", newline="\n").write("""/* on the UNO Q:  gcc -O2 policy_test.c -o policy_test -lm && ./policy_test */
#include <stdio.h>
#include <time.h>
#include "policy.h"
int main(void) {
    float x[POLICY_IN], y[POLICY_OUT];
    for (int i = 0; i < POLICY_IN; i++) x[i] = sinf(i*0.7f);
    policy(x, y);
    for (int i = 0; i < POLICY_OUT; i++) printf("%.6f ", y[i]);
    struct timespec a, b;
    clock_gettime(CLOCK_MONOTONIC, &a);
    float s = 0;
    for (int n = 0; n < 2000; n++) { x[n % POLICY_IN] += 0.001f; policy(x, y); s += y[0]; }
    clock_gettime(CLOCK_MONOTONIC, &b);
    printf("\\n%.1f microseconds per decision (%f)\\n", ((b.tv_sec - a.tv_sec)*1e9 + (b.tv_nsec - a.tv_nsec))/2000/1000.0, s);
    return 0;
}
""")
open(os.path.join(out, "policy.py"), "w", newline="\n").write('''"""The policy in numpy. On the UNO Q:  python3 policy.py   (needs only numpy)"""
import os
import time

import numpy as np

z = np.load(os.path.join(os.path.dirname(os.path.abspath(__file__)), "policy.npz"))
L = [(z[f"net_{k}_weight"].astype(np.float32), z[f"net_{k}_bias"].astype(np.float32)) for k in (0, 2, 4)]


def policy(x):
    for k, (W, b) in enumerate(L):
        x = W @ x + b
        x = np.where(x > 0, x, np.expm1(np.minimum(x, 0))) if k < 2 else np.tanh(x)
    return x


if __name__ == "__main__":
    x = np.sin(np.arange(L[0][0].shape[1])*0.7).astype(np.float32)
    print(*[f"{v:.6f}" for v in policy(x)])
    t = time.perf_counter()
    for _ in range(2000):
        policy(x)
    print(f"{(time.perf_counter() - t)/2000*1e6:.1f} microseconds per decision")
''')
shutil.copy(os.path.join(HERE, "policies", name + ".npz"), os.path.join(out, "policy.npz"))
params = sum(W.size + b.size for W, b in L)
print(f"{name}: {params:,} numbers = {params*4/1024:.0f} KB; {sum(W.size for W, _ in L):,} multiplications per decision")
gcc = shutil.which("gcc")
if gcc:
    exe = os.path.join(os.environ.get("TEMP", out), "policy_test.exe")
    subprocess.run([gcc, "-O2", os.path.join(out, "policy_test.c"), "-o", exe, "-lm"], check=True)
    c = subprocess.run([exe], capture_output=True, text=True).stdout
    p = subprocess.run([sys.executable, os.path.join(out, "policy.py")], capture_output=True, text=True).stdout
    print("C on this PC:     ", c.strip().replace("\n", " | "))
    print("numpy on this PC: ", p.strip().replace("\n", " | "))
    d = np.abs(np.array(c.split("\n")[0].split(), float) - np.array(p.split("\n")[0].split(), float)).max()
    print(f"biggest difference between the two: {d:.1e}")
