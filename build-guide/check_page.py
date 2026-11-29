"""Runs index.html's own transform code (check_page.js, under node with three@0.147.0) on ~3000 sampled
(step, time, part) cases and compares every world matrix with verify_guide.py, so the page shows exactly what
the checker checked.
Needs node and three.js:  npm install --prefix /tmp/three three@0.147.0   then   python check_page.py
"""
import json, os, sys, subprocess, random, tempfile
import numpy as np
D = os.path.dirname(os.path.abspath(__file__))
src = open(os.path.join(D, 'verify_guide.py')).read().split('\nreport = []')[0]
sys.argv = ['x', '--no-pictures']
g = {'__file__': os.path.join(D, 'verify_guide.py'), '__name__': 'vg'}
exec(compile(src, 'verify_guide.py', 'exec'), g)
STEPS, ITEMS, item_state = g['STEPS'], g['ITEMS'], g['item_state']
random.seed(1)
samples = []
ids = list(ITEMS)
for k, st in enumerate(STEPS):
    for _ in range(60):
        t = random.uniform(0, max(st['dur'], 0.1)); samples.append([k, t, random.choice(ids)])
    for a in st['acts']:            # items while they move
        for j, i in enumerate(a['ids']):
            ti = a['t0'] + a['stagger'] * j
            for f in (0.0, 0.3, 0.5, 0.77, 1.0):
                samples.append([k, ti + a['dur'] * f, i])
    for gname, Gd in g['GROUPS'].items():
        if Gd['step'] == k:
            mem = [i for i, it in ITEMS.items() if it['group'] == gname and it['step'] <= k]
            for f in (0.1, 0.45, 0.8):
                samples.append([k, Gd['t0'] + Gd['dur'] * f, random.choice(mem)])
    h = st.get('hold')
    if h:
        for kk in h['keys']:
            samples.append([k, kk['t'] - 0.3, 'base_block']); samples.append([k, kk['t'] + 0.2, 'servo_yaw'])
tmp = os.path.join(tempfile.gettempdir(), 'guide_samples.json')
json.dump(samples, open(tmp, 'w'))
env = dict(os.environ, NODE_PATH=os.environ.get('NODE_PATH', '/tmp/three/node_modules') + os.pathsep + '/tmp/jscheck/node_modules')
js = json.loads(subprocess.check_output(['node', os.path.join(D, 'check_page.js'), D, tmp], env=env))
worst = 0; vis_mismatch = 0
for (k, t, i), Xj in zip(samples, js):
    vis, X, _ = item_state(i, k, t)
    if (Xj is None) != (not vis):
        vis_mismatch += 1; continue
    if Xj is None:
        continue
    Xj = np.array(Xj).reshape(4, 4).T
    worst = max(worst, np.abs(Xj[:3, 3] - X[:3, 3]).max(), 100 * np.abs(Xj[:3, :3] - X[:3, :3]).max())
print(f'{len(samples)} samples, visibility mismatches {vis_mismatch}, worst difference {worst:.2e} (mm, or 100 x matrix entry)')
sys.exit(0 if vis_mismatch == 0 and worst < 1e-2 else 1)
