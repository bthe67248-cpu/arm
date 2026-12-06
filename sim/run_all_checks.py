"""Rebuild every model and rerun every check, write the results_*.json files and print one summary table.

    python sim/run_all_checks.py            everything (about 10 minutes: check_tipping alone takes about 4)
    python sim/run_all_checks.py --quick    skip check_tipping and grasp_cube (the two slow ones; their old results stay)
    python sim/run_all_checks.py --skip tipping,grasp,cameras,pairing

Works from a fresh clone: it needs only the packages the checks already use (numpy, mujoco, trimesh, ...), and writes only under sim/ (and out/renders/
for check_cameras). It does not touch cad/, fea/ or build-guide/ (grasp_cube.py writes the build guide's animation only when you give it --anim).
Exit code 0 if every step ran, 1 if a step crashed. A check that ran but reports a limit exceeded is shown in the table as a warning, not as a crash.
"""
import json, os, subprocess, sys, time

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, '..'))

STEPS = [                       # (name, script, cwd)
    ('build', 'build_model.py', HERE),
    ('pairing', os.path.join(ROOT, 'control', 'test_pairing.py'), os.path.join(ROOT, 'control')),
    ('torque', 'check_torque.py', HERE),
    ('motion', 'check_motion.py', HERE),
    ('poweroff', 'check_poweroff.py', HERE),
    ('tipping', 'check_tipping.py', HERE),
    ('cameras', 'check_cameras.py', HERE),
    ('grasp', 'grasp_cube.py', HERE),
]


def load(name):
    p = os.path.join(HERE, f'results_{name}.json')
    return json.load(open(p)) if os.path.exists(p) else None


def run_steps(skip):
    status = {}
    for name, script, cwd in STEPS:
        if name in skip:
            status[name] = ('skipped', 0.0)
            continue
        t = time.time()
        path = script if os.path.isabs(script) else os.path.join(HERE, script)
        print(f'--- {name}: {os.path.relpath(path, ROOT)}', flush=True)
        log = os.path.join(HERE, f'.run_all_{name}.log')
        with open(log, 'w') as f:
            r = subprocess.run([sys.executable, path], cwd=cwd, stdout=f, stderr=subprocess.STDOUT)
        dt = time.time() - t
        status[name] = ('ok' if r.returncode == 0 else f'FAILED (exit {r.returncode}, see {os.path.relpath(log, ROOT)})', dt)
        if r.returncode == 0:
            os.remove(log)
        print(f'    {status[name][0]} in {dt:.0f} s', flush=True)
    return status


def row(rows, what, value, note=''):
    rows.append((what, value, note))


def summary():
    rows = []
    t = load('torque')
    if t:
        i = t['infill_50']
        for r in i['straight_level_per_servo_Nm']:
            row(rows, f"torque  arm straight out, {r['payload_g']:>3} g, shoulder per servo", f"{r['shoulder']:.3f} N m ({r['shoulder_pct_rated6V']} % of 0.294)",
                f"no gear {r['shoulder_nogear']:.3f}; elbow {r['elbow']:.3f}, wrist {r['wrist']:.3f}")
        w = i['whole_range_worst_50g']
        row(rows, 'torque  whole range, 50 g, worst per servo', f"sh {w['shoulder']['Nm']:.3f}  el {w['elbow']['Nm']:.3f}  wr {w['wrist']['Nm']:.3f} N m",
            f"no gear sh {i['whole_range_worst_50g_shoulder_nogear_Nm']:.3f}")
        m = i['straight_level_max_payload_g']
        lj = i['straight_level_max_payload_limiting_joint']
        row(rows, 'torque  max payload straight out, rated', f"6 V {m['rated_6V']} g ({lj['rated_6V'][1]}), 7.4 V {m['rated_7V4']} g ({lj['rated_7V4'][1]})",
            'no gear 6 V %s g, 7.4 V %s g' % (i['straight_level_max_payload_g_nogear']['rated_6V'][0], i['straight_level_max_payload_g_nogear']['rated_7V4'][0]))
        h = i['reach_holding_50g_mm']
        row(rows, 'torque  reach holding 50 g (6 V, z25)', f"{h['max_payload_g_rated6V_z25']} mm", f"7.4 V {h['max_payload_g_rated7V4_z25']} mm")
        v = t.get('v2_spring_reference', {}).get('infill_50')
        if v:
            row(rows, 'torque  v2 (spring) for comparison', f"max payload 6 V {v['straight_level_max_payload_g']['rated_6V']} g, 7.4 V {v['straight_level_max_payload_g']['rated_7V4']} g",
                f"worst sh {v['whole_range_worst_50g']['shoulder']['Nm']:.3f}")
    mo = load('motion')
    if mo:
        for k, r in mo['pick_place'].items():
            if 'no_lash' in k:
                continue
            e = r['max_tracking_err_deg']
            over = ' (over 0.294)' if r['shoulder_peak_torque_per_servo_Nm'] > 0.294 and r['supply_V'] < 7 else ''
            row(rows, f'motion  pick-place {k}', f"bus peak {r['peak_bus_current_A']:.2f} A, mean {r['mean_bus_current_A']:.2f} A (limit {mo['supply_limit_A']:.0f} A)",
                f"shoulder peak {r['shoulder_peak_torque_per_servo_Nm']:.3f} N m/servo{over}; track err max {max(e.values()):.1f} deg ({max(e, key=e.get)})")
    p = load('poweroff')
    if p:
        park = p['PARK (shoulder 100, elbow -10)']['geared_f1']
        home = p['HOME (shoulder 90, elbow -90)']['geared_f1']
        row(rows, 'poweroff  PARK stays up (f1, f3, 50 g)', 'yes' if all(p['PARK (shoulder 100, elbow -10)'][k]['table_touch_s'] is None for k in p['PARK (shoulder 100, elbow -10)']) else 'NO',
            f"lowest point {park['min_lowest_mm']:.0f} mm")
        row(rows, 'poweroff  HOME falls to the table', f"after {home['table_touch_s']} s at {home['speed_at_touch_dps']:.0f} deg/s", 'friction x1; no spring')
    ti = load('tipping')
    if ti:
        i = ti['infill_50']
        d = i['dynamic']
        worst = min(d.items(), key=lambda kv: kv[1]['min_cop_margin_mm'])
        row(rows, 'tipping  static 50 g, margin', f"{i['static_50g']['margin_mm']} mm", f"target {ti['cop_margin_target_mm']:.0f} mm")
        row(rows, 'tipping  worst dynamic margin (taped base)', f"{worst[1]['min_cop_margin_mm']} mm", worst[0])
    g = load('grasp')
    if g:
        n = g['nominal']
        row(rows, 'grasp   cube lift / slip / grip force', f"{n['cube_lifted_mm']} mm / {n['cube_slip_in_gripper_mm']} mm / {n['grip_force_per_pad_N_while_carried']['mean']} N",
            f"needs {n['friction_needed_per_pad_N']} N per pad at mu 0.35")
    c = load('cameras')
    if c:
        row(rows, 'cameras  best A010 park pose', c['a010']['best_park_pose'], '')
    return rows


def main(argv):
    skip = set()
    if '--quick' in argv:
        skip |= {'tipping', 'grasp'}
    if '--skip' in argv:
        skip |= set(argv[argv.index('--skip') + 1].split(','))
    t0 = time.time()
    status = run_steps(skip)
    print('\n=== steps ===')
    for name, (s, dt) in status.items():
        print(f'{name:10} {s:60} {dt:6.0f} s')
    print('\n=== summary (from the results_*.json files) ===')
    rows = summary()
    w = max(len(r[0]) for r in rows) if rows else 10
    w2 = max(len(r[1]) for r in rows) if rows else 10
    for a, b, c in rows:
        print(f'{a:{w}}  {b:{w2}}  {c}')
    bad = [n for n, (s, _) in status.items() if s.startswith('FAILED')]
    print(f'\ntotal {time.time() - t0:.0f} s; ' + ('failed: ' + ', '.join(bad) if bad else 'all steps ran'))
    return 1 if bad else 0


if __name__ == '__main__':
    sys.exit(main(sys.argv[1:]))
