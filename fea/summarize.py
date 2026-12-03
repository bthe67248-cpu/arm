"""Markdown summary table of results/*.json: per body, per load category: min safety factor (raw / smoothed), max von Mises."""
import json, os, sys
HERE = os.path.dirname(os.path.abspath(__file__))
ORDER = ['upper_arm', 'forearm', 'wrist_bracket', 'roll_link', 'finger_L', 'finger_R', 'tower_upper',
         'horn_coupler_p', 'horn_coupler_n', 'yaw_shaft_p', 'yaw_shaft_n', 'horn_coupler_p1', 'horn_coupler_n1', 'yaw_shaft_p1', 'yaw_shaft_n1']
CATS = {'a': 'static_50g', 'b': 'dynamic', 'c': 'stall', 'd': 'push'}
ALLOW = {'a': (10, 4.4), 'b': (20, 8.9), 'c': (45, 20), 'd': (20, 8.9)}      # in-plane / across, MPa
REQ = {'a': 1.0, 'b': 1.0, 'c': 1.5, 'd': 1.0}


def rows(fn):
    r = json.load(open(os.path.join(HERE, 'results', fn + '.json')))
    out = {}
    for cn, c in r['cases'].items():
        cat = cn[0]
        for b, d in c['bodies'].items():
            o = out.setdefault(b, {}).setdefault(cat, dict(vm=0, vm_sm=0, p1_sm=0, sn_sm=0, tau_sm=0, vm_far=0, case=''))
            if d['vm_sm'] > o['vm_sm']:
                o.update(vm=d['vm'], vm_sm=d['vm_sm'], p1_sm=d['p1_sm'], sn_sm=d['s_n_sm'], tau_sm=d['tau_n_sm'], vm_far=d['vm_far'], case=cn)
    return r, out


def main(models=None):
    """Table 1: min SF per load category (raw integration-point / far from clamps / smoothed 1.5 mm) with the governing body.
    Table 2: max stresses per body (von Mises raw / smoothed, in-plane principal and across-layer normal, smoothed)."""
    t1 = ['| part | a static | b dynamic | c stall (req 1.5) | d push |', '|---|---|---|---|---|']
    t2 = ['| body | cat | case | vM raw | vM sm | p1 sm (in-plane) | s_n sm (across layers) | tau_n sm |', '|---|---|---|---|---|---|---|---|']
    for m in (models or ORDER):
        if not os.path.exists(os.path.join(HERE, 'results', m + '.json')):
            continue
        r, out = rows(m)
        cell = {}
        for cn, c in r['cases'].items():
            k = cn[0]
            if k not in cell or c['SF_sm'] < cell[k]['SF_sm']:
                cell[k] = c
        f = lambda k: ('%.2f / %.2f / %.1f (%s)' % (cell[k]['SF'], cell[k]['SF_far'], cell[k]['SF_sm'], str(cell[k]['SF_body_sm']).replace('_', ' '))) if k in cell else '-'
        t1.append(f'| {m} | ' + ' | '.join(f(k) for k in 'abcd') + ' |')
        for b, cats in out.items():
            for cat in 'abcd':
                if cat in cats and cats[cat]['vm_sm'] > 1e-6:
                    d = cats[cat]
                    t2.append(f'| {b} | {cat} | {d["case"][2:]} | {d["vm"]:.1f} | {d["vm_sm"]:.1f} | {d["p1_sm"]:.1f} | {d["sn_sm"]:.1f} | {d["tau_sm"]:.1f} |')
    return 'SF cells: raw / far-from-clamps / smoothed (governing body at the smoothed value)\n\n' + '\n'.join(t1) + '\n\n' + '\n'.join(t2)


if __name__ == '__main__':
    print(main(sys.argv[1:] or None))
