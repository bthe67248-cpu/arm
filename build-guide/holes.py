"""Records every screw hole and captive-nut slot the CAD cuts, per part, in the part's own (link) frame, and writes build-guide/holes.json.

The recorder itself lives in cad/holes_v3.py (it patches cad/parts.py and cad/shoulder.py, which cut the v3 shoulder's holes); this is
a thin wrapper that runs it and writes the file the guide reads. holes.json: {part: [{kind, p, n, depth, cb, ...}]}, kinds as in
cad/holes_v3.py (m2_csk, m3_cb, m3_nut_slot, m3_clear). Needs the cached meshes in out/mesh_cache.pkl (it never rebuilds them):
run  python -c "import assembly as A; A.load_meshes(rebuild=True)"  in cad/ after any CAD change.

Run:  python holes.py        (exit status 1 if a nut slot has no screw on its axis)
"""
import json, os, sys
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'cad'))
import holes_v3 as H

if __name__ == '__main__':
    h, unmatched = H.record_all()
    json.dump(h, open(os.path.join(HERE, 'holes.json'), 'w'), indent=0)
    n = sum(len(v) for v in h.values())
    print(f'{n} records in {len(h)} parts written to holes.json')
    for u in unmatched:
        print('NO SCREW FOUND for the nut slot in', u[0], 'at', u[1], ':', u[2])
    sys.exit(1 if unmatched else 0)
