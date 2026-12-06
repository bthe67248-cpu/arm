#!/usr/bin/env bash
# Regenerate the whole build guide, its pictures and its checks from cad/ and out/, one step at a time (the steps are heavy: do not run
# anything else beside them).   Usage:  PY=/path/to/python bash build-guide/regenerate.sh
#   PY      the Python with cadquery, trimesh, manifold3d, mujoco, embreex   (default: python)
#   NODE_PATH  must reach three@0.147.0 for the page check (npm install --prefix /tmp/three three@0.147.0; NODE_PATH=/tmp/three/node_modules)
# Stops at the first failing step. Nothing is pushed, installed or bought by this script.
set -euo pipefail
PY="${PY:-python}"
ROOT="$(cd "$(dirname "$0")/.." && pwd)"

echo "== 1/8 CAD: meshes, STL, STEP, parts_info.json (and the timing rest: out/rest_parts_info.json)"
( cd "$ROOT/cad" && "$PY" -c "import assembly as A; A.load_meshes(rebuild=True)" && "$PY" build.py && "$PY" timing_rest.py )
echo "== 2/8 pictures: whole arm, exploded shoulder, servo test stand, timing rest in use, yaw coupler exploded (out/renders/)"
( cd "$ROOT/cad" && "$PY" run_capslice.py make_renders.py && "$PY" render_shoulder.py && "$PY" render_test_stand.py && "$PY" run_capslice.py render_rest.py )
echo "== 3/8 holes: every screw hole and nut slot in the CAD"
( cd "$ROOT/cad" && "$PY" holes_v3.py ) && ( cd "$ROOT/build-guide" && "$PY" holes.py )
echo "== 4/8 grasp animation for the last panel (MuJoCo)"
( cd "$ROOT/sim" && "$PY" build_model.py && "$PY" grasp_cube.py --anim )
echo "== 5/8 guide data: guide.json, parts.json, parts.bin"
( cd "$ROOT/build-guide" && "$PY" make_assets.py )
echo "== 6/8 guide checker with the storyboard pictures (about 8 minutes)"
( cd "$ROOT/build-guide" && "$PY" verify_guide.py )
echo "== 7/8 page maths against the checker (needs Node and NODE_PATH, see above)"
( cd "$ROOT/build-guide" && NODE_PATH="${NODE_PATH:-/tmp/three/node_modules}" "$PY" check_page.py )
echo "== 8/8 screws and BOM, timing rest"
( cd "$ROOT/cad" && "$PY" check_screws.py && "$PY" check_print.py timing_rest && "$PY" check_timing_rest.py )
echo "done"
