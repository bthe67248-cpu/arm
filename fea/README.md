# fea/ - structural toolkit for the arm (CadQuery -> gmsh -> CalculiX)

Everything here is read-only with respect to `cad/` and `sim/` (they are imported, never edited).
Units: mm, N, tonne, MPa. All parts are analysed in their own link frame (the frame of `cad/params.py`).

## One command per part

```bash
cd fea
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1
/home/user/venv/bin/python run_models.py upper_arm            # -> results/upper_arm.json   (about 3-6 min)
/home/user/venv/bin/python plots.py upper_arm                 # -> results/map_upper_arm.png (utilisation map)
```

Models: `upper_arm forearm wrist_bracket roll_link finger_L finger_R tower_upper (v3 shoulder and yaw Oldham models: see run_shoulder.py, run_yaw.py)`
(`upper_arm` = two plates + spacer + elbow cradle, `forearm` = two plates + spacer + wrist cradle, `roll_link` = gripper frame + cover).
Options: `--h <mm>` global element size, `--tag name` result name, `--escale s` scales the plastic modulus (stiffness sensitivity).

The run builds the CAD part from `cad/parts.py` (so a changed `cad/` part is picked up automatically), meshes it (2nd-order tets,
curvature-refined), applies the real boundary conditions (rigid patches on horn bolt circles / servo case screw faces, tied bolt
clamps between plates, spacer and cradle) with the orthotropic PLA, solves **unit load cases once** (6 wrench components per
interface plus own-mass accelerations), and then superposes them for every load case:

| case | what |
|---|---|
| a_static_50g | straight, level, 50 g payload, from the sim (MuJoCo inverse dynamics, `loads.py`) |
| b_dynamic_peak | worst instant of the `check_motion` moves (0.5 s and 0.8 s runs), including link inertia |
| c_* | servo stall 1.47 N m against a blocked link (both signs), gravity included, SF >= 1.5 on strength |
| d_push_10N | 10 N lateral push at the gripper tip, with and without the static state |

Output per case and body: max von Mises, max in-plane principal (with the layer direction), across-layer normal, interlaminar
shear, each as *raw* (integration points), *far* (excluding elements next to the clamp patches) and *smoothed*
(1.5 mm volume average; the raw value is singular at tie edges and re-entrant corners and does not converge with the mesh).
Safety factors use 45 / 20 MPa (in-plane / across layers) for abuse, and 10 / 20 MPa (sustained / transient) with the across-layer
value scaled by 20/45. The JSON also holds the tool-centre deflection caused by that part's compliance and its 6x6 flexibility.

## Changed part (prototype geometry)

A prototype module defines `VARIANTS = {model: {name: fn}}`; `fn()` returns `(builder_kwargs, {part: shape})` built from the
`cad/` shapes with cuts / ribs (see `proto_common.py`, `proto_links.py`, `proto_wrist.py`):

```bash
/home/user/venv/bin/python run_models.py wrist_bracket --proto proto_wrist:v1     # -> results/wrist_bracket_proto_wrist_v1.json
```

The JSON gets a `proto` block: grams (50 % infill, `cad/mass.py`), where the material was removed, and the static shoulder /
elbow / wrist torque change from the MuJoCo model (`torque_effect.py`). To check a edited `cad/` part instead, edit `cad/` and
run the model without `--proto`.

## Frequencies

```bash
/home/user/venv/bin/python modal.py          # beam network from the 6x6 flexibilities in results/*.json -> results/modal.json
/home/user/venv/bin/python validate_modal.py # CalculiX *FREQUENCY of the upper arm against the beam formula
```

## Files

`fe.py` toolkit core (mesh, rigid patches, ties, `.inp` writer, CalculiX run with cache, stress metrics, unit-load superposition);
`models.py` model builders; `loads.py` sim load extraction (`results/loads_*.npz`); `run_models.py` cases, SF, deflection;
`modal.py`, `validate_modal.py` frequencies; `plots.py` utilisation maps; `torque_effect.py` shoulder torque from mass changes;
`proto_*.py` prototypes; `REPORT.md` results; `work/` scratch (meshes, caches), `results/` outputs.

Solver notes: CalculiX 2.21 with SPOOLES only; run one solve at a time. If a mesh has an inverted curved tet the builder falls
back to straight-sided mid-nodes and prints `[mesh] ... minSJ`.
