"""Run a repo script with trimesh's capped plane slice done by manifold3d (no networkx needed).
Only slice_mesh_plane(..., cap=True) calls with one plane are replaced; anything else goes to trimesh as before.
Usage: python run_capslice.py <script.py> [args...]"""
import sys, os, runpy
import numpy as np
import trimesh, trimesh.intersections as TI
import manifold3d as M3

_orig = TI.slice_mesh_plane

def capped(mesh, plane_normal, plane_origin, cap=False, **kw):
    n = np.asarray(plane_normal, float).reshape(-1)
    o = np.asarray(plane_origin, float).reshape(-1)
    if not cap or n.size != 3:
        return _orig(mesh, plane_normal, plane_origin, cap=cap, **kw)
    n = n / np.linalg.norm(n)
    man = M3.Manifold(M3.Mesh(vert_properties=np.asarray(mesh.vertices, np.float32), tri_verts=np.asarray(mesh.faces, np.uint32)))
    if man.status() != M3.Error.NoError or man.is_empty():
        raise ValueError(f'mesh is not manifold for the capped slice: {man.status()}')
    kept = man.trim_by_plane(tuple(n), float(n @ o))
    mm = kept.to_mesh()
    return trimesh.Trimesh(np.asarray(mm.vert_properties)[:, :3], np.asarray(mm.tri_verts), process=False)

TI.slice_mesh_plane = capped
trimesh.intersections.slice_mesh_plane = capped
script = os.path.abspath(sys.argv[1]); sys.argv = sys.argv[1:]
sys.path.insert(0, os.path.dirname(script))
runpy.run_path(script, run_name='__main__')
