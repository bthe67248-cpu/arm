"""Software ray-cast renderer (embree via trimesh) for preview images and camera views."""
import math, os
import numpy as np
import trimesh
from PIL import Image

PALETTE = {'part': (0.93, 0.55, 0.16), 'servo': (0.16, 0.16, 0.19), 'bought': (0.70, 0.72, 0.75),
           'table': (0.86, 0.84, 0.80), 'object': (0.25, 0.55, 0.85)}


def look_at(eye, target, up=(0, 0, 1)):
    eye = np.array(eye, float); target = np.array(target, float); up = np.array(up, float)
    f = target - eye; f /= np.linalg.norm(f)
    r = np.cross(f, up); r /= np.linalg.norm(r)
    u = np.cross(r, f)
    return eye, f, r, u


def cast(meshes_colored, eye, f, r, u, W, H, fovy_deg, ortho_h=None):
    """meshes_colored: list of (trimesh, rgb). Returns rgb image, depth along f, hit mask."""
    verts = []; faces = []; cols = []; off = 0
    for m, c in meshes_colored:
        verts.append(m.vertices); faces.append(m.faces + off); off += len(m.vertices)
        cols.append(np.tile(np.array(c, float), (len(m.faces), 1)))
    scene = trimesh.Trimesh(np.vstack(verts), np.vstack(faces), process=False)
    fcol = np.vstack(cols)
    ys, xs = np.mgrid[0:H, 0:W]
    px = (xs + 0.5) / W * 2 - 1; py = 1 - (ys + 0.5) / H * 2
    aspect = W / H
    if ortho_h is None:
        th = math.tan(math.radians(fovy_deg) / 2)
        dirs = f[None, None, :] + px[..., None] * th * aspect * r + py[..., None] * th * u
        dirs = dirs.reshape(-1, 3); dirs /= np.linalg.norm(dirs, axis=1, keepdims=True)
        origins = np.tile(eye, (len(dirs), 1))
    else:
        origins = (eye[None, None, :] + px[..., None] * ortho_h / 2 * aspect * r + py[..., None] * ortho_h / 2 * u).reshape(-1, 3)
        dirs = np.tile(f, (len(origins), 1))
    tri, ray, loc = scene.ray.intersects_id(origins, dirs, multiple_hits=False, return_locations=True)
    img = np.ones((H * W, 3)) * np.array([1.0, 1.0, 1.0])
    depth = np.full(H * W, np.nan)
    n = scene.face_normals[tri]
    d = dirs[ray]
    n = np.where((np.sum(n * d, axis=1) > 0)[:, None], -n, n)
    light = np.array([-0.35, -0.45, 0.82]); light /= np.linalg.norm(light)
    lam = np.clip(np.sum(n * light, axis=1), 0, 1)
    head = np.clip(-np.sum(n * d, axis=1), 0, 1)
    shade = 0.28 + 0.52 * lam + 0.20 * head
    img[ray] = fcol[tri] * shade[:, None]
    depth[ray] = np.sum((loc - eye) * f, axis=1)
    return img.reshape(H, W, 3), depth.reshape(H, W)


def save(img, path):
    Image.fromarray((np.clip(img, 0, 1) * 255).astype(np.uint8)).save(path)


def edges_overlay(img, depth, thresh=6.0):
    """Darken depth discontinuities for a drawing-like look."""
    d = np.nan_to_num(depth, nan=1e6)
    gx = np.abs(np.diff(d, axis=1, prepend=d[:, :1])); gy = np.abs(np.diff(d, axis=0, prepend=d[:1, :]))
    e = (gx > thresh) | (gy > thresh)
    out = img.copy(); out[e] *= 0.25
    return out
