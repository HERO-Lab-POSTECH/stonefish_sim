#!/usr/bin/env python3
"""Evaluation ground truth for the krit evaluation datasets -- EVALUATION ONLY.

Everything written here is privileged scene knowledge. It may be used to score a
map or a trajectory and to make offline training labels, never as an input of an
estimator that runs on the robot.

The single source is the world file (``world_eval.scn``); nothing is typed by hand:

* ``objects.json``  -- every ``<static name="eval_*">`` object: shape, dimensions,
  pose in world_ned (position, roll-pitch-yaw, quaternion x y z w), segmentation
  class, exact volume, and the volume above the seabed (what a sensor can see).
* ``objects/<name>.ply`` -- each object's surface in world_ned.
* ``terrain_world_ned.ply`` -- the seabed + structure mesh in world_ned.
* ``scene_world_ned.ply`` -- terrain and objects together (for shape metrics).
* ``heightfield.npz`` -- seabed depth z(x, y) (NED, metres, top surface) over the
  survey box on a regular grid, for quick altitude / height lookups.
* ``area.json`` -- the 15 m x 15 m evaluation area and the survey box.

Conventions (Stonefish): world_ned (x north, y east, z down); a world_transform
rpy is R = Rz(yaw) Ry(pitch) Rx(roll); a cylinder's axis is its local z; mesh
vertices are scaled, then placed by <origin>, then by <world_transform>.

usage: ground_truth.py <stonefish_description share or source dir> <out dir>
"""
import json
import os
import sys
import xml.etree.ElementTree as ET

import numpy as np
import trimesh
from scipy.spatial import Delaunay

EVAL_AREA = {'x': [-7.5, 7.5], 'y': [3.0, 18.0]}      # 15 m x 15 m, fixed before any result
SURVEY_BOX = {'x': [-12.0, 12.0], 'y': [-8.0, 20.0]}  # covers both routes plus margin
HF_RES = 0.1          # heightfield output grid [m]
SAMPLE = 0.02         # volume sampling step [m]


def rpy_matrix(r, p, y):
    cr, sr, cp, sp, cy, sy = np.cos(r), np.sin(r), np.cos(p), np.sin(p), np.cos(y), np.sin(y)
    rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
    return rz @ ry @ rx


def homogeneous(xyz, rpy):
    t = np.eye(4)
    t[:3, :3] = rpy_matrix(*rpy)
    t[:3, 3] = xyz
    return t


def vec(text):
    return [float(v) for v in text.split()]


def rasterize_top(tris, x0, x1, y0, y1, res):
    """Top surface (smallest NED z) of a triangle soup on a regular xy grid."""
    xs = np.arange(x0, x1 + 1e-9, res)
    ys = np.arange(y0, y1 + 1e-9, res)
    z = np.full((len(xs), len(ys)), np.inf)
    keep = ((tris[:, :, 0].max(1) >= x0) & (tris[:, :, 0].min(1) <= x1)
            & (tris[:, :, 1].max(1) >= y0) & (tris[:, :, 1].min(1) <= y1))
    for a, b, c in tris[keep]:
        tri = np.array([a, b, c])
        i0 = max(0, int(np.ceil((tri[:, 0].min() - x0) / res)))
        i1 = min(len(xs) - 1, int(np.floor((tri[:, 0].max() - x0) / res)))
        j0 = max(0, int(np.ceil((tri[:, 1].min() - y0) / res)))
        j1 = min(len(ys) - 1, int(np.floor((tri[:, 1].max() - y0) / res)))
        if i1 < i0 or j1 < j0:
            continue
        gx, gy = np.meshgrid(xs[i0:i1 + 1], ys[j0:j1 + 1], indexing='ij')
        v0, v1 = b[:2] - a[:2], c[:2] - a[:2]
        den = v0[0] * v1[1] - v1[0] * v0[1]
        if abs(den) < 1e-12:
            continue
        px, py = gx - a[0], gy - a[1]
        u = (px * v1[1] - v1[0] * py) / den
        v = (v0[0] * py - px * v0[1]) / den
        inside = (u >= -1e-9) & (v >= -1e-9) & (u + v <= 1 + 1e-9)
        zz = a[2] + u * (b[2] - a[2]) + v * (c[2] - a[2])
        sub = z[i0:i1 + 1, j0:j1 + 1]
        sub[inside] = np.minimum(sub[inside], zz[inside])
    z[np.isinf(z)] = np.nan
    return xs, ys, z


def load_mesh(data_root, mesh_el, origin_el):
    m = trimesh.load(os.path.join(data_root, mesh_el.get('filename')), force='mesh', process=False)
    m.apply_scale(float(mesh_el.get('scale', '1.0')))
    if origin_el is not None:
        m.apply_transform(homogeneous(vec(origin_el.get('xyz', '0 0 0')), vec(origin_el.get('rpy', '0 0 0'))))
    return m


def object_local(st, data_root):
    """Surface mesh (object frame), exact volume, and an inside-test for one <static>."""
    kind = st.get('type')
    dims = st.find('dimensions')
    origin = st.find('origin')
    t_origin = homogeneous(vec(origin.get('xyz', '0 0 0')), vec(origin.get('rpy', '0 0 0'))) \
        if origin is not None else np.eye(4)
    if kind == 'box':
        ext = np.array(vec(dims.get('xyz')))
        mesh = trimesh.creation.box(extents=ext)
        volume, method = float(np.prod(ext)), 'exact'
        inside = lambda p: np.all(np.abs(p) <= ext / 2, axis=1)
        d = {'xyz': ext.tolist()}
    elif kind == 'cylinder':
        r, h = float(dims.get('radius')), float(dims.get('height'))
        mesh = trimesh.creation.cylinder(radius=r, height=h, sections=128)
        volume, method = float(np.pi * r * r * h), 'exact'
        inside = lambda p: (p[:, 0] ** 2 + p[:, 1] ** 2 <= r * r) & (np.abs(p[:, 2]) <= h / 2)
        d = {'radius': r, 'height': h}
    elif kind == 'sphere':
        r = float(dims.get('radius'))
        mesh = trimesh.creation.icosphere(subdivisions=5, radius=r)
        volume, method = float(4.0 / 3.0 * np.pi * r ** 3), 'exact'
        inside = lambda p: np.sum(p ** 2, axis=1) <= r * r
        d = {'radius': r}
    elif kind == 'model':
        phys = st.find('physical')
        mesh = load_mesh(data_root, phys.find('mesh'), phys.find('origin'))
        hull = mesh.convex_hull
        if mesh.is_watertight:
            volume, method = float(mesh.volume), 'mesh_watertight'
        else:
            # The shipped meshes are open surfaces; their convex hull is the closed solid
            # a sensor can resolve (drum, canister: cylinders with end details).
            volume, method = float(hull.volume), 'convex_hull_of_open_mesh'
        tri = Delaunay(hull.vertices)
        inside = lambda p: tri.find_simplex(p) >= 0
        d = {'mesh': phys.find('mesh').get('filename'), 'scale': float(phys.find('mesh').get('scale', '1.0')),
             'bounds_local': mesh.bounds.tolist()}
        t_origin = np.eye(4)   # already applied in load_mesh
    else:
        raise ValueError(f'unsupported static type {kind}')
    if kind != 'model':
        mesh.apply_transform(t_origin)
    inv = np.linalg.inv(t_origin)
    return mesh, volume, method, (lambda p: inside((inv[:3, :3] @ p.T).T + inv[:3, 3])), d


def main():
    data_root = sys.argv[1]
    out = sys.argv[2]
    os.makedirs(os.path.join(out, 'objects'), exist_ok=True)
    world = os.path.join(data_root, 'data/worlds/world_eval.scn')
    root = ET.parse(world).getroot()
    statics = root.findall('static')

    terrain_el = [s for s in statics if s.get('name') == 'infrastructure'][0]
    phys = terrain_el.find('physical')
    terrain = load_mesh(data_root, phys.find('mesh'), phys.find('origin'))
    wt = terrain_el.find('world_transform')
    terrain.apply_transform(homogeneous(vec(wt.get('xyz')), vec(wt.get('rpy'))))
    terrain.export(os.path.join(out, 'terrain_world_ned.ply'))
    tris = terrain.triangles

    xs, ys, hf = rasterize_top(tris, SURVEY_BOX['x'][0], SURVEY_BOX['x'][1],
                               SURVEY_BOX['y'][0], SURVEY_BOX['y'][1], HF_RES)
    np.savez_compressed(os.path.join(out, 'heightfield.npz'), x=xs, y=ys, z_ned=hf,
                        note='seabed/structure top surface depth (NED z, m); evaluation only')

    objects, meshes = [], [terrain]
    for st in statics:
        name = st.get('name')
        if not name.startswith('eval_'):
            continue
        mesh, volume, method, inside_local, dims = object_local(st, data_root)
        wt = st.find('world_transform')
        xyz, rpy = vec(wt.get('xyz')), vec(wt.get('rpy'))
        t_world = homogeneous(xyz, rpy)
        mesh_w = mesh.copy()
        mesh_w.apply_transform(t_world)
        mesh_w.export(os.path.join(out, 'objects', f'{name}.ply'))
        meshes.append(mesh_w)

        # volume above the seabed: sample the solid, keep points shallower than the seabed
        lo, hi = mesh.bounds
        g = [np.arange(lo[k] + SAMPLE / 2, hi[k], SAMPLE) for k in range(3)]
        p = np.stack(np.meshgrid(*g, indexing='ij'), -1).reshape(-1, 3)
        p = p[inside_local(p)]
        pw = (t_world[:3, :3] @ p.T).T + t_world[:3, 3]
        bx0, by0 = pw[:, 0].min() - 0.1, pw[:, 1].min() - 0.1
        bx1, by1 = pw[:, 0].max() + 0.1, pw[:, 1].max() + 0.1
        lx, ly, lz = rasterize_top(tris, bx0, bx1, by0, by1, SAMPLE)
        ii = np.clip(np.round((pw[:, 0] - bx0) / SAMPLE).astype(int), 0, len(lx) - 1)
        jj = np.clip(np.round((pw[:, 1] - by0) / SAMPLE).astype(int), 0, len(ly) - 1)
        seabed = lz[ii, jj]
        above = np.isnan(seabed) | (pw[:, 2] < seabed)
        sampled = len(p) * SAMPLE ** 3
        v_above = volume * above.mean() if len(p) else 0.0
        q = trimesh.transformations.quaternion_from_matrix(t_world)  # w x y z
        objects.append({
            'name': name,
            'shape': st.get('type'),
            'segmentation_class': int(st.find('segmentation').get('class')),
            'dimensions': dims,
            'position_world_ned': xyz,
            'rpy_world_ned': rpy,
            'quaternion_xyzw': [float(q[1]), float(q[2]), float(q[3]), float(q[0])],
            'volume_m3': round(volume, 5),
            'volume_method': method,
            'volume_above_seabed_m3': round(float(v_above), 5),
            'buried_fraction': round(float(1.0 - above.mean()), 4),
            'sampled_volume_check_m3': round(float(sampled), 5),
            'top_depth_ned_m': round(float(mesh_w.bounds[0, 2]), 3),
            'bottom_depth_ned_m': round(float(mesh_w.bounds[1, 2]), 3),
            'in_eval_area': bool(EVAL_AREA['x'][0] <= xyz[0] <= EVAL_AREA['x'][1]
                                 and EVAL_AREA['y'][0] <= xyz[1] <= EVAL_AREA['y'][1]),
            'mesh_world_ned': f'objects/{name}.ply',
        })
    trimesh.util.concatenate(meshes).export(os.path.join(out, 'scene_world_ned.ply'))
    json.dump({'frame': 'world_ned', 'source': os.path.relpath(world, data_root), 'objects': objects},
              open(os.path.join(out, 'objects.json'), 'w'), indent=1)
    json.dump({'frame': 'world_ned', 'eval_area': EVAL_AREA, 'survey_box': SURVEY_BOX,
               'note': 'evaluation area fixed before any result; 15 m x 15 m'},
              open(os.path.join(out, 'area.json'), 'w'), indent=1)
    for o in objects:
        print(f"{o['name']:24s} {o['shape']:8s} V {o['volume_m3']:.3f} m3 ({o['volume_method']}), "
              f"above seabed {o['volume_above_seabed_m3']:.3f}, buried {o['buried_fraction']:.3f}, "
              f"sampled {o['sampled_volume_check_m3']:.3f}")


if __name__ == '__main__':
    main()
