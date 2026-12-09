#!/usr/bin/env python3
"""Meshes and frames of the official YUBI gripper (AIRoA yubi-real2sim MJCF) for the URDF.

usage: yubi_official_meshes_from_mjcf.py <assets dir> <out dir>
<assets dir>: yubi-real2sim robosuite_env/assets (yubi_right.xml, yubi_left.xml and their mesh dirs).
<out dir>: meshes/hand/yubi_official of sobit_home_description; writes <side>/*.STL and frames.yaml.
needs: mujoco, trimesh, numpy, scipy, fast_simplification (the yubi-real2sim venv has them all)

Frames (metres), as in urdf/hand/yubi_official.urdf.xacro:
  root    <side>_hand_root: at the MJCF body hand_root, x along the fingers (MJCF gripper +z), y toward
          finger_left (gripper +x), z toward the camera (gripper +y); the MJCF hand_root's own axes differ
  finger  <side>_{right,left}_finger_link: root axes, origin at the MJCF finger pivot, finger pose at q = 0
  camera  <side>_hand_cam_link: root axes, origin at the MJCF wrist camera; the optical centre (camera_xyz)
          sits CAM_SETBACK behind it and the wrist-excluded part is not drawn, as real2sim renders the wrist
The FR3 mount parts of body right_gripper are left out: on SOBIT HOME the gripper sits on flange_sobit_home.
Masses: as MuJoCo compiles the MJCF (explicit inertials, density 1000 for the body meshes); the camera link
takes the inertia of its own parts out of body yubi_geom.
"""
import os
import re
import sys
from xml.etree import ElementTree

import mujoco
import numpy as np
import trimesh
import yaml
from scipy.spatial import ConvexHull

assets, out = sys.argv[1:3]
R_GF = np.array([[0.0, 1.0, 0.0], [0.0, 0.0, 1.0], [1.0, 0.0, 0.0]])   # root axes in the gripper frame
CAM_Z_MIN = 0.016          # [m] parts wholly above this root z (bracket, module, its screws) form the camera
VISUAL_FACES = 30000       # target visual faces per gripper (gives ~75k: parts stop early); both under 10 MB
MIN_PART_FACES = 120       # floor per source part, so screws and inserts keep their shape
HULL_VERTS = 128           # per convex part, under PhysX's 255 vertex / polygon cap
# yubi-real2sim wrist render contract (robosuite_env/rendering): camera_backward_m and the geoms hidden from
# the wrist cameras (the module housing, in front of the set-back camera); fixes finger layout in the image
CAM_SETBACK = 0.010
WRIST_HIDDEN = ('geometry42',)
HULLS = {'hand_root': 16, 'hand_cam': 4, 'right_finger': 10, 'left_finger': 10}
FINGERS = {'right_finger': 'finger_right', 'left_finger': 'finger_left'}
COLOURS = {(0.0, 0.0, 0.0): 'black', (0.769, 0.702, 0.82): 'lilac', (1.0, 1.0, 1.0): 'white',
           (0.824, 0.824, 1.0): 'blue', (0.98, 0.745, 0.278): 'orange', (1.0, 1.0, 0.0): 'yellow',
           (0.502, 0.0, 0.0): 'red'}


def colour_name(rgba):
    key = tuple(round(float(c), 3) for c in rgba[:3])
    return COLOURS.get(key, 'c_' + '_'.join(f'{int(round(c * 255)):02x}' for c in key))


def world_mesh(m, d, g):
    """Geom g as MuJoCo places it (compiled vertices are recentred; geom_xpos/xmat undo that)."""
    mid = m.geom_dataid[g]
    v = m.mesh_vert[m.mesh_vertadr[mid]:m.mesh_vertadr[mid] + m.mesh_vertnum[mid]]
    f = m.mesh_face[m.mesh_faceadr[mid]:m.mesh_faceadr[mid] + m.mesh_facenum[mid]]
    return trimesh.Trimesh(d.geom_xpos[g] + v @ d.geom_xmat[g].reshape(3, 3).T, f, process=False)


def decimate(mesh, ratio):
    mesh = mesh.copy()
    mesh.merge_vertices()
    target = max(MIN_PART_FACES, int(len(mesh.faces) * ratio))
    # aggression 2 keeps every part's bounds within 0.5 mm (default 7: thin plates lost 6 mm); 0 barely reduces
    return mesh.simplify_quadric_decimation(face_count=target, aggression=2) if target < len(mesh.faces) else mesh


def reduce_hull(hull):
    """Hull of HULL_VERTS farthest-point samples: stays inside the hull; returns it and the worst cut [m]."""
    v = hull.vertices
    if len(v) <= HULL_VERTS:
        return hull, 0.0
    pick = [int(np.argmax(np.linalg.norm(v - v.mean(0), axis=1)))]
    dist = np.linalg.norm(v - v[pick[0]], axis=1)
    while len(pick) < HULL_VERTS:
        pick.append(int(np.argmax(dist)))
        dist = np.minimum(dist, np.linalg.norm(v - v[pick[-1]], axis=1))
    small = trimesh.convex.convex_hull(v[pick])
    planes = ConvexHull(small.vertices).equations
    return small, float(max(0.0, (v @ planes[:, :3].T + planes[:, 3]).max(axis=1).max()))


def merge_hulls(hulls, n):
    """Greedy merge of convex parts to n: each step joins the pair whose hull adds the least volume."""
    hulls = [h.convex_hull for h in hulls]
    cost = {}

    def pair_cost(a, b):
        return trimesh.convex.convex_hull(np.vstack([a.vertices, b.vertices])).volume - a.volume - b.volume

    for i in range(len(hulls)):
        for j in range(i + 1, len(hulls)):
            cost[(id(hulls[i]), id(hulls[j]))] = pair_cost(hulls[i], hulls[j])
    while len(hulls) > n:
        best = None
        for i in range(len(hulls)):
            for j in range(i + 1, len(hulls)):
                c = cost[(id(hulls[i]), id(hulls[j]))]
                if best is None or c < best[0]:
                    best = (c, i, j)
        _, i, j = best
        merged = trimesh.convex.convex_hull(np.vstack([hulls[i].vertices, hulls[j].vertices]))
        hulls = [h for k, h in enumerate(hulls) if k not in (i, j)] + [merged]
        for h in hulls[:-1]:
            cost[(id(h), id(merged))] = pair_cost(h, merged)
    return hulls


def body_inertia(m, d, b):
    """Body b's compiled inertia as (mass, first moment, 3x3 tensor about the world origin), so parts add."""
    R, com, mass = d.ximat[b].reshape(3, 3), d.xipos[b].copy(), m.body_mass[b]
    I_c = R @ np.diag(m.body_inertia[b]) @ R.T
    return mass, mass * com, I_c + mass * (com @ com * np.eye(3) - np.outer(com, com))


def to_link(total, origin, R_wl):
    """(mass, first moment, tensor about world origin) -> URDF inertial in a link frame."""
    mass, mom, I_o = total
    com = mom / mass
    I_c = I_o - mass * (com @ com * np.eye(3) - np.outer(com, com))
    I_l = R_wl.T @ I_c @ R_wl
    return {'mass': float(round(mass, 6)), 'com': [float(round(x, 6)) for x in R_wl.T @ (com - origin)],
            'inertia': [float(f'{x:.4g}') for x in (I_l[0, 0], I_l[0, 1], I_l[0, 2], I_l[1, 1], I_l[1, 2], I_l[2, 2])]}


def add(a, b, sign=1.0):
    return a[0] + sign * b[0], a[1] + sign * b[1], a[2] + sign * b[2]


def camera_parts(m, d, to_root):
    parts = set()
    body = m.body('yubi_geom').id
    for g in range(m.ngeom):
        if m.geom_bodyid[g] == body and m.geom_group[g] == 1:
            if to_root(world_mesh(m, d, g).vertices)[:, 2].min() > CAM_Z_MIN:
                parts.add(re.search(r'(geometry\d+)', mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_GEOM, g)).group(1))
    return parts


def gripper(side):
    xml = os.path.join(assets, f'yubi_{side}.xml')
    m = mujoco.MjModel.from_xml_path(xml)
    d = mujoco.MjData(m)
    mujoco.mj_forward(m, d)
    hr, grip = m.body('hand_root').id, m.body('right_gripper').id
    R_wr = d.xmat[grip].reshape(3, 3) @ R_GF
    p_r = d.xpos[hr].copy()

    def to_root(v):
        return (v - p_r) @ R_wr

    cam_parts = camera_parts(m, d, to_root)
    cam = m.cam('wrist').id
    p_cam = to_root(d.cam_xpos[cam])
    # ROS camera_link: x along the view (MuJoCo -z), z up in the image (MuJoCo +y)
    R_cam = R_wr.T @ d.cam_xmat[cam].reshape(3, 3)
    R_link = np.column_stack([-R_cam[:, 2], np.cross(R_cam[:, 1], -R_cam[:, 2]), R_cam[:, 1]])
    rpy = [float(np.arctan2(R_link[2, 1], R_link[2, 2])), float(-np.arcsin(R_link[2, 0])),
           float(np.arctan2(R_link[1, 0], R_link[0, 0]))]
    links = {'hand_root': {'origin': np.zeros(3)}, 'hand_cam': {'origin': p_cam}}
    for link, body in FINGERS.items():
        j = m.body_jntadr[m.body(body).id]
        links[link] = {'origin': to_root(d.xanchor[j]), 'body': body,
                       'axis': d.xaxis[j] @ R_wr, 'range': m.jnt_range[j].tolist()}

    def link_of(g):
        body = mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_BODY, m.geom_bodyid[g])
        if body in FINGERS.values():
            return next(k for k, v in FINGERS.items() if v == body)
        if body != 'yubi_geom':
            return None
        gid = re.search(r'(geometry\d+)', mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_GEOM, g)).group(1)
        return 'hand_cam' if gid in cam_parts else 'hand_root'

    manifest = yaml.safe_load(open(os.path.join(assets, f'yubi_{side}', 'manifest.json')))
    rubber = {p['gid'] for p in manifest['parts'] if p.get('is_rubber')}
    mesh_part = {e.get('name'): os.path.splitext(os.path.basename(e.get('file')))[0]
                 for e in ElementTree.parse(xml).getroot().iter('mesh')}
    visuals, collisions, pads, hidden_faces = {}, {}, {}, 0
    for g in range(m.ngeom):
        link = link_of(g)
        if link is None or m.geom_type[g] != mujoco.mjtGeom.mjGEOM_MESH:
            continue
        mesh = world_mesh(m, d, g)
        mesh.vertices = to_root(mesh.vertices) - links[link]['origin']
        if m.geom_group[g] == 1 and mesh_part[mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_MESH, m.geom_dataid[g])] in rubber:
            pads.setdefault(link, []).append(mesh.vertices)
        gname = mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_GEOM, g) or ''
        if m.geom_group[g] == 1 and any(gname == f'{h}_visual' for h in WRIST_HIDDEN):
            hidden_faces += len(mesh.faces)        # still counted, so the other parts decimate as before
        elif m.geom_group[g] == 1:
            visuals.setdefault(link, {}).setdefault(colour_name(m.geom_rgba[g]), []).append(mesh)
        else:
            collisions.setdefault(link, []).append(mesh)

    total = hidden_faces + sum(len(mm.faces) for ms in visuals.values() for mm_list in ms.values() for mm in mm_list)
    ratio = min(1.0, VISUAL_FACES / total)
    os.makedirs(os.path.join(out, side), exist_ok=True)
    info, worst, hull_err = {}, 0.0, 0.0
    for link in links:
        entry = info.setdefault(link, {})
        entry['visuals'] = []
        for colour, meshes in sorted(visuals.get(link, {}).items()):
            # Per part: decimating the joined parts at once collapses whole small parts (pad, screws)
            parts = [decimate(mm, ratio) for mm in meshes]
            worst = max(worst, max(np.abs(np.r_[a.bounds[0] - b.bounds[0], a.bounds[1] - b.bounds[1]]).max()
                                   for a, b in zip(parts, meshes)))
            mesh = trimesh.util.concatenate(parts)
            mesh.export(os.path.join(out, side, f'{link}_{colour}.STL'))
            entry['visuals'].append(colour)
        hulls = merge_hulls(collisions.get(link, []), HULLS[link])
        for i, h in enumerate(hulls):
            h, err = reduce_hull(h)
            hull_err = max(hull_err, err)
            h.export(os.path.join(out, side, f'{link}_col_{i}.STL'))
        entry['collisions'] = len(hulls)
        entry['xyz'] = [float(round(x, 6)) for x in links[link]['origin']]

    # Inertia: palm = right_gripper's explicit inertial + yubi_geom without the camera parts
    spec = mujoco.MjSpec.from_file(xml)
    for geom in list(spec.body('yubi_geom').geoms):
        gid = re.search(r'(geometry\d+)', geom.name)
        if geom.group != 1 or gid is None or gid.group(1) not in cam_parts:
            spec.delete(geom)
    mc = spec.compile()
    dc = mujoco.MjData(mc)
    mujoco.mj_forward(mc, dc)
    cam_inertia = body_inertia(mc, dc, mc.body('yubi_geom').id)
    palm = add(add(body_inertia(m, d, grip), body_inertia(m, d, m.body('yubi_geom').id)), cam_inertia, -1.0)
    for link, part in (('hand_root', palm), ('hand_cam', cam_inertia)):
        info[link]['inertial'] = to_link(part, p_r + R_wr @ links[link]['origin'], R_wr)
    for link, body in FINGERS.items():
        info[link]['inertial'] = to_link(body_inertia(m, d, m.body(body).id),
                                         p_r + R_wr @ links[link]['origin'], R_wr)
        info[link]['axis'] = [float(round(x, 6)) + 0.0 for x in links[link]['axis']]
        info[link]['range'] = [float(x) for x in links[link]['range']]
        # Tip: far end of the rubber pad, on its grip face, in the finger mid plane
        pad = np.vstack(pads[link])
        inner = pad[:, 1].min() if link == 'left_finger' else pad[:, 1].max()
        info[link]['tip'] = [float(round(pad[:, 0].max(), 5)), float(round(inner, 5)), 0.0]
    info['hand_cam']['camera_rpy'] = [float(round(x, 6)) + 0.0 for x in rpy]
    info['hand_cam']['camera_xyz'] = [float(round(x, 6)) + 0.0 for x in -CAM_SETBACK * R_link[:, 0]]
    info['eef'] = [float(round(x, 6)) for x in to_root(d.xpos[m.body('eef').id])]
    info['camera_parts'] = sorted(cam_parts, key=lambda s: int(s[8:]))
    print(side, 'visual faces', total, '->', sum(len(trimesh.load(os.path.join(out, side, f'{k}_{c}.STL')).faces)
                                                 for k in info if k in links for c in info[k]['visuals']),
          f'(worst part bbox change {worst * 1e3:.2f} mm, hull vertex drop {hull_err * 1e3:.2f} mm)', 'camera parts', info['camera_parts'])
    return info


frames = {'source': 'AIRoA yubi-real2sim robosuite_env/assets/yubi_{right,left}.xml (see README.md)',
          'materials': {v: list(k) + [1.0] for k, v in COLOURS.items()}}
for side in ('right', 'left'):
    frames[side] = gripper(side)
with open(os.path.join(out, 'frames.yaml'), 'w') as f:
    f.write('# Written by tools/yubi_official_meshes_from_mjcf.py; frames in metres / rad, see its docstring.\n')
    yaml.safe_dump(frames, f, sort_keys=False, default_flow_style=None, width=110)
