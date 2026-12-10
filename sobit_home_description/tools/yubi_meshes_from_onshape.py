#!/usr/bin/env python3
"""Meshes of the lab's YUBI gripper (Onshape assembly YUBI4SOBIT_HOME) for the URDF.

usage: yubi_meshes_from_onshape.py <parts dir> <out dir>
<out dir>: the gripper meshes go to yubi_description/meshes/lab, flange_sobit_home.STL to
  sobit_home_description/meshes/hand/yubi (move it there after the run).
<parts dir>: part STLs in mm + occurrences.json (path, file, 4x4 transform in m, hidden) of the assembly.
needs: trimesh, numpy

Frames (metres), as in yubi_description/urdf/yubi_hand.macro.xacro:
  root    <side>_hand_root: x along the fingers, z through the camera, 16 mm ahead of the finger pivots
  finger  <side>_{right,left}_finger_link: root axes, origin at the pivot (root y = -/+ 0.015)
  camera  <side>_hand_cam_link: root + 0.0426 m in z
Assembly frame (mm): fingers along -y, pivots parallel to z at x = -/+15, y = -39; finger mid plane
z = 16.3 (top of the 20 mm attachments at 28.8 = finger mesh top 12.5 mm); wrist axis along y at z = 17.72.
"""
import json
import os
import sys

import numpy as np
import trimesh

parts, out = sys.argv[1:3]
ROOT_MM = np.array([0.0, -55.0, 16.3])
A = np.array([[0.0, -1.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, 1.0]])   # assembly -> root axes
CAM_Z, PIVOT_X, PIVOT_Y = 0.0426, -0.016, 0.015
SLAB = 0.007                         # [m] slab length along the finger
BODY = ('UPPER PLATE', 'CASE', 'ﾎﾞﾃﾞｨｰ.2', 'BRACKET_CAMERA', 'ﾊﾟｰﾂ ﾎﾞﾃﾞｨｰ <2>')
SERVO = ('XM,H-430',)
CAMERA = ('Assembly 1',)
FLANGE = ('flange_sobit_home',)
FINGER = {'pad': ('FINGER_PAD',), 'metal': ('ATTACHMENT_METAL', 'GEAKB'), 'black': ('FLAP',)}


def to_root(mesh):
    mesh.vertices = (mesh.vertices - ROOT_MM) @ A.T / 1000.0
    return mesh


def side_of(mesh):
    """Finger a moving part belongs to: right finger at root y < 0."""
    return 'right' if mesh.centroid[1] < 0 else 'left'


groups = {}
for o in json.load(open(os.path.join(parts, 'occurrences.json'))):
    if o['hidden']:
        continue
    path = ' / '.join(o['path'])
    m = trimesh.load(os.path.join(parts, o['file']))
    T = np.array(o['transform']).reshape(4, 4).copy()
    T[:3, 3] *= 1000.0
    m.apply_transform(T)
    to_root(m)
    key = None
    for kind, names in FINGER.items():
        if any(n in path for n in names):
            key = 'finger_{}_{}'.format(side_of(m), kind)
    if key is None:
        key = ('flange' if any(n in path for n in FLANGE) else 'camera' if any(n in path for n in CAMERA)
               else 'servo' if any(n in path for n in SERVO) else 'body' if any(n in path for n in BODY) else 'metal')
    groups.setdefault(key, []).append(m)
    print('{:<70} -> {}'.format(path[-70:], key))


def save(name, meshes, shift=(0.0, 0.0, 0.0)):
    m = trimesh.util.concatenate([x.copy() for x in meshes])
    m.vertices -= np.array(shift)
    m.export(os.path.join(out, name))
    print('{}: {} triangles, bounds {}'.format(name, len(m.faces), m.bounds.round(4).tolist()))
    return m


save('gripper_body.STL', groups['body'])
save('gripper_servo.STL', groups['servo'])
save('gripper_metal.STL', groups['metal'])
save('camera_elp.STL', groups['camera'], (0.0, 0.0, CAM_Z))
# Connector: kept in the root frame; the URDF places it with the inverse of the mount transform
save('flange_sobit_home.STL', groups['flange'])
for hand in ('left', 'right'):
    for side, sign in (('right', -1.0), ('left', 1.0)):
        pivot = (PIVOT_X, sign * PIVOT_Y, 0.0)
        stem = 'hand_{}_{}_finger_link'.format(hand, side)
        save(stem + '.STL', groups['finger_{}_pad'.format(side)], pivot)
        save(stem + '_metal.STL', groups['finger_{}_metal'.format(side)], pivot)
        save(stem + '_black.STL', groups['finger_{}_black'.format(side)], pivot)
        # Collision: convex parts only. A part whose hull is much larger than itself (pad: scooped grip
        # surface; attachment: arm behind the pad) is cut into slabs along the finger, hull per slab.
        parts = []
        for k in ('pad', 'metal', 'black'):
            for body in groups['finger_{}_{}'.format(side, k)]:
                if body.convex_hull.volume < 1.3 * body.volume:
                    parts.append(body.convex_hull)
                    continue
                x0, x1 = body.bounds[0][0], body.bounds[1][0]
                edges = np.linspace(x0, x1, int(np.ceil((x1 - x0) / SLAB)) + 1)
                for a, b in zip(edges[:-1], edges[1:]):
                    slab = body.slice_plane([a, 0, 0], [1, 0, 0]).slice_plane([b, 0, 0], [-1, 0, 0])
                    if len(slab.vertices) >= 4:
                        parts.append(trimesh.convex.convex_hull(slab.vertices))
        for i, part in enumerate(parts):
            save('{}_col_{}.STL'.format(stem, i), [part], pivot)
        save(stem + '_col.STL', parts, pivot)
print('finger collision parts:', len(parts))

# Optical axis = normal of the camera board (the thinnest body with the largest face), pointing to the fingers
board = max(groups['camera'], key=lambda x: x.area)
axis = np.linalg.svd(board.vertices - board.vertices.mean(0))[2][2]
axis = axis if axis[0] > 0 else -axis
cam = trimesh.util.concatenate(groups['camera'])
front = (cam.vertices @ axis).max()
on_axis = board.vertices.mean(0)
centre = on_axis + axis * (front - on_axis @ axis)
print('camera axis in root', axis.round(4), 'pitch down deg', round(float(np.degrees(np.arctan2(-axis[2], axis[0]))), 2))
print('lens front on the board axis, in root', centre.round(4), 'in cam link', (centre - [0, 0, CAM_Z]).round(4))
wrist = ((np.array([0.0, -0.7, 17.72]) - ROOT_MM) @ A.T / 1000.0)
print('wrist link origin (horn face, on the roll axis) in root', wrist.round(4))
pads = trimesh.util.concatenate(groups['finger_right_pad'] + groups['finger_left_pad'])
print('pads in root: x {:.4f} .. {:.4f}, inner faces y {:.4f} / {:.4f}'.format(
    pads.bounds[0][0], pads.bounds[1][0], groups['finger_right_pad'][0].bounds[1][1], groups['finger_left_pad'][0].bounds[0][1]))
