#!/usr/bin/env python3
"""Cross-check the ground-truth object poses against what the simulator rendered
(evaluation tooling only). Projects every object's surface vertices into the left
camera through the GT odometry pose + the camera mount from /tf_static, picks the
frame with the most objects in view, draws the projected outlines, and lists which
segmentation classes the FLS saw.

usage: verify_gt.py <bag dir> <ground-truth dir> <out png>
"""
import json
import os
import sys

import cv2
import numpy as np
import rosbag2_py
import trimesh
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
from scipy.spatial.transform import Rotation as Rot, Slerp

bag, gt_dir, out_png = sys.argv[1:4]


def reader(topics):
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=bag, storage_id='sqlite3'), rosbag2_py.ConverterOptions('', ''))
    r.set_filter(rosbag2_py.StorageFilter(topics=topics))
    return r, {t.name: t.type for t in r.get_all_topics_and_types()}


def stamp(m):
    return m.header.stamp.sec + m.header.stamp.nanosec * 1e-9


r, types = reader(['/bluerov2/odometry', '/tf_static', '/bluerov2/stereo/left/camera_info'])
od, tfs, info = [], {}, None
while r.has_next():
    tp, raw, _ = r.read_next()
    m = deserialize_message(raw, get_message(types[tp]))
    if tp == '/bluerov2/odometry':
        p = m.pose.pose
        od.append((stamp(m), [p.position.x, p.position.y, p.position.z],
                   [p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w]))
    elif tp == '/tf_static':
        for x in m.transforms:
            q, t = x.transform.rotation, x.transform.translation
            tfs[x.child_frame_id] = (np.array([t.x, t.y, t.z]), Rot.from_quat([q.x, q.y, q.z, q.w]))
    else:
        info = m
od.sort()
ts = np.array([o[0] for o in od])
keep = np.concatenate([[True], np.diff(ts) > 0])
ts = ts[keep]
pos = np.array([o[1] for o, k in zip(od, keep) if k])
sl = Slerp(ts, Rot.from_quat([o[2] for o, k in zip(od, keep) if k]))
# camera mount in the body (= odometry) frame
pb, rb = tfs['bluerov2/odometry']
pc, rc = tfs['bluerov2/camera_left']
cam_t, cam_r = rb.inv().apply(pc - pb), rb.inv() * rc
K = np.array(info.k).reshape(3, 3)

objs = json.load(open(os.path.join(gt_dir, 'objects.json')))['objects']
verts = {o['name']: trimesh.load(os.path.join(gt_dir, o['mesh_world_ned']), process=False).vertices for o in objs}


def project(t):
    p = np.array([np.interp(t, ts, pos[:, j]) for j in range(3)])
    rw = sl([t])[0]
    cw_r, cw_t = rw * cam_r, p + rw.apply(cam_t)
    res = {}
    for name, v in verts.items():
        pc_ = cw_r.inv().apply(v - cw_t)
        front = pc_[:, 2] > 0.3
        if front.sum() < len(pc_) * 0.5:
            continue
        uv = (K @ pc_[front].T).T
        uv = uv[:, :2] / uv[:, 2:3]
        inside = (uv[:, 0] >= 0) & (uv[:, 0] < info.width) & (uv[:, 1] >= 0) & (uv[:, 1] < info.height)
        if inside.mean() > 0.9:
            res[name] = (uv, float(np.median(pc_[front, 2])))
    return res


r, types = reader(['/bluerov2/stereo/left/image_color'])
best, n = None, 0
while r.has_next():
    _, raw, _ = r.read_next()
    n += 1
    if n % 20:
        continue
    m = deserialize_message(raw, get_message(types['/bluerov2/stereo/left/image_color']))
    vis = project(stamp(m))
    if best is None or len(vis) > len(best[1]):
        best = (m, vis)
m, vis = best
img = np.frombuffer(m.data, np.uint8).reshape(m.height, m.width, 3)[:, :, ::-1].copy()
for name, (uv, z) in vis.items():
    hull = cv2.convexHull(uv.astype(np.float32)).astype(np.int32)
    cv2.polylines(img, [hull], True, (0, 255, 255), 1)
    c = uv.mean(0).astype(int)
    cv2.putText(img, f"{name.replace('eval_', '')} {z:.1f}m", (int(c[0]) - 30, int(c[1])), cv2.FONT_HERSHEY_SIMPLEX, 0.35, (0, 255, 0), 1)
cv2.imwrite(out_png, img)
print('frame t', round(stamp(m) - ts[0], 1), 's, objects projected in view:', sorted(vis))

r, types = reader(['/bluerov2/fls/segmentation'])
classes, n = {}, 0
while r.has_next():
    _, raw, _ = r.read_next()
    n += 1
    if n % 25:
        continue
    s = deserialize_message(raw, get_message(types['/bluerov2/fls/segmentation']))
    a = np.frombuffer(s.data, np.uint16 if s.encoding in ('mono16', '16UC1') else np.uint8)
    for c, k in zip(*np.unique(a, return_counts=True)):
        classes[int(c)] = classes.get(int(c), 0) + int(k)
print('FLS segmentation encoding', s.encoding, 'classes seen (pixel counts, every 25th frame):', classes)
