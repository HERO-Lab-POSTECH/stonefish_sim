#!/usr/bin/env python3
"""Acceptance checks S2-S6 of tracks/sim-data.md on one recorded bag (evaluation only:
it reads the ground-truth odometry to measure the sensor noise actually applied).

All times are message header stamps (the recorder's receive time lags the 100 Hz
odometry by ~0.26 s). Noise is reported as a robust std (1.4826 * MAD) next to the std.

usage: check_bag.py <bag dir> [<png out dir>]
"""
import json
import os
import sys

import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
from scipy.spatial.transform import Rotation as Rot, Slerp

bag = sys.argv[1]
png_dir = sys.argv[2] if len(sys.argv) > 2 else None
FULL = ['/tf_static', '/bluerov2/stereo/left/camera_info', '/bluerov2/stereo/right/camera_info', '/bluerov2/imu',
        '/bluerov2/dvl', '/bluerov2/pressure', '/bluerov2/odometry', '/bluerov2/altitude']
IMG = ['/bluerov2/stereo/left/image_color', '/bluerov2/stereo/right/image_color', '/bluerov2/fls/image']
PICK = (150, 1500, 3000)


def open_reader(topics):
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=bag, storage_id='sqlite3'), rosbag2_py.ConverterOptions('', ''))
    r.set_filter(rosbag2_py.StorageFilter(topics=topics))   # the storage skips other topics (images)
    return r


reader = open_reader(FULL)
types = {t.name: t.type for t in reader.get_all_topics_and_types()}
data = {k: [] for k in FULL}
while reader.has_next():
    topic, raw, t = reader.read_next()
    m = deserialize_message(raw, get_message(types[topic]))
    st = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9 if hasattr(m, 'header') else t * 1e-9
    data[topic].append((st, m))
images = {}
if png_dir:
    for topic in IMG:
        r, n = open_reader([topic]), 0
        while r.has_next() and n < max(PICK):
            _, raw, _ = r.read_next()
            n += 1
            if n in PICK:
                images[(topic, n)] = deserialize_message(raw, get_message(types[topic]))


def robust(e):
    return np.round(1.4826 * np.median(np.abs(e - np.median(e, 0)), 0), 5).tolist()


import yaml
meta = yaml.safe_load(open(os.path.join(bag, 'metadata.yaml')))['rosbag2_bagfile_information']
dur = meta['duration']['nanoseconds'] * 1e-9
out = {'duration_s': round(dur, 1),
       'rates_hz': {t['topic_metadata']['name']: round(t['message_count'] / dur, 2)
                    for t in sorted(meta['topics_with_message_count'], key=lambda t: t['topic_metadata']['name'])}}

# tf_static: as published, and re-expressed in the body frame (= the odometry sensor
# frame, identity mount) -- base_link is Stonefish's multibody base (CG, principal axes)
tfs = {}
for _, m in data['/tf_static']:
    for tr in m.transforms:
        q, p = tr.transform.rotation, tr.transform.translation
        tfs[(tr.header.frame_id, tr.child_frame_id)] = (np.array([p.x, p.y, p.z]), Rot.from_quat([q.x, q.y, q.z, q.w]))
out['tf_static_xyz_rpy'] = {f'{a} -> {b}': np.round(np.r_[p, r.as_euler('xyz')], 4).tolist() for (a, b), (p, r) in tfs.items()}
body = tfs.get(('bluerov2/base_link', 'bluerov2/odometry'))
if body:
    pb, rb = body
    out['mount_in_body_xyz_rpy'] = {
        b: np.round(np.r_[rb.inv().apply(p - pb), (rb.inv() * r).as_euler('xyz')], 4).tolist()
        for (a, b), (p, r) in tfs.items() if a == 'bluerov2/base_link' and b != 'bluerov2/base_link_frd'}
    frd = tfs.get(('bluerov2/base_link', 'bluerov2/base_link_frd'))
    if frd:
        d = frd[1].inv() * rb
        out['base_link_frd_vs_body'] = {'offset_m': np.round(frd[1].inv().apply(pb - frd[0]), 4).tolist(),
                                        'rotvec_deg': np.round(d.as_rotvec(degrees=True), 3).tolist()}

for side in ('left', 'right'):
    msgs = data[f'/bluerov2/stereo/{side}/camera_info']
    if msgs:
        p = msgs[-1][1].p
        out[f'{side}_P'] = {'fx': round(p[0], 3), 'Tx': round(p[3], 4), 'first_msg_Tx': round(msgs[0][1].p[3], 4)}

gt = data['/bluerov2/odometry']
gt_t = np.array([t for t, _ in gt])
keep = np.concatenate([[True], np.diff(gt_t) > 0])
gt = [g for g, k in zip(gt, keep) if k]
gt_t = gt_t[keep]
gt_p = np.array([[m.pose.pose.position.x, m.pose.pose.position.y, m.pose.pose.position.z] for _, m in gt])
gt_r = Rot.from_quat([[m.pose.pose.orientation.x, m.pose.pose.orientation.y, m.pose.pose.orientation.z,
                       m.pose.pose.orientation.w] for _, m in gt])
gt_v = np.array([[m.twist.twist.linear.x, m.twist.twist.linear.y, m.twist.twist.linear.z] for _, m in gt])  # body frame
slerp = Slerp(gt_t, gt_r)
out['gt_path_length_m'] = round(float(np.sum(np.linalg.norm(np.diff(gt_p, axis=0), axis=1))), 1)
out['gt_depth_m'] = {'min': round(float(gt_p[:, 2].min()), 2), 'median': round(float(np.median(gt_p[:, 2])), 2),
                     'max': round(float(gt_p[:, 2].max()), 2)}


def inside(ts):
    return (ts > gt_t[0]) & (ts < gt_t[-1])


imu = data['/bluerov2/imu']
it = np.array([t for t, _ in imu])
k = inside(it)
iq = Rot.from_quat([[m.orientation.x, m.orientation.y, m.orientation.z, m.orientation.w] for _, m in imu])[k]
e = (slerp(it[k]).inv() * iq).as_rotvec(degrees=True)
out['imu_orientation_err_deg'] = {'std_xyz': np.round(e.std(0), 4).tolist(), 'robust_std_xyz': robust(e),
                                  'mean_xyz': np.round(e.mean(0), 4).tolist(),
                                  'yaw_mean_first_last_60s': [round(float(e[:1200, 2].mean()), 4),
                                                              round(float(e[-1200:, 2].mean()), 4)]}

dvl = data['/bluerov2/dvl']
dt_ = np.array([t for t, _ in dvl])
k = inside(dt_)
dv = np.array([[m.velocity.x, m.velocity.y, m.velocity.z] for _, m in dvl])[k]
mount = out.get('mount_in_body_xyz_rpy', {}).get('bluerov2/dvl')
r_mount = Rot.from_euler('xyz', mount[3:]) if mount else Rot.identity()
ref = np.stack([np.interp(dt_[k], gt_t, gt_v[:, j]) for j in range(3)], 1)
e = r_mount.apply(dv) - ref
speed = np.linalg.norm(ref, axis=1)
out['dvl'] = {'mount_used_rpy': mount[3:] if mount else None, 'err_std': np.round(e.std(0), 5).tolist(),
              'err_robust_std': robust(e), 'speed_median': round(float(np.median(speed)), 3),
              'expected_std_at_median_speed': round(float(np.hypot(0.0015, 0.002 * np.median(speed))), 5)}

pr = data['/bluerov2/pressure']
pt = np.array([t for t, _ in pr])
k = inside(pt)
pv = np.array([m.fluid_pressure for _, m in pr])[k]
z = np.interp(pt[k], gt_t, gt_p[:, 2])
A = np.stack([z, np.ones_like(z)], 1)
coef, *_ = np.linalg.lstsq(A, pv, rcond=None)
res = pv - A @ coef
out['pressure'] = {'residual_std_Pa': round(float(res.std()), 1), 'residual_robust_std_Pa': robust(res[:, None])[0],
                   'Pa_per_m': round(float(coef[0]), 1)}

alt = data['/bluerov2/altitude']
if alt:
    a = np.array([m.range for _, m in alt])
    out['altitude_m'] = {'median': round(float(np.median(a)), 2), 'p1': round(float(np.percentile(a, 1)), 2),
                         'p99': round(float(np.percentile(a, 99)), 2)}

print(json.dumps(out, indent=1, ensure_ascii=False))
if png_dir:
    import cv2
    for (topic, n), m in images.items():
        im = np.frombuffer(m.data, np.uint8).reshape(m.height, m.width, -1)
        if im.shape[2] == 3:
            im = im[:, :, ::-1]
        cv2.imwrite(os.path.join(png_dir, f"{topic.strip('/').replace('/', '_')}_{n}.png"), im)
