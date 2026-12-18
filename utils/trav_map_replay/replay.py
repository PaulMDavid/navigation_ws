#!/usr/bin/env python3
"""Plays recorded disparity + poses to the trav_map node and scores the grid on the driven path (README.md)."""
import array
import json
import math
import os
import sys
import time

import cv2
import numpy as np
import rclpy
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import String

sys.path.insert(0, '/ws/utils/trav_nav_sim')
sys.path.insert(0, '/ws/src/app_teleop')
import nav_relay_core as core  # noqa: E402

t0, t1 = float(sys.argv[1]), float(sys.argv[2])
F, CX, CY, B = 540.1238 / 2, (482.619 + .5) / 2 - .5, (288.084 + .5) / 2 - .5, 0.11978   # as trav_map_offline
R_RC = np.array([[0, 0, 1.], [-1, 0, 0], [0, -1, 0]])       # rig <- left camera
T_RC = np.array([-0.01, 0.0599, 0.0])
NEAR, FAR, HALF = 1.2, 3.0, 0.42


def rot(q):
    x, y, z, w = q / np.linalg.norm(q)
    return np.array([[1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)], [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
                     [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]])


def quat(r):
    w = math.sqrt(max(0, 1 + np.trace(r))) / 2
    if w > 1e-3:
        return np.array([(r[2, 1]-r[1, 2]) / (4*w), (r[0, 2]-r[2, 0]) / (4*w), (r[1, 0]-r[0, 1]) / (4*w), w])
    v = np.linalg.eigh((r + r.T) / 2)[1][:, -1]
    return np.array([*v, 0.0])


rows = [l.split(',') for l in open('/poses.csv').read().split('\n')[1:] if l]
ok = [r for r in rows if r[1] == '1']
g = [rot(np.array(r[5:9], float)) @ np.array(r[11:14], float) for r in ok if len(r) > 13 and r[11]][:200]
g = np.mean(g, 0); g /= np.linalg.norm(g)
v, c = np.cross(g, [0, 0, -1.]), -g[2]
K = np.array([[0, -v[2], v[1]], [v[2], 0, -v[0]], [-v[1], v[0], 0]])
LV = np.eye(3) + K + K @ K / (1 + c)                          # level <- cuVSLAM world, from gravity
pose = {}
for r in ok:
    R, p = rot(np.array(r[5:9], float)), np.array(r[2:5], float)
    pose[r[0]] = (LV @ R @ R_RC, LV @ (p + R @ T_RC))
stamps = open('/disp/frames.txt').read().split()
first = int(stamps[0])
stamps = [s for s in stamps if t0 <= (int(s) - first) * 1e-9 < t1 and s in pose]
xy = np.array([pose[s][1][:2] for s in stamps])
cum = np.concatenate([[0], np.cumsum(np.hypot(*np.diff(xy, axis=0).T))])

rclpy.init()
n = Node('replay')
latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
pd = n.create_publisher(Image, '/zed2i/zed_node/depth/depth_registered', 5)
pi = n.create_publisher(CameraInfo, '/zed2i/zed_node/depth/camera_info', 5)
po = n.create_publisher(Odometry, '/cuvslam/camera_odometry', 10)
grids, status = [], []
n.create_subscription(OccupancyGrid, '/trav_map/grid', grids.append, latched)
n.create_subscription(String, '/trav_map/status', lambda m: status.append(json.loads(m.data)), 10)
end = time.monotonic() + 2
while time.monotonic() < end:
    rclpy.spin_once(n, timeout_sec=0.05)

off_bad, off_known = {-2.: 0, -1.: 0, 1.: 0, 2.: 0}, {-2.: 0, -1.: 0, 1.: 0, 2.: 0}   # control: corridor moved sideways
total = 0
scored, cells, bad, by = 0, 0, 0, {50: 0, 75: 0, 100: 0}
hit, hits, last = 0, [], None
w0 = time.monotonic()
for i, s in enumerate(stamps):
    t = (int(s) - int(stamps[0])) * 1e-9
    d = cv2.imread(f'/disp/disp/{s}.png', cv2.IMREAD_UNCHANGED).astype(np.float32) / 16
    z = np.where(d > 0, F * B / np.maximum(d, 1e-3), np.nan).astype(np.float32)
    while time.monotonic() - w0 < t:
        rclpy.spin_once(n, timeout_sec=0.005)
    od = Odometry()
    od.header.frame_id = 'odom'
    od.header.stamp.sec, od.header.stamp.nanosec = divmod(int(s), 1_000_000_000)
    R, p = pose[s]
    od.pose.pose.position.x, od.pose.pose.position.y, od.pose.pose.position.z = map(float, p)
    q = od.pose.pose.orientation
    q.x, q.y, q.z, q.w = map(float, quat(R))
    po.publish(od)
    m = Image(height=z.shape[0], width=z.shape[1], encoding='32FC1', step=z.shape[1] * 4)
    m.header = od.header
    m.data = array.array('B', z.tobytes())
    k = CameraInfo(width=z.shape[1], height=z.shape[0])
    k.k = [F, 0., CX, 0., F, CY, 0., 0., 1.]
    pi.publish(k); pd.publish(m)
    rclpy.spin_once(n, timeout_sec=0.0)
    if not grids or t < 3:
        continue
    gr, grids[:] = grids[-1], []
    last = gr
    j = np.where((cum > cum[i] + NEAR) & (cum < cum[i] + FAR))[0]
    if len(j) < 3 or cum[j[-1]] < cum[i] + FAR - 0.5:
        continue
    a = np.array(gr.data, np.int16).reshape(gr.info.height, gr.info.width)
    o, res = gr.info.origin.position, gr.info.resolution
    seen = set()
    for a0, b0 in zip(xy[j[:-1]], xy[j[1:]]):
        l = np.hypot(*(b0 - a0))
        if l < 1e-3:
            continue
        nrm = np.array([-(b0 - a0)[1], (b0 - a0)[0]]) / l
        for f in np.arange(0, 1, min(1, 0.04 / l)):
            for e in np.arange(-HALF, HALF + .01, 0.04):
                q2 = a0 + f * (b0 - a0) + e * nrm
                seen.add((int((q2[1] - o.y) / res), int((q2[0] - o.x) / res)))
                if abs(e) < 0.2:
                    for side in off_bad:
                        q3 = q2 + side * nrm
                        c3 = a[int((q3[1] - o.y) / res), int((q3[0] - o.x) / res)]
                        off_known[side] += c3 >= 0
                        off_bad[side] += c3 >= 50
    vals = np.array([a[r, c] for r, c in seen])
    known = vals >= 0
    if known.sum() < 100:
        continue
    scored += 1
    total += len(vals)
    cells += int(known.sum())
    b = int((vals >= 50).sum())
    bad += b
    for key in by:
        by[key] += int((vals == key).sum())
    if b:
        hit += 1
        hits.append(round(t0 + t, 1))

hz = np.median([x['map_hz'] for x in status[3:]])
resets, ms = status[-1]['resets'], np.max([x['ms_max'] for x in status[3:]])
print(f'window {120+t0:.0f}-{120+t1:.0f} s: {cum[-1]:.1f} m driven, map {hz:.1f} Hz, worst frame {ms:.1f} ms, resets {resets}, '
      f'{scored} grids scored')
img, *_ = core.colour_grid(last.data, last.info.width, last.info.height, 1000)
cv2.imwrite(f'{os.environ["OUT"]}/replay_{120+t0:.0f}.png', cv2.resize(img[:, :, ::-1], None, fx=4, fy=4, interpolation=cv2.INTER_NEAREST))
if hz < 6 or resets or cum[-1] < 10 or scored < 50:
    print('INVALID: no conclusion')
    sys.exit(2)
print(f'driven corridor: {100*bad/cells:.2f} % of known cells block (slope {100*by[50]/cells:.2f}, moving {100*by[75]/cells:.2f}, '
      f'step {100*by[100]/cells:.2f}); grids with a blocked cell in it: {100*hit/scored:.0f} %')
print(f'  known share of the corridor {100*cells/total:.0f} %; control, blocked share with the corridor moved left(+)/right(-):',
      {k: f'{100*off_bad[k]/max(1, off_known[k]):.1f} %' for k in off_bad})
print('  at s (into the recording):', [round(h + 120, 1) for h in hits[::max(1, len(hits) // 12)]])
