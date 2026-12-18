#!/usr/bin/env python3
"""Watch /trav_map on the live sensors (README.md). Subscribes only. live.py <out folder> [seconds]"""
import json
import sys
import time

import cv2
import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data as SENSOR
from sensor_msgs.msg import CompressedImage, Image
from std_msgs.msg import Bool, String

sys.path.insert(0, '/workspace/app_teleop')
from nav_relay_core import TRAV  # noqa: E402

out, secs = sys.argv[1], float(sys.argv[2]) if len(sys.argv) > 2 else 60.0
rclpy.init()
n = rclpy.create_node('trav_map_live')
depth_n, poses, base, grids, oks, stats, moves, rgb, finite = [0], [], [], [], [], [], [], [], []


def stamp(h):
    return h.stamp.sec + h.stamp.nanosec * 1e-9


def on_depth(m):
    depth_n[0] += 1
    if depth_n[0] % 30 == 1:
        d = np.frombuffer(m.data, np.float32).reshape(m.height, m.step // 4)[:, :m.width]
        finite.append(float((np.isfinite(d) & (d > 0)).mean()))
        np.save(f'{out}/depth.npy', d)


def on_pose(m, to):
    p, q = m.pose.pose.position, m.pose.pose.orientation
    to.append((p.x, p.y, p.z, q.x, q.y, q.z, q.w))


def on_grid(m):
    g = np.array(m.data, np.int16).reshape(m.info.height, m.info.width)
    grids.append((time.time() - stamp(m.header), g, m.info.origin.position.x, m.info.origin.position.y, m.info.resolution))


latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
n.create_subscription(Image, '/zed2i/zed_node/depth/depth_registered', on_depth, SENSOR)
n.create_subscription(Odometry, '/cuvslam/camera_odometry', lambda m: on_pose(m, poses), SENSOR)
n.create_subscription(Odometry, '/cuvslam/odometry', lambda m: on_pose(m, base), SENSOR)
n.create_subscription(OccupancyGrid, '/trav_map/grid', on_grid, latched)
n.create_subscription(Bool, '/trav_map/ok', lambda m: oks.append(m.data), 10)
n.create_subscription(String, '/trav_map/status', lambda m: stats.append(json.loads(m.data)), 10)
n.create_subscription(Twist, '/cmd_vel', lambda m: moves.append(
    any(abs(v) > 0 for v in (m.linear.x, m.linear.y, m.angular.x, m.angular.y, m.angular.z))), 10)


def spin(s, until=lambda: False):
    end = time.time() + s
    while time.time() < end and not until():
        rclpy.spin_once(n, timeout_sec=0.05)


spin(3.0)                                # discovery
for x in (poses, base, grids, oks, stats, moves, finite):
    x.clear()
depth_n[0] = 0
t0 = time.time()
spin(secs)
dt = time.time() - t0

P = np.array(poses) if poses else np.zeros((1, 7))
shift = float(np.linalg.norm(P[:, :3] - P[0, :3], axis=1).max())
turn = float(np.degrees(2 * np.arccos(np.clip(np.abs(P[:, 3:] @ P[0, 3:]), 0, 1))).max())
checks = {
    'depth >= 10 Hz': depth_n[0] / dt >= 10, 'pose >= 10 Hz': len(poses) / dt >= 10,
    'camera still (5 cm, 2 deg)': bool(poses) and shift < 0.05 and turn < 2,
    'finite depth >= 60 %': bool(finite) and np.median(finite) >= 0.6,
    'status >= 0.5 Hz': len(stats) / dt >= 0.5, '/cmd_vel never non-zero': not any(moves),
    'grids arrived': len(grids) > 5 and bool(base),
}
print(f'window {dt:.0f} s; depth {depth_n[0] / dt:.1f} Hz, pose {len(poses) / dt:.1f} Hz, finite depth '
      f'{100 * np.median(finite) if finite else 0:.0f} %, camera moved {100 * shift:.1f} cm {turn:.2f} deg, '
      f'/cmd_vel {len(moves)} messages')

if grids:                                # pictures also for an invalid run
    lat, g, ox, oy, res = grids[-1]
    img = np.zeros((*g.shape, 3), np.uint8)
    for v, _, c in TRAV:
        img[g == v] = c
    b = base[-1] if base else (0, 0, 0, 0, 0, 0, 1)
    yaw = np.arctan2(2 * (b[6] * b[5] + b[3] * b[4]), 1 - 2 * (b[4] ** 2 + b[5] ** 2))
    c, r = (b[0] - ox) / res, (b[1] - oy) / res
    k = int(5 / res)
    S = 8
    c0, r0 = int(c) - k, int(r) - k
    M = np.float32([[S, 0, -c0 * S], [0, S, -r0 * S]])
    big = cv2.warpAffine(img, M, (2 * k * S, 2 * k * S), flags=cv2.INTER_NEAREST, borderValue=(38, 38, 42))
    px = lambda x, y: (int((c + (x * np.cos(yaw) - y * np.sin(yaw)) / res - c0) * S),
                       int((r + (x * np.sin(yaw) + y * np.cos(yaw)) / res - r0) * S))
    cv2.polylines(big, [np.int32([px(*p) for p in ((.685, .42), (.685, -.42), (-.685, -.42), (-.685, .42))])], True, (255, 255, 255), 2)
    cv2.arrowedLine(big, px(0, 0), px(.685, 0), (255, 255, 255), 2)
    for d in (1, 2, 3, 4):
        cv2.circle(big, px(0, 0), int(d / res * S), (110, 110, 110), 1)
    cv2.imwrite(f'{out}/map.png', cv2.cvtColor(big[::-1], cv2.COLOR_RGB2BGR))
    np.save(f'{out}/grid.npy', g)
    json.dump({'base': b, 'yaw': float(yaw), 'origin': [ox, oy], 'res': res}, open(f'{out}/grid.json', 'w'))
n.create_subscription(CompressedImage, '/zed2i/zed_node/rgb/color/rect/image/compressed', lambda m: rgb.append(bytes(m.data)), SENSOR)
spin(5.0, lambda: rgb)
if rgb:
    open(f'{out}/rgb.jpg', 'wb').write(rgb[-1])

bad = [k for k, v in checks.items() if not v]
if bad:
    print('INVALID:', '; '.join(bad))
    print('last status:', stats[-1] if stats else None)
    sys.exit(2)
print('VALID')
q = lambda v: f'median {np.median(v):.1f}, worst {np.max(v):.1f}'
print('map Hz      ', q([s['map_hz'] for s in stats]), f"(lowest {min(s['map_hz'] for s in stats)})")
print('ms per frame', q([s['ms'] for s in stats]), '| worst per second', q([s['ms_max'] for s in stats]))
print('capture -> grid ms', q([1e3 * x[0] for x in grids]), f'| {len(grids) / dt:.1f} grids/s')
print(f'ok true {100 * np.mean(oks):.1f} % of {len(oks)}; resets {stats[-1]["resets"] - stats[0]["resets"]}, '
      f'dropped {stats[-1]["dropped"] - stats[0]["dropped"]}, points {stats[-1]["points"]}')
ch = []
for (_, a, ax, ay, _), (_, b2, bx, by, _) in zip(grids, grids[1:]):
    if (ax, ay) == (bx, by):
        known = (a >= 0) | (b2 >= 0)
        ch.append(100 * float((a != b2)[known].mean()))
print('cells changing class %', q(ch))
rr, cc = np.mgrid[:g.shape[0], :g.shape[1]]
X, Y = (cc + .5) * res + ox - b[0], (rr + .5) * res + oy - b[1]
fx, fy = X * np.cos(yaw) + Y * np.sin(yaw), -X * np.sin(yaw) + Y * np.cos(yaw)
dist = np.hypot(fx, fy)


def share(name, m):
    print(f'{name:38s}', ', '.join(f'{nm} {100 * float((g[m] == v).mean()):.0f} %' for v, nm, _ in TRAV))


share('rover-wide strip, front edge to 1 m on', (abs(fy) < .42) & (fx > .685) & (fx < 1.685))
share('rover-wide strip, the next 2 m', (abs(fy) < .42) & (fx >= 1.685) & (fx < 3.685))
share('camera view +-40 deg, 1-3 m ahead', (abs(np.arctan2(fy, fx)) < np.radians(40)) & (dist > 1) & (dist < 3))
share('all around, within 3 m', (dist < 3) & ~((abs(fx) < .685) & (abs(fy) < .42)))
ahead = (abs(fy) < .42) & (fx > .685) & (g >= 0)
print('nearest seen ground ahead of the front edge', f'{fx[ahead].min() - .685:.2f} m' if ahead.any() else 'none')
