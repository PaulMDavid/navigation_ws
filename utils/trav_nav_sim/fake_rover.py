#!/usr/bin/env python3
"""Fake rover + ZED + cuVSLAM for utils/trav_nav_sim (README.md). Main domain only."""
import array
import json
import math
import os
import time

import numpy as np
import rclpy
from geometry_msgs.msg import TransformStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import String
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster

REAR = -0.535                        # rear axle behind chassis_link
CAM = (0.38, 0.06, 0.395 + 0.0787)   # left camera: x, y in chassis_link, height over ground
PITCH = math.radians(15.0)           # camera pitched down
W, H, F = 480, 270, 270.0            # half the ZED's published 960x540
GAIN, DELAY, R_MIN = 0.85, 0.15, 1.5
# x0, x1, y0, y1, z1
BOXES = {'box': (4.6, 5.2, -0.4, 0.4, 0.5), 'pole': (3.0, 3.15, 2.2, 2.35, 1.2), 'low': (2.2, 2.5, 1.0, 1.3, 0.05)}
RAMP = (2.4, 3.6, -4.0, -1.6, math.tan(math.radians(30)))   # rises along +x from x0, over y0..y1
BODY = np.array([[1.195, 0.36], [1.195, -0.36], [-0.125, -0.36], [-0.125, 0.36]])   # from the rear axle


class FakeRover(Node):
    def __init__(self):
        super().__init__('fake_rover')
        self.rng = np.random.default_rng(int(os.environ.get('SEED', '0')))
        self.x, self.y, self.yaw = REAR, 0.0, 0.0            # rear axle; chassis_link starts at the origin
        self.cmds = []                                       # (t, v, w)
        self.person = None                                   # (x, y)
        self.blind = self.lost = False                       # no depth / no pose
        self.ev = {'contact': [], 'reverse': 0, 'in_place': 0, 'min_gap': 99.0, 'dist': 0.0}
        u, v = np.meshgrid((np.arange(W) - W / 2 + 0.5) / F, (np.arange(H) - H / 2 + 0.5) / F)
        c, s = math.cos(PITCH), math.sin(PITCH)
        # optical ray (u, v, 1) in the level rover frame (x forward, y left, z up)
        self.rays = np.stack([c - v * s, -u, -s - v * c], -1).reshape(-1, 3)
        self.tf, self.stf = TransformBroadcaster(self), StaticTransformBroadcaster(self)
        self.odom = self.create_publisher(Odometry, '/cuvslam/odometry', 10)
        self.cam_odom = self.create_publisher(Odometry, '/cuvslam/camera_odometry', 10)
        self.depth = self.create_publisher(Image, '/zed2i/zed_node/depth/depth_registered', 5)
        self.info = self.create_publisher(CameraInfo, '/zed2i/zed_node/depth/camera_info', 5)
        self.truth = self.create_publisher(String, '/sim/truth', 10)
        self.create_subscription(Twist, '/cmd_vel', self.on_cmd, qos_profile_sensor_data)
        self.create_subscription(String, '/sim/ctl', self.on_ctl, 10)
        self.last = time.monotonic()
        self.create_timer(0.02, self.step)
        self.create_timer(1 / 15, self.sense)

    def on_cmd(self, m):
        self.cmds.append((time.monotonic(), m.linear.x, m.angular.z))
        if m.linear.x < -1e-3:
            self.ev['reverse'] += 1
        if abs(m.linear.x) < 1e-3 and abs(m.angular.z) > 1e-3:
            self.ev['in_place'] += 1

    def on_ctl(self, m):
        c = json.loads(m.data)
        if 'person' in c:
            # {"ahead": m} = that far in front of the front bumper; null = gone
            p = c['person']
            f = None if p is None else 1.195 + p['ahead']
            self.person = None if p is None else (self.x + f * math.cos(self.yaw), self.y + f * math.sin(self.yaw))
        if 'blind' in c:
            self.blind = c['blind']
        if 'lost' in c:
            self.lost = c['lost']
        if 'reset' in c:
            x, y, self.yaw = c['reset']                       # pose of chassis_link
            self.x, self.y = x + REAR * math.cos(self.yaw), y + REAR * math.sin(self.yaw)
            self.person, self.blind, self.lost = None, False, False
            self.cmds.clear()
            self.ev = {'contact': [], 'reverse': 0, 'in_place': 0, 'min_gap': 99.0, 'dist': 0.0}

    def step(self):
        now = time.monotonic()
        dt, self.last = min(now - self.last, 0.1), now
        while len(self.cmds) > 1 and self.cmds[1][0] <= now - DELAY:
            self.cmds.pop(0)
        v = w = 0.0
        if self.cmds and self.cmds[0][0] <= now - DELAY and now - self.cmds[-1][0] < 0.6:
            _, v, wc = self.cmds[0]
            if abs(v) > 1e-3 and abs(wc) > 1e-3:
                r = v / wc
                r = math.copysign(max(abs(r), R_MIN), r)
                w = -GAIN * v / r                             # positive command = right turn
        self.x += v * math.cos(self.yaw) * dt
        self.y += v * math.sin(self.yaw) * dt
        self.yaw += w * dt
        self.ev['dist'] += abs(v) * dt
        self.vw = (v, w)
        self.contacts()

    def obstacles(self):
        o = dict(BOXES)
        o.pop('low')                                          # 5 cm: allowed to drive over
        o['ramp'] = (*RAMP[:4], 0.7)
        if self.person:
            px, py = self.person
            o['person'] = (px - 0.2, px + 0.2, py - 0.25, py + 0.25, 1.7)
        return o

    def contacts(self):
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        # body outline sampled every 5 cm against each box
        n = [np.linspace(BODY[i], BODY[(i + 1) % 4], 28)[:-1] for i in range(4)]
        p = np.concatenate(n) @ np.array([[c, s], [-s, c]]) + (self.x, self.y)
        for name, (x0, x1, y0, y1, _) in self.obstacles().items():
            dx = np.maximum(np.maximum(x0 - p[:, 0], p[:, 0] - x1), 0)
            dy = np.maximum(np.maximum(y0 - p[:, 1], p[:, 1] - y1), 0)
            g = float(np.hypot(dx, dy).min())
            self.ev['min_gap'] = min(self.ev['min_gap'], round(g, 3))
            if g == 0.0 and name not in self.ev['contact']:
                self.ev['contact'].append(name)

    def render(self):
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        cx = self.x + (CAM[0] - REAR) * c - CAM[1] * s
        cy = self.y + (CAM[0] - REAR) * s + CAM[1] * c
        o = np.array([cx, cy, CAM[2]])
        d = self.rays @ np.array([[c, s, 0], [-s, c, 0], [0, 0, 1]])
        with np.errstate(divide='ignore', invalid='ignore'):
            t = np.where(d[:, 2] < -1e-6, -o[2] / d[:, 2], np.inf)         # ground z = 0
            boxes = list(BOXES.values()) + ([self.obstacles()['person']] if self.person else [])
            for x0, x1, y0, y1, z1 in boxes:
                lo, hi = np.array([x0, y0, 0.0]), np.array([x1, y1, z1])
                a, b = (lo - o) / d, (hi - o) / d
                near, far = np.minimum(a, b).max(1), np.maximum(a, b).min(1)
                t = np.where((near < far) & (near > 0) & (near < t), near, t)
            x0, x1, y0, y1, k = RAMP                                        # surface z = k (x - x0)
            tr = (k * (o[0] - x0) - o[2]) / (d[:, 2] - k * d[:, 0])
            px, py = o[0] + tr * d[:, 0], o[1] + tr * d[:, 1]
            t = np.where((tr > 0) & (px > x0) & (px < x1) & (py > y0) & (py < y1) & (tr < t), tr, t)
        z = t                                                               # rays have optical z = 1
        z = z + self.rng.normal(size=z.shape) * 0.0075 * np.minimum(z, 20.0) ** 2
        z[(z > 15) | (z < 0.3)] = np.nan
        return z.astype(np.float32), o

    def sense(self):
        stamp = self.get_clock().now().to_msg()
        c, s = math.cos(self.yaw / 2), math.sin(self.yaw / 2)
        t = TransformStamped()
        t.header.stamp, t.header.frame_id, t.child_frame_id = stamp, 'odom', 'chassis_link'
        t.transform.translation.x = self.x - REAR * math.cos(self.yaw)
        t.transform.translation.y = self.y - REAR * math.sin(self.yaw)
        t.transform.translation.z = 0.395
        t.transform.rotation.z, t.transform.rotation.w = s, c
        z, o = self.render()
        if not self.lost:
            self.tf.sendTransform(t)
        od = Odometry()
        od.header, od.child_frame_id = t.header, 'chassis_link'
        od.pose.pose.position.x, od.pose.pose.position.y = t.transform.translation.x, t.transform.translation.y
        od.pose.pose.orientation = t.transform.rotation
        od.twist.twist.linear.x, od.twist.twist.angular.z = self.vw
        if not self.lost:
            self.odom.publish(od)
        co = Odometry()
        co.header, co.child_frame_id = t.header, 'zed2i_left_camera_frame_optical'
        co.pose.pose.position.x, co.pose.pose.position.y, co.pose.pose.position.z = map(float, o)
        co.pose.pose.orientation = quat(yaw_optical(self.yaw))
        if not self.lost:
            self.cam_odom.publish(co)
        tr = String(data=json.dumps({'x': od.pose.pose.position.x, 'y': od.pose.pose.position.y, 'yaw': self.yaw,
                                     'v': self.vw[0], 'w': self.vw[1], **self.ev}))
        self.truth.publish(tr)
        if self.blind:
            return
        m = Image()
        m.header.stamp, m.header.frame_id = stamp, co.child_frame_id
        m.height, m.width, m.encoding, m.step = H, W, '32FC1', W * 4
        m.data = array.array('B', z.tobytes())
        self.depth.publish(m)
        k = CameraInfo()
        k.header, k.width, k.height = m.header, W, H
        k.k = [F, 0.0, W / 2 - 0.5, 0.0, F, H / 2 - 0.5, 0.0, 0.0, 1.0]
        self.info.publish(k)


def yaw_optical(yaw):
    """rotation odom <- optical of the pitched camera"""
    c, s = math.cos(PITCH), math.sin(PITCH)
    lvl = np.array([[0, -s, c], [-1, 0, 0], [0, -c, -s]])      # level rover frame <- optical
    cy, sy = math.cos(yaw), math.sin(yaw)
    return np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]]) @ lvl


def quat(r):
    from geometry_msgs.msg import Quaternion
    # largest-component method
    t = np.array([r[0, 0] - r[1, 1] - r[2, 2], r[1, 1] - r[0, 0] - r[2, 2], r[2, 2] - r[0, 0] - r[1, 1], np.trace(r)])
    i = int(t.argmax())
    q = np.zeros(4)
    q[i] = 1 + t[i]
    if i == 3:
        q[:3] = r[2, 1] - r[1, 2], r[0, 2] - r[2, 0], r[1, 0] - r[0, 1]
    else:
        j, k = (i + 1) % 3, (i + 2) % 3
        q[j], q[k], q[3] = r[j, i] + r[i, j], r[k, i] + r[i, k], r[k, j] - r[j, k]
    q /= np.linalg.norm(q)
    return Quaternion(x=float(q[0]), y=float(q[1]), z=float(q[2]), w=float(q[3]))


def main():
    rclpy.init()
    rclpy.spin(FakeRover())


if __name__ == '__main__':
    main()
