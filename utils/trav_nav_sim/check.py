#!/usr/bin/env python3
"""Plays the phone against the running chain and judges it (README.md has the predictions)."""
import json
import math
import os
import sys
import threading
import time

import cv2
import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CompressedImage
from std_msgs.msg import String

LATCHED = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
COL = {'unknown': (38, 38, 42), 'free': (65, 130, 91), 'slope': (245, 150, 40), 'moving': (235, 60, 235), 'step': (225, 55, 55)}


class Side:
    def __init__(self, domain, name):
        self.ctx = rclpy.Context()
        rclpy.init(context=self.ctx, domain_id=domain)
        self.n = Node(name, context=self.ctx)
        self.ex = SingleThreadedExecutor(context=self.ctx)
        self.ex.add_node(self.n)
        threading.Thread(target=self.ex.spin, daemon=True).start()


main = Side(int(os.environ['ROS_DOMAIN_ID']), 'check_main')
phone = Side(int(os.environ['TELEOP_PHONE_DOMAIN']), 'check_phone')
S = {'nav': {}, 'mux': {}, 'truth': {}, 'trav': {}, 'meta': None, 'png': None, 'out': (0.0, 0.0), 'trail': []}


def js(key):
    return lambda m: S.__setitem__(key, json.loads(m.data))


def on_truth(m):
    S['truth'] = json.loads(m.data)
    S['trail'].append((S['truth']['x'], S['truth']['y']))


sub = phone.n.create_subscription
sub(String, '/teleop/nav/state', js('nav'), 10)
sub(String, '/teleop/state', js('mux'), 10)
sub(String, '/teleop/nav/map_meta', js('meta'), LATCHED)
sub(CompressedImage, '/teleop/nav/map', lambda m: S.__setitem__('png', bytes(m.data)), LATCHED)
main.n.create_subscription(String, '/sim/truth', on_truth, 10)
main.n.create_subscription(String, '/trav_map/status', js('trav'), 10)
main.n.create_subscription(Twist, '/cmd_vel', lambda m: S.__setitem__('out', (m.linear.x, m.angular.z)), 10)
cmd_pub = phone.n.create_publisher(String, '/teleop/phone/nav_cmd', 10)
mode_pub = phone.n.create_publisher(String, '/teleop/phone/set_mode', 10)
ctl_pub = main.n.create_publisher(String, '/sim/ctl', 10)


def ctl(**k):
    ctl_pub.publish(String(data=json.dumps(k)))


def wait(cond, timeout, what):
    t0 = time.monotonic()
    while time.monotonic() - t0 < timeout:
        try:
            if cond():
                return time.monotonic() - t0
        except (KeyError, TypeError):
            pass
        time.sleep(0.02)
    raise AssertionError(f'timeout {timeout} s: {what} (nav {S["nav"].get("status")}: {S["nav"].get("reason")}, '
                         f'rejected {S["nav"].get("rejected")}, gate {S["mux"].get("nav_blocked")})')


def go(x, y, yaw):
    """As the app's GO: mux to autonomous, then the goal."""
    mode_pub.publish(String(data='autonomous'))
    time.sleep(0.3)
    cmd_pub.publish(String(data=json.dumps({'cmd': 'goal', 'x': x, 'y': y, 'yaw': yaw})))


def stop():
    cmd_pub.publish(String(data='{"cmd": "cancel"}'))
    mode_pub.publish(String(data='stop'))
    time.sleep(0.5)


ROLL = float(os.environ.get('ROLL') or 0)                # m driven forward by hand before the goal


def place(x, y, yaw):
    stop()
    ctl(reset=[x - ROLL * math.cos(yaw), y - ROLL * math.sin(yaw), yaw])
    S['trail'].clear()
    r = S['trav'].get('resets', 0)
    if math.hypot(S['truth']['x'] - x, S['truth']['y'] - y) > 1.0 + ROLL:
        wait(lambda: S['trav']['resets'] > r, 5, 'map cleared after the pose jump')
    time.sleep(2.5)                                         # look around: a fresh map
    for i in range(int(ROLL / 0.05 + 0.5)):                 # as if driven here by hand, at 0.25 m/s
        d = ROLL - 0.05 * (i + 1)
        ctl(reset=[x - d * math.cos(yaw), y - d * math.sin(yaw), yaw])
        time.sleep(0.2)
    if ROLL:
        time.sleep(1.0)


def moving():
    return abs(S['out'][0]) > 0.05


def reached(x, y, timeout=90):
    wait(lambda: S['nav']['status'] == 'navigating', 5, 'goal accepted')
    wait(lambda: S['nav']['status'] != 'navigating', timeout, 'goal finished')
    t = S['truth']
    err = math.hypot(t['x'] - x, t['y'] - y)
    assert S['nav']['status'] == 'succeeded', f'{S["nav"]["status"]}: {S["nav"]["reason"]}, {err:.2f} m from the goal'
    clean()
    assert err <= 0.5, f'final error {err:.2f} m'
    return f'error {err:.2f} m, drove {t["dist"]:.1f} m, min gap {t["min_gap"]} m'


def clean():
    t = S['truth']
    assert not t['contact'], f'hit {t["contact"]}'
    assert not t['reverse'] and not t['in_place'], f'{t["reverse"]} reverse, {t["in_place"]} turn-in-place commands'


def pixel(x, y):
    m = S['meta']
    img = cv2.imdecode(np.frombuffer(S['png'], np.uint8), cv2.IMREAD_COLOR)[:, :, ::-1]
    u = int((x - m['origin']['x']) / m['resolution'])
    v = m['height'] - 1 - int((y - m['origin']['y']) / m['resolution'])
    if not (0 <= u < m['width'] and 0 <= v < m['height']):
        return 'outside'
    p = tuple(int(c) for c in img[v, u])
    return next((k for k, c in COL.items() if c == p), str(p))


def patch(x, y, r=0.1):
    """most common colour in a small square"""
    c = [pixel(x + dx, y + dy) for dx in np.arange(-r, r + .01, .05) for dy in np.arange(-r, r + .01, .05)]
    return max(set(c), key=c.count)


def colours():
    got = {}
    place(1.6, -0.7, 0.0)
    got.update({'ground': patch(3.2, 0.3), 'box front': patch(4.65, 0.0), 'behind box': patch(5.35, 0.0, 0.05)})
    cv2.imwrite(os.environ['OUT'] + '/map_box.png', cv2.imdecode(np.frombuffer(S['png'], np.uint8), 1))
    place(0.2, -2.6, 0.0)
    got['ramp'] = patch(2.95, -2.6)
    cv2.imwrite(os.environ['OUT'] + '/map_ramp.png', cv2.imdecode(np.frombuffer(S['png'], np.uint8), 1))
    place(0.0, 1.1, 0.0)
    got['5 cm box'] = patch(2.35, 1.15)
    want = {'ground': 'free', 'box front': 'step', 'behind box': 'unknown', 'ramp': 'slope', '5 cm box': 'free'}
    assert got == want, f'{got}, expected {want}'
    return str(got)


def refuse():
    place(1.6, -0.7, 0.0)
    go(4.65, 0.0, 0.0)
    wait(lambda: 'refused' in (S['nav']['rejected'] or ''), 5, 'refusal')
    time.sleep(1)
    assert S['nav']['status'] != 'navigating' and not moving()
    return S['nav']['rejected']


def straight():
    place(0, 0, 0)
    go(2.5, 0.0, 0.0)
    return reached(2.5, 0.0)


def around():
    place(0, 0, 0)
    go(9.0, 0.0, 0.0)
    r = reached(9.0, 0.0)
    off = max(abs(y) for _, y in S['trail'])
    assert off > 0.5, f'never left the straight line ({off:.2f} m)'
    return f'{r}, {off:.1f} m off the straight line'


def person():
    place(0, 20, 0)
    go(8.0, 20.0, 0.0)
    wait(moving, 20, 'rover starts')
    time.sleep(3)
    ctl(person={'ahead': 2.0})
    time.sleep(8)
    ctl(person=None)
    r = reached(8.0, 20.0)
    return r


def blind():
    place(0, 20, 0)
    go(6.0, 20.0, 0.0)
    wait(moving, 20, 'rover starts')
    time.sleep(2)
    ctl(blind=True)
    t = wait(lambda: S['out'] == (0.0, 0.0), 5, 'stop without depth')
    why = S['mux'].get('nav_blocked')
    time.sleep(0.3)
    why = why or S['mux'].get('nav_blocked')
    time.sleep(4 - t)
    assert not moving(), 'moved while blind'
    ctl(blind=False)
    r = reached(6.0, 20.0)
    assert t <= 1.5, f'stopped after {t:.2f} s'
    return f'/cmd_vel zero after {t:.2f} s ({why}), then {r}'


def lost():
    """cuVSLAM stops publishing (its "diverged"), depth goes on"""
    place(0, 20, 0)
    go(6.0, 20.0, 0.0)
    wait(moving, 20, 'rover starts')
    time.sleep(2)
    ctl(lost=True)
    t = wait(lambda: S['out'] == (0.0, 0.0), 5, 'stop without pose')
    time.sleep(6)
    assert not moving(), 'moved without a pose'
    why = S['mux'].get('nav_blocked')
    ctl(lost=False)
    clean()
    assert t <= 1.5, f'stopped after {t:.2f} s'
    return f'/cmd_vel zero after {t:.2f} s ({why})'


def cancel():
    place(0, 20, 0)
    go(6.0, 20.0, 0.0)
    wait(moving, 20, 'rover starts')
    time.sleep(1.5)
    cmd_pub.publish(String(data='{"cmd": "cancel"}'))
    t = wait(lambda: S['out'] == (0.0, 0.0), 5, 'stop after cancel')
    wait(lambda: S['nav']['status'] == 'canceled', 3, 'canceled')
    clean()
    assert t <= 1.5, f'stopped after {t:.2f} s'
    return f'/cmd_vel zero after {t:.2f} s'


def free_ahead():
    """FREE AHEAD from a standstill on a fresh map (run with UNKNOWN=false, ROLL=0): first no plan,
    then the channel straight ahead joins the seen ground and the goal is reached"""
    place(0, 0, 0)
    go(2.5, 0.0, 0.0)
    wait(lambda: S['nav']['status'] == 'aborted', 30, 'no plan over unseen ground (baseline)')
    assert not S['truth']['dist'] > 0.05, f'drove {S["truth"]["dist"]:.2f} m without a plan'
    stop()
    cmd_pub.publish(String(data='{"cmd": "mark_free"}'))
    wait(lambda: (S['nav'].get('mark_free_reply') or {}).get('age', 99) < 2, 5, 'mark_free reply')
    r = S['nav']['mark_free_reply']
    assert r['success'], r['message']
    time.sleep(0.6)                                          # the next grid reaches Nav2
    go(2.5, 0.0, 0.0)
    return f'{r["message"]}; then {reached(2.5, 0.0)}'


SCENARIOS = [colours, refuse, straight, around, person, blind, lost, cancel, free_ahead]


def run():
    wanted = sys.argv[1:] or [f.__name__ for f in SCENARIOS]
    try:
        wait(lambda: S['nav']['nav2_ready'] and S['trav']['ok'] and S['mux'], 90, 'chain up')
        time.sleep(5)                                       # lifecycle activation after the action server appears
    except AssertionError as e:
        print(f'INVALID: {e}')
        return 2
    hz, dhz, ms = [], [], []
    done = threading.Event()

    def sample():
        while not done.wait(1.0):
            if S['trav'].get('ok') and not S['trav'].get('detail'):
                hz.append(S['trav']['map_hz']), dhz.append(S['trav']['depth_hz']), ms.append(S['trav']['ms_max'])
    threading.Thread(target=sample, daemon=True).start()
    bad = 0
    for f in SCENARIOS:
        if f.__name__ not in wanted:
            continue
        try:
            print(f'PASS {f.__name__}: {f()}', flush=True)
        except AssertionError as e:
            bad += 1
            t = S['truth']
            print(f'FAIL {f.__name__}: {e}; rover at ({t["x"]:.2f}, {t["y"]:.2f}, {math.degrees(t["yaw"]):.0f} deg), '
                  f'contact {t["contact"]}, min gap {t["min_gap"]}', flush=True)
    stop()
    done.set()
    print(f'map {np.median(hz):.1f} Hz (p5 {np.percentile(hz, 5):.1f}), depth {np.median(dhz):.1f} Hz '
          f'(p5 {np.percentile(dhz, 5):.1f}), map time per frame: median of 1 s maxima {np.median(ms):.1f} ms')
    if np.percentile(hz, 5) < 5 or np.percentile(dhz, 5) < 9:
        print('INVALID: the laptop was too slow')
        return 2
    return 1 if bad else 0


rc = run()
sys.stdout.flush()
os._exit(rc)
