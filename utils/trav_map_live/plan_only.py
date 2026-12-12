"""Nav2 lifecycle + planner check (nav2_plan_only.sh). Calls compute_path_to_pose, never navigate_to_pose or follow_path."""
import math
import sys
import time

import rclpy
from geometry_msgs.msg import PoseStamped, Twist
from nav2_msgs.action import ComputePathToPose
from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import SetParameters
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.time import Time
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformListener

rclpy.init()
n = rclpy.create_node('plan_only')
seen = {'/cmd_vel': [0, 0], '/cmd_vel_auto': [0, 0], '/nav2_test/cmd_vel': [0, 0]}


def on(topic, m):
    seen[topic][0] += 1
    seen[topic][1] += any(v != 0 for v in (m.linear.x, m.linear.y, m.angular.z))


for t in seen:
    n.create_subscription(Twist, t, lambda m, t=t: on(t, m), 10)
buf = Buffer()
TransformListener(buf, n)


def until(f, s):
    end = time.time() + s
    while time.time() < end:
        rclpy.spin_once(n, timeout_sec=0.05)
        if f():
            return True
    return False


t0 = time.time()
act = n.create_client(Trigger, '/lifecycle_manager_navigation/is_active')
state = {}


def active():
    if act.service_is_ready() and ('f' not in state or state['f'].done()):
        if 'f' in state and state['f'].result().success:
            return True
        state['f'] = act.call_async(Trigger.Request())
    return False


ok = until(active, 120)
print(f'lifecycle active: {ok} after {time.time() - t0:.0f} s')
if ok:
    until(lambda: False, 5)
    plan = ActionClient(n, ComputePathToPose, 'compute_path_to_pose')
    setp = n.create_client(SetParameters, '/planner_server/set_parameters')
    tf = buf.lookup_transform('odom', 'nav_base', Time(), Duration(seconds=2)).transform
    q = tf.rotation
    yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y ** 2 + q.z ** 2))
    for unknown in (True, False, True):
        r = SetParameters.Request(parameters=[Parameter(name='GridBased.allow_unknown', value=ParameterValue(
            type=ParameterType.PARAMETER_BOOL, bool_value=unknown))])
        f = setp.call_async(r)
        until(f.done, 10)
        for d, side in ((1.5, 0.0), (3.0, 0.0), (3.0, 1.0), (3.0, -1.0)):
            g = ComputePathToPose.Goal(use_start=False, goal=PoseStamped())
            g.goal.header.frame_id = 'odom'
            g.goal.pose.position.x = tf.translation.x + d * math.cos(yaw) - side * math.sin(yaw)
            g.goal.pose.position.y = tf.translation.y + d * math.sin(yaw) + side * math.cos(yaw)
            g.goal.pose.orientation.z, g.goal.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
            f = plan.send_goal_async(g)
            res = None
            if until(f.done, 10) and f.result().accepted:
                rf = f.result().get_result_async()
                res = rf.result() if until(rf.done, 15) else None
            pts = len(res.result.path.poses) if res else 0
            ms = res.result.planning_time.sec * 1e3 + res.result.planning_time.nanosec * 1e-6 if res else float('nan')
            print(f'unknown ground {"allowed" if unknown else "blocked"}, goal {d} m ahead {side:+.0f} m left: '
                  f'{"path, " + str(pts) + " poses, " + format(ms, ".0f") + " ms" if pts else "no path"}')
for t, (c, nz) in seen.items():
    print(f'{t}: {c} messages, {nz} non-zero')
sys.exit(0 if ok and not any(nz for _, nz in seen.values()) else 1)
