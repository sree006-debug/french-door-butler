#!/usr/bin/env python3
# Copyright 2026 Sreekeerthi M
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""End-to-end route check against a running cafe simulation (M4).

Plays the kitchen staff and the customers through the existing
butler_manager services: submits one order per table, confirms the kitchen
and every table as soon as the robot waits there, and checks that

* the robot visits home -> kitchen -> table1 -> table2 -> table3 -> home,
* at every stop the robot pose (TF map -> base_footprint, i.e. AMCL-localised)
  is within tolerance of the configured pose,
* exactly one Nav2 goal per stop was sent and every one SUCCEEDED,
* every order ends DELIVERED / HANDED_OVER and the robot ends IDLE.

Why the defaults (0.35 m, 0.4 rad) are wider than Nav2's goal checker
(0.25 m, 0.25 rad): Nav2 stops the robot the first time its *estimated* error
is inside 0.25, so stops typically land at 0.20-0.25. This script samples the
pose a little later (when butler/status reports WAITING), and by then
map->odom may have stepped by an AMCL correction (AMCL updates only every
0.25 m / 0.2 rad of motion). Measured on the café route: up to 0.26 rad
estimated and 0.30 rad against Gazebo ground truth. The check is a sanity
bound on "robot is at the right place", not a re-test of Nav2's tolerance.

It contains no mission logic: the route is decided by butler_manager.
Exit code 0 = pass. Usage (sim already running):
    ros2 run butler_sim sim_route_check.py [--tolerance 0.35] [--yaw-tolerance 0.4]
                                             [--timeout 600]
"""

import argparse
import math
import sys
import time

from action_msgs.msg import GoalStatus, GoalStatusArray
from butler_interfaces.msg import ButlerStatus, Order
from butler_interfaces.srv import Confirm, SubmitOrders
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from tf2_ros import Buffer, TransformException, TransformListener

TABLES = ['table1', 'table2', 'table3']
EXPECTED_STOPS = ['kitchen'] + TABLES + ['home']


def load_poses():
    from ament_index_python.packages import get_package_share_directory
    import yaml
    path = get_package_share_directory('butler_sim') + '/config/butler_cafe.yaml'
    with open(path) as f:
        p = yaml.safe_load(f)
    return p['butler_manager']['ros__parameters']['locations']


class RouteCheck(Node):

    def __init__(self):
        super().__init__('sim_route_check')
        self.status = None
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(ButlerStatus, 'butler/status', self._on_status, latched)
        # Final status of every Nav2 goal, in order of acceptance (uuid -> status).
        self.nav_goals = {}
        self.create_subscription(GoalStatusArray, 'navigate_to_pose/_action/status',
                                 self._on_nav_status, 10)
        self.submit = self.create_client(SubmitOrders, 'butler/submit_orders')
        self.confirm = self.create_client(Confirm, 'butler/confirm')

    def _on_nav_status(self, msg):
        for st in msg.status_list:
            self.nav_goals[bytes(st.goal_info.goal_id.uuid)] = st.status

    def _on_status(self, msg):
        self.status = msg

    @property
    def pose(self):
        """Latest (x, y, yaw) of base_footprint in map, or None."""
        try:
            t = self.tf_buffer.lookup_transform('map', 'base_footprint', Time())
        except TransformException:
            return None
        p, q = t.transform.translation, t.transform.rotation
        return (p.x, p.y, 2 * math.atan2(q.z, q.w))

    def call(self, client, req, timeout=10.0):
        fut = client.call_async(req)
        rclpy.spin_until_future_complete(self, fut, timeout_sec=timeout)
        return fut.result()

    def spin_until(self, pred, timeout):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.1)
            if pred():
                return True
        return False


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--tolerance', type=float, default=0.35)
    ap.add_argument('--timeout', type=float, default=600.0)
    ap.add_argument('--yaw-tolerance', type=float, default=0.4)
    args = ap.parse_args(rclpy.utilities.remove_ros_args(sys.argv)[1:])
    rclpy.init()
    n = RouteCheck()
    ok = True

    def fail(text):
        nonlocal ok
        ok = False
        n.get_logger().error(text)

    try:
        if not n.submit.wait_for_service(timeout_sec=60.0):
            fail('butler/submit_orders not available')
            return 1
        n.spin_until(lambda: n.status is not None and n.pose is not None, 60.0)
        poses = load_poses()
        res = n.call(n.submit, SubmitOrders.Request(tables=TABLES, return_policy=0))
        if not (res and res.accepted):
            fail(f'order rejected: {res}')
            return 1
        n.get_logger().info(f'submitted {list(res.order_ids)}')
        visited, t0 = [], time.monotonic()
        deadline = t0 + args.timeout
        while time.monotonic() < deadline:
            n.spin_until(lambda: False, 0.2)
            s = n.status
            if s.robot_state == ButlerStatus.STATE_WAITING and (
                    not visited or visited[-1][0] != s.stop_location
                    or visited[-1][1] != s.batch_id):
                visited.append((s.stop_location, s.batch_id, n.pose,
                                round(time.monotonic() - t0, 1)))
                n.get_logger().info(f'waiting at {s.stop_location} pose={n.pose}')
                kind = (Confirm.Request.KITCHEN_LOADED if s.stop_location == 'kitchen'
                        else Confirm.Request.TABLE_RECEIVED)
                r = n.call(n.confirm, Confirm.Request(type=kind, batch_id=s.batch_id,
                                                      location=s.stop_location))
                if not (r and r.accepted):
                    fail(f'confirm at {s.stop_location} rejected: {r}')
            if s.robot_state == ButlerStatus.STATE_ERROR:
                fail(f'manager in ERROR: {s.message}')
                break
            if (s.robot_state == ButlerStatus.STATE_IDLE and len(visited) >= 4
                    and all(o.status == Order.DELIVERED for o in s.orders)):
                visited.append(('home', s.batch_id, n.pose,
                                round(time.monotonic() - t0, 1)))
                break
        else:
            fail('route timed out')
        route = [v[0] for v in visited]
        print('ROUTE', ' -> '.join(['home'] + route))
        for loc, _, pose, t in visited:
            gx, gy, gyaw = poses[loc]
            err = math.hypot(pose[0] - gx, pose[1] - gy)
            yaw_err = abs(math.atan2(math.sin(pose[2] - gyaw), math.cos(pose[2] - gyaw)))
            print(f'  {loc:8s} t={t:6.1f}s  map=({pose[0]:+.3f}, {pose[1]:+.3f}, '
                  f'{pose[2]:+.3f})  err_xy={err:.3f} m  err_yaw={yaw_err:.3f} rad')
            if err > args.tolerance:
                fail(f'{loc}: robot {err:.3f} m from goal (tolerance {args.tolerance})')
            if yaw_err > args.yaw_tolerance:
                fail(f'{loc}: heading {yaw_err:.3f} rad off (tolerance {args.yaw_tolerance})')
        if route != EXPECTED_STOPS:
            fail(f'unexpected route {route}')
        names = {GoalStatus.STATUS_SUCCEEDED: 'SUCCEEDED', GoalStatus.STATUS_ABORTED: 'ABORTED',
                 GoalStatus.STATUS_CANCELED: 'CANCELED'}
        results = [names.get(v, f'ACTIVE({v})') for v in n.nav_goals.values()]
        print('NAV_GOALS', len(results), results)
        if results != ['SUCCEEDED'] * len(EXPECTED_STOPS):
            fail(f'expected {len(EXPECTED_STOPS)} succeeded Nav2 goals, got {results}')
        print('ORDERS', [(o.order_id, o.table, o.status, o.food) for o in n.status.orders])
        if not all(o.status == Order.DELIVERED and o.food == Order.FOOD_HANDED_OVER
                   for o in n.status.orders):
            fail('not every order delivered')
        return 0 if ok else 1
    finally:
        n.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    sys.exit(main())
