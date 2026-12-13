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

"""Generic scenario runner for the Gazebo café (M5, design §16 / §23).

Runs the entries of ``scenarios/scenarios.yaml`` one after another against the
running simulation (``cafe_sim.launch.py manager:=false``). For every scenario
it starts a fresh, unmodified ``butler_manager`` with the scenario's parameter
overrides, plays kitchen staff, customers and operator through the public
services, observes ``/butler/status``, the Nav2 ``navigate_to_pose`` goal
statuses and TF, then checks:

* every Nav2 goal sent (location, in order) and its result: SUCCEEDED;
  CANCELED or ABORTED for a pre-empted goal (plus the manager's own
  pre-emption log line); ABORTED for a navigation failure;
* the locations physically reached: robot pose (TF map->base_footprint) when
  each goal succeeded, matched to the nearest configured location and within
  bounds;
* the final status, food state and reason of every order;
* the final robot state;
* the reply code of every scripted confirmation / cancellation (stale,
  wrong-location, wrong-type and late confirmations must be rejected);
* status invariants on every message (DELIVERED <=> HANDED_OVER, never IDLE
  with food on board, a finished order never changes status).

It contains no mission logic: it only reacts to what the manager publishes.

Usage:
    ros2 run butler_sim scenario_runner.py [--only S1,S4B] [--repeat N]
        [--report out.json] [--snapshots DIR] [--scenarios FILE]
Exit code 0 = every selected scenario passed.
"""

import argparse
import json
import math
import os
import signal
import struct
import subprocess
import sys
import tempfile
import time
import zlib

from action_msgs.msg import GoalStatus, GoalStatusArray
from ament_index_python.packages import get_package_share_directory
from butler_interfaces.msg import ButlerStatus, Order
from butler_interfaces.srv import CancelOrder, Confirm, SubmitOrders
from nav2_msgs.action import NavigateToPose
import rclpy
from rclpy.action import ActionClient, get_action_client_names_and_types_by_node
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from sensor_msgs.msg import Image
from tf2_ros import Buffer, TransformException, TransformListener
import yaml

# ------------------------------------------------------------------ names
STATUS = {n: getattr(Order, n) for n in
          ('PENDING', 'ASSIGNED', 'IN_DELIVERY', 'DELIVERED', 'CANCELLED', 'FAILED')}
FOOD = {n: getattr(Order, 'FOOD_' + n) for n in
        ('NOT_LOADED', 'ON_BOARD', 'HANDED_OVER', 'RETURNED_TO_KITCHEN',
         'UNLOADED_AT_HOME')}
REASON = {n: getattr(Order, 'REASON_' + n) for n in
          ('NONE', 'KITCHEN_TIMEOUT', 'TABLE_TIMEOUT', 'NAV_FAILED')}
POLICY = {'default': 0, 'via_kitchen': 1, 'direct_home': 2}
CONFIRM_TYPE = {'KITCHEN_LOADED': 1, 'TABLE_RECEIVED': 2, 'HOME_UNLOADED': 3}
CONFIRM_CODE = {getattr(Confirm.Response, n): n for n in
                ('ACCEPTED', 'STALE_BATCH', 'NOT_WAITING', 'WRONG_LOCATION',
                 'WRONG_TYPE', 'UNKNOWN_ORDER', 'DUPLICATE')}
CANCEL_CODE = {getattr(CancelOrder.Response, n): n for n in
               ('ACCEPTED', 'UNKNOWN_ORDER', 'ALREADY_FINISHED')}
NAV_RESULT = {GoalStatus.STATUS_SUCCEEDED: 'SUCCEEDED',
              GoalStatus.STATUS_CANCELED: 'CANCELED',
              GoalStatus.STATUS_ABORTED: 'ABORTED'}
FINISHED = {Order.DELIVERED, Order.CANCELLED, Order.FAILED}
NAME = {v: k for k, v in STATUS.items()}
FOOD_NAME = {v: k for k, v in FOOD.items()}
REASON_NAME = {v: k for k, v in REASON.items()}

POS_TOL, YAW_TOL = 0.35, 0.4          # same sanity bounds as sim_route_check.py
SETTLE_SEC = 3.0                      # wall seconds after the manager is visible


# ------------------------------------------------------- scenario data
def load_scenarios(path):
    """Return (defaults, [scenario dicts]) with defaults merged and validated."""
    with open(path) as f:
        data = yaml.safe_load(f)
    defaults = data.get('defaults', {})
    out = []
    for sc in data['scenarios']:
        sc = dict(sc)
        cfg = dict(defaults.get('config', {}))
        cfg.update(sc.get('config', {}))
        sc['config'] = cfg
        sc.setdefault('timeout_sec', defaults.get('timeout_sec', 360))
        sc.setdefault('confirm_at', [])
        sc.setdefault('actions', [])
        exp = dict(sc['expect'])
        exp.setdefault('goals', exp['route'][1:])
        exp.setdefault('preempted', [])
        exp.setdefault('nav_failed', [])
        exp.setdefault('end_state', 'IDLE')
        sc['expect'] = exp
        validate(sc)
        out.append(sc)
    ids = [s['id'] for s in out]
    assert len(ids) == len(set(ids)), f'duplicate scenario ids: {ids}'
    return defaults, out


def validate(sc):
    where = f"scenario {sc.get('id')}"
    for o in sc['orders']:
        assert o['policy'] in POLICY, f'{where}: policy {o["policy"]}'
        assert o['tables'], f'{where}: empty order'
    for a in sc['actions']:
        assert a['do'] in ('confirm', 'cancel'), f'{where}: do {a["do"]}'
        assert a['when']['state'] in ('WAITING', 'NAVIGATING'), where
        if a['do'] == 'cancel':
            assert a['table'] in _tables(sc), f'{where}: cancel {a["table"]}'
            assert a.get('expect', 'ACCEPTED') in CANCEL_CODE.values(), where
        else:
            assert a.get('expect', 'ACCEPTED') in CONFIRM_CODE.values(), where
            assert a.get('type', 'TABLE_RECEIVED') in CONFIRM_TYPE, where
    exp = sc['expect']
    assert exp['route'][0] == 'home', f'{where}: route must start at home'
    for table, (st, food, reason) in exp['orders'].items():
        assert table in _tables(sc), f'{where}: {table} not ordered'
        assert st in STATUS and food in FOOD and reason in REASON, where
    for name in ('preempted', 'nav_failed'):
        assert all(g in exp['goals'] for g in exp[name]), f'{where}: {name}'
    assert exp['end_state'] in ('IDLE', 'WAITING', 'ERROR'), where


def _tables(sc):
    return [t for o in sc['orders'] for t in o['tables']]


def _yaw(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def _angle(a, b):
    return abs(math.atan2(math.sin(a - b), math.cos(a - b)))


def save_png(path, msg):
    """Write an rgb8 sensor_msgs/Image as PNG (stdlib only)."""
    w, h, rgb = msg.width, msg.height, bytes(msg.data)
    raw = b''.join(b'\x00' + rgb[y * w * 3:(y + 1) * w * 3] for y in range(h))

    def chunk(tag, data):
        return (struct.pack('>I', len(data)) + tag + data
                + struct.pack('>I', zlib.crc32(tag + data) & 0xffffffff))
    with open(path, 'wb') as f:
        f.write(b'\x89PNG\r\n\x1a\n'
                + chunk(b'IHDR', struct.pack('>IIBBBBB', w, h, 8, 2, 0, 0, 0))
                + chunk(b'IDAT', zlib.compress(raw, 6)) + chunk(b'IEND', b''))


# ------------------------------------------------------ manager process
def nest(flat):
    """{'locations.table2': v} -> {'locations': {'table2': v}}.

    A parameters file must nest dotted names; a literal dotted key is not
    applied as an override."""
    out = {}
    for key, value in flat.items():
        node = out
        *parents, leaf = key.split('.')
        for p in parents:
            node = node.setdefault(p, {})
        node[leaf] = value
    return out


class Manager:
    """One butler_manager process with the scenario's parameter overrides."""

    def __init__(self, overrides, log_path):
        share = get_package_share_directory
        self.params = tempfile.NamedTemporaryFile(
            'w', suffix='.yaml', prefix='butler_scenario_', delete=False)
        yaml.safe_dump({'butler_manager': {'ros__parameters': nest(
            dict(overrides, use_sim_time=True))}}, self.params)
        self.params.close()
        cmd = ['ros2', 'run', 'butler_robot', 'butler_manager', '--ros-args',
               '--params-file', os.path.join(share('butler_robot'), 'config',
                                             'butler.yaml'),
               '--params-file', os.path.join(share('butler_sim'), 'config',
                                             'butler_cafe.yaml'),
               '--params-file', self.params.name]
        self.log = open(log_path, 'w')
        self.proc = subprocess.Popen(cmd, stdout=self.log, stderr=subprocess.STDOUT,
                                     start_new_session=True)

    def stop(self):
        for sig, wait in ((signal.SIGINT, 10), (signal.SIGTERM, 5), (signal.SIGKILL, 5)):
            if self.proc.poll() is not None:
                break
            os.killpg(self.proc.pid, sig)
            try:
                self.proc.wait(timeout=wait)
            except subprocess.TimeoutExpired:
                pass
        self.log.close()
        os.unlink(self.params.name)


# ----------------------------------------------------------------- runner
class Runner(Node):

    def __init__(self):
        super().__init__('scenario_runner',
                         parameter_overrides=[Parameter('use_sim_time', value=True)])
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(ButlerStatus, 'butler/status', self._on_status, latched)
        self.create_subscription(GoalStatusArray, 'navigate_to_pose/_action/status',
                                 self._on_nav_status, 10)
        self.create_subscription(Image, 'overhead_camera', self._on_image, 1)
        self.tf = Buffer()
        self.tf_listener = TransformListener(self.tf, self)
        self.submit = self.create_client(SubmitOrders, 'butler/submit_orders')
        self.cancel = self.create_client(CancelOrder, 'butler/cancel_order')
        self.confirm = self.create_client(Confirm, 'butler/confirm')
        self.nav = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.image = None
        self.reset()

    # -------------------------------------------------------- observation
    def reset(self):
        self.status = None
        self.statuses = 0
        # Goals of earlier scenarios stay in Nav2's status list for a while and
        # the list is only re-published on change: remember and skip them.
        self.ignore = getattr(self, 'ignore', set()) | set(getattr(self, 'nav_goals', {}))
        self.nav_goals = {}            # uuid -> [status, pose at SUCCEEDED]
        self.butler_goals = []         # (location, attempt) in send order
        self._last_nav_key = None
        self.violations = []
        self.finished = {}             # order_id -> (status, food) once finished

    def _on_status(self, msg):
        self.status = msg
        self.statuses += 1
        if msg.robot_state == ButlerStatus.STATE_NAVIGATING:
            key = (msg.stop_location, msg.nav_attempt)
            if key != self._last_nav_key:
                self.butler_goals.append(key)
            self._last_nav_key = key
        else:
            self._last_nav_key = None
        self._check_invariants(msg)

    def _check_invariants(self, msg):
        bad = self.violations.append
        for o in msg.orders:
            if (o.status == Order.DELIVERED) != (o.food == Order.FOOD_HANDED_OVER):
                bad(f'{o.order_id}: DELIVERED/HANDED_OVER mismatch ({o.status}, {o.food})')
            if o.order_id in self.finished and o.status != self.finished[o.order_id]:
                bad(f'{o.order_id}: finished status changed to {o.status}')
            if o.status in FINISHED:
                self.finished[o.order_id] = o.status
        if msg.robot_state == ButlerStatus.STATE_IDLE and any(
                o.food == Order.FOOD_ON_BOARD for o in msg.orders):
            bad('IDLE with food on board')

    def _on_nav_status(self, msg):
        for st in msg.status_list:
            uid = bytes(st.goal_info.goal_id.uuid)
            if uid in self.ignore:
                continue
            entry = self.nav_goals.setdefault(uid, [st.status, None])
            if st.status == GoalStatus.STATUS_SUCCEEDED and entry[1] is None:
                entry[1] = self.pose()
            entry[0] = st.status

    def _on_image(self, msg):
        self.image = msg

    def pose(self):
        try:
            t = self.tf.lookup_transform('map', 'base_footprint', Time())
        except TransformException:
            return None
        p = t.transform.translation
        return (p.x, p.y, _yaw(t.transform.rotation))

    # -------------------------------------------------------------- utils
    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def spin_for(self, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.05)

    def spin_until(self, pred, timeout, step=None):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.05)
            if step is not None:
                step()
            if pred():
                return True
        return False

    def call(self, client, request, timeout=10.0):
        fut = client.call_async(request)
        self.spin_until(fut.done, timeout)
        return fut.result()

    def _manager_nav_client_visible(self):
        names = get_action_client_names_and_types_by_node(self, 'butler_manager', '/')
        return any(n == '/navigate_to_pose' for n, _ in names)

    def active_goals(self):
        return [u for u, (s, _) in self.nav_goals.items() if s not in NAV_RESULT]

    # --------------------------------------------------------- preparation
    def wait_for_sim(self, timeout=120.0):
        ok = self.nav.wait_for_server(timeout_sec=timeout)
        return ok and self.spin_until(lambda: self.pose() is not None, timeout)

    def ensure_home(self, home):
        """Setup only (outside any scenario): drive home if not already there."""
        p = self.pose()
        if p and math.hypot(p[0] - home[0], p[1] - home[1]) < POS_TOL \
                and _angle(p[2], home[2]) < YAW_TOL:
            return True
        self.get_logger().warn(f'robot not at home ({p}); sending it home')
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = 'map'
        goal.pose.pose.position.x, goal.pose.pose.position.y = home[0], home[1]
        goal.pose.pose.orientation.z = math.sin(home[2] / 2)
        goal.pose.pose.orientation.w = math.cos(home[2] / 2)
        fut = self.nav.send_goal_async(goal)
        self.spin_until(fut.done, 10.0)
        handle = fut.result()
        if handle is None or not handle.accepted:
            return False
        res = handle.get_result_async()
        return self.spin_until(res.done, 180.0) and \
            res.result().status == GoalStatus.STATUS_SUCCEEDED

    # ---------------------------------------------------------- scenario
    def run(self, sc, locations, log_dir, snapshot_dir):
        checks, calls = [], []
        self.ensure_home(locations['home'])
        self.spin_for(0.5)
        self.reset()
        manager = Manager(sc['config'], os.path.join(log_dir, f"{sc['id']}_manager.log"))
        t_wall = time.monotonic()
        try:
            ready = self.spin_until(
                lambda: self.status is not None and self.submit.service_is_ready()
                and self.confirm.service_is_ready() and self.cancel.service_is_ready()
                and self.status.robot_state == ButlerStatus.STATE_IDLE
                and self._manager_nav_client_visible(), 60.0)
            # A new process needs a moment to discover Nav2's action server and
            # to receive /clock; ordering earlier makes the (correct) manager
            # report 'navigation server not available'.
            self.spin_for(SETTLE_SEC)
            if not ready:
                return self._result(sc, [('manager started', False, 'not ready')], [], t_wall)
            # ---- orders
            order_ids = {}
            for o in sc['orders']:
                r = self.call(self.submit, SubmitOrders.Request(
                    tables=o['tables'], return_policy=POLICY[o['policy']]))
                ok = r is not None and r.accepted
                checks.append((f"submit {o['tables']}", ok, r and r.message))
                if ok:
                    order_ids.update(zip(o['tables'], r.order_ids))
            # ---- play
            pending = {}                       # action index -> due sim time
            fired = set()
            confirmed = set()
            t0 = self.now()
            exp = sc['expect']

            def step():
                st = self.status
                for i, a in enumerate(sc['actions']):
                    if i in fired or i in pending:
                        continue
                    if st.robot_state == a['when']['state'] and \
                            st.stop_location == a['when']['location']:
                        pending[i] = self.now() + a.get('delay', 0.0)
                for i, due in sorted(pending.items()):
                    if self.now() >= due:
                        del pending[i]
                        fired.add(i)
                        calls.append(self._act(sc['actions'][i], order_ids))
                if st.robot_state == ButlerStatus.STATE_WAITING and \
                        st.stop_location in sc['confirm_at'] and not pending:
                    key = (st.batch_id, st.stop_location, st.wait_type)
                    if key not in confirmed:
                        confirmed.add(key)
                        r = self.call(self.confirm, Confirm.Request(
                            type=st.wait_type, batch_id=st.batch_id,
                            location=st.stop_location))
                        calls.append(dict(what=f'confirm {st.stop_location}',
                                          expect='ACCEPTED',
                                          got=CONFIRM_CODE.get(r.code) if r else 'NO_REPLY'))

            def done():
                st = self.status
                if self.now() - t0 < 1.0 or st.robot_state != exp['end_state']:
                    return False
                if exp['end_state'] == 'IDLE' and st.batch_id:
                    return False
                return not self.active_goals() and not pending

            def bounded():                     # react only within the sim-time budget
                if self.now() - t0 < sc['timeout_sec']:
                    step()

            finished = self.spin_until(
                lambda: done() or self.now() - t0 > sc['timeout_sec'],
                timeout=sc['timeout_sec'] * 3, step=bounded) and done()
            self.spin_for(1.0)                 # let the last status / goal state land
            checks.append(('finished in time', finished,
                           f'{self.now() - t0:.1f} s sim'))
            manager.log.flush()
            checks += self._evaluate(sc, locations, fired, manager.log.name)
            if snapshot_dir and self.image is not None and self.image.encoding == 'rgb8':
                save_png(os.path.join(snapshot_dir, f"{sc['id']}.png"), self.image)
        finally:
            manager.stop()
        for c in calls:
            checks.append((c['what'], c['got'] == c['expect'],
                           f"expected {c['expect']}, got {c['got']}"))
        return self._result(sc, checks, calls, t_wall)

    def _act(self, a, order_ids):
        st = self.status
        if a['do'] == 'cancel':
            r = self.call(self.cancel, CancelOrder.Request(order_id=order_ids[a['table']]))
            return dict(what=f"cancel {a['table']} ({a['when']['state'].lower()} "
                             f"{a['when']['location']})",
                        expect=a.get('expect', 'ACCEPTED'),
                        got=CANCEL_CODE.get(r.code) if r else 'NO_REPLY')
        req = Confirm.Request(
            type=CONFIRM_TYPE[a['type']] if 'type' in a else st.wait_type,
            batch_id=a.get('batch_id', st.batch_id),
            location=a.get('location', st.stop_location))
        r = self.call(self.confirm, req)
        return dict(what=f'confirm type={req.type} batch={req.batch_id} '
                         f'location={req.location} ({st.robot_state.lower()} '
                         f'{st.stop_location})',
                    expect=a.get('expect', 'ACCEPTED'),
                    got=CONFIRM_CODE.get(r.code) if r else 'NO_REPLY')

    def _evaluate(self, sc, locations, fired, manager_log):
        exp, st, checks = sc['expect'], self.status, []
        add = checks.append
        goals = [loc for loc, _ in self.butler_goals]
        nav = list(self.nav_goals.values())
        results = [NAV_RESULT.get(s, f'ACTIVE({s})') for s, _ in nav]
        add(('Nav2 goals (location)', goals == exp['goals'],
             f'expected {exp["goals"]}, got {goals}'))
        add(('one Nav2 goal per manager goal', len(nav) == len(goals),
             f'{len(nav)} Nav2 goals, {len(goals)} manager goals'))
        want = _expected_results(exp)
        match = len(results) == len(want) and all(
            g == w or (w == PREEMPTED and g in ('CANCELED', 'ABORTED'))
            for g, w in zip(results, want))
        add(('Nav2 goal results', match, f'expected {want}, got {results}'))
        with open(manager_log) as f:
            preempts = f.read().count('pre-empting ')
        add(('goal pre-emptions sent by the manager', preempts == len(exp['preempted']),
             f'expected {len(exp["preempted"])}, logged {preempts}'))
        # physical arrivals
        route, worst = ['home'], (0.0, 0.0)
        for (s, pose), goal in zip(nav, goals):
            if s != GoalStatus.STATUS_SUCCEEDED:
                continue
            if pose is None:
                route.append('?')
                continue
            name, d, a = min(((n, math.hypot(pose[0] - p[0], pose[1] - p[1]),
                               _angle(pose[2], p[2])) for n, p in locations.items()),
                             key=lambda x: x[1])
            route.append(name if d <= POS_TOL and a <= YAW_TOL else f'{name}?')
            worst = (max(worst[0], d), max(worst[1], a))
        add(('route (physically reached)', route == exp['route'],
             f'expected {exp["route"]}, got {route}'))
        add(('stop accuracy', worst[0] <= POS_TOL and worst[1] <= YAW_TOL,
             f'worst {worst[0]:.3f} m / {worst[1]:.3f} rad (bounds {POS_TOL} / {YAW_TOL})'))
        # orders
        by_table = {o.table: o for o in st.orders}
        for table, (s, food, reason) in exp['orders'].items():
            o = by_table.get(table)
            got = (NAME.get(o.status), FOOD_NAME.get(o.food), REASON_NAME.get(o.reason)) \
                if o else None
            add((f'order {table}', got == (s, food, reason),
                 f'expected {[s, food, reason]}, got {list(got) if got else None}'))
        add(('final robot state', st.robot_state == exp['end_state']
             and (exp['end_state'] != 'IDLE' or st.batch_id == ''),
             f'expected {exp["end_state"]}, got {st.robot_state} batch={st.batch_id!r}'))
        add(('all scripted actions fired', len(fired) == len(sc['actions']),
             f'{len(fired)}/{len(sc["actions"])}'))
        add(('status invariants', not self.violations,
             '; '.join(sorted(set(self.violations))) or f'{self.statuses} messages OK'))
        return checks

    def _result(self, sc, checks, calls, t_wall):
        return dict(id=sc['id'], title=sc.get('title', ''),
                    passed=all(ok for _, ok, _ in checks),
                    wall_sec=round(time.monotonic() - t_wall, 1),
                    goals=[dict(location=g, attempt=a) for g, a in self.butler_goals],
                    nav_results=[NAV_RESULT.get(s, str(s)) for s, _ in self.nav_goals.values()],
                    arrival_poses=[None if p is None else [round(v, 3) for v in p]
                                   for _, p in self.nav_goals.values()],
                    checks=[dict(name=n, ok=ok, detail=str(d)) for n, ok, d in checks])


PREEMPTED = 'PREEMPTED'


def _expected_results(exp):
    """Expected Nav2 result per goal: the n-th occurrence of a location in
    ``preempted`` / ``nav_failed`` marks its n-th occurrence in ``goals``.

    A pre-empted goal may end CANCELED or ABORTED: the manager sends the cancel
    and the next goal back to back, and Nav2 Humble's bt_navigator aborts the
    running goal when the new goal reaches it first ("goal preemption")."""
    left = {PREEMPTED: list(exp['preempted']), 'ABORTED': list(exp['nav_failed'])}
    out = []
    for g in exp['goals']:
        for result, pool in left.items():
            if g in pool:
                pool.remove(g)
                out.append(result)
                break
        else:
            out.append('SUCCEEDED')
    return out


def manager_locations(overrides):
    """Poses the manager uses: café file + scenario overrides."""
    path = os.path.join(get_package_share_directory('butler_sim'), 'config',
                        'butler_cafe.yaml')
    with open(path) as f:
        locs = yaml.safe_load(f)['butler_manager']['ros__parameters']['locations']
    for k, v in overrides.items():
        if k.startswith('locations.'):
            locs[k.split('.', 1)[1]] = v
    return locs


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('--scenarios', default=os.path.join(
        get_package_share_directory('butler_sim'), 'scenarios', 'scenarios.yaml'))
    ap.add_argument('--only', default='', help='comma-separated scenario ids')
    ap.add_argument('--repeat', type=int, default=1)
    ap.add_argument('--report', default='', help='write a JSON report here')
    ap.add_argument('--snapshots', default='', help='save an overhead PNG per scenario')
    ap.add_argument('--logs', default='', help='directory for manager logs')
    args = ap.parse_args(rclpy.utilities.remove_ros_args(sys.argv)[1:])

    _, scenarios = load_scenarios(args.scenarios)
    if args.only:
        wanted = args.only.split(',')
        unknown = set(wanted) - {s['id'] for s in scenarios}
        if unknown:
            raise SystemExit(f'unknown scenario ids: {sorted(unknown)}')
        scenarios = [s for s in scenarios if s['id'] in wanted]
    log_dir = args.logs or tempfile.mkdtemp(prefix='butler_scenarios_')
    os.makedirs(log_dir, exist_ok=True)
    if args.snapshots:
        os.makedirs(args.snapshots, exist_ok=True)

    rclpy.init()
    runner = Runner()
    results = []
    try:
        if not runner.wait_for_sim():
            print('FAIL: navigate_to_pose server or map->base_footprint TF not available')
            return 1
        for rep in range(args.repeat):
            for sc in scenarios:
                runner.get_logger().info(f"=== {sc['id']}: {sc.get('title', '')}")
                res = runner.run(sc, manager_locations(sc['config']), log_dir,
                                 args.snapshots)
                res['repeat'] = rep + 1
                results.append(res)
                print(f"{'PASS' if res['passed'] else 'FAIL'} {sc['id']:9s} "
                      f"({res['wall_sec']:.0f} s)  goals="
                      f"{[g['location'] for g in res['goals']]} "
                      f"results={res['nav_results']}", flush=True)
                for c in res['checks']:
                    if not c['ok']:
                        print(f"    x {c['name']}: {c['detail']}", flush=True)
    finally:
        runner.destroy_node()
        rclpy.shutdown()
    passed = sum(r['passed'] for r in results)
    print(f'SUMMARY {passed}/{len(results)} scenario runs passed (manager logs: {log_dir})')
    if args.report:
        with open(args.report, 'w') as f:
            json.dump(results, f, indent=2)
    return 0 if results and passed == len(results) else 1


if __name__ == '__main__':
    sys.exit(main())
