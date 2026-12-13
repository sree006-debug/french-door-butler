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

"""INT level (design §16): the real ROS nodes over DDS.

``butler_manager`` (ButlerNode), ``fake_nav2`` and a test actor node run in one
process on a SingleThreadedExecutor with a private ROS domain. The actor talks
to the manager only through the public interfaces: the submit / cancel /
confirm / resume services and the ``/butler/status`` topic. Navigation goes
through the real NavigateToPose action.

The scenario entries are the *same objects* as in the CORE tests
(``test_scenarios.SCENARIOS``), with the same expected routes and outcomes.
Invariants are checked on the manager's core after every executor step.

Skipped automatically when ROS 2 is not sourced.
"""

import os
import time

import pytest

rclpy = pytest.importorskip('rclpy')

os.environ.setdefault('ROS_DOMAIN_ID', str(50 + os.getpid() % 50))
os.environ.setdefault('ROS_LOCALHOST_ONLY', '1')

from butler_interfaces.msg import ButlerStatus, Order  # noqa: E402
from butler_interfaces.srv import (  # noqa: E402
    CancelOrder, Confirm, SubmitOrders)
from rclpy.executors import SingleThreadedExecutor  # noqa: E402
from rclpy.node import Node  # noqa: E402
from rclpy.parameter import Parameter  # noqa: E402
from std_srvs.srv import Trigger  # noqa: E402

from butler_robot.butler_node import ButlerNode, STATUS_QOS  # noqa: E402
from butler_robot.core import Log, check_mission  # noqa: E402
from butler_robot.fake_nav2 import FakeNav2  # noqa: E402
from test_scenarios import SCENARIOS  # noqa: E402

LOCATIONS = {
    'home': [0.0, 0.0, 0.0], 'kitchen': [3.0, 2.0, 0.0],
    'table1': [1.5, -1.5, 0.0], 'table2': [3.0, -1.5, 0.0],
    'table3': [4.5, -1.5, 0.0], 'table4': [6.0, -1.5, 0.0],
}
# Fast timing; ratios as in the CORE harness (timeouts >> travel time).
FAST = dict(batch_window_sec=0.1, kitchen_timeout_sec=0.8,
            table_timeout_sec=0.8, nav_goal_timeout_sec=10.0)
TRAVEL = 0.25
FINISHED = (Order.DELIVERED, Order.CANCELLED, Order.FAILED)


def _param(name, value):
    return Parameter(name, value=value)


class Rig:
    """One ROS context with manager, fake Nav2 and an actor node."""

    def __init__(self, config=None, behaviours=(), with_nav=True):
        self.ctx = rclpy.Context()
        rclpy.init(context=self.ctx)
        cfg = dict(FAST)
        cfg.update(config or {})
        tables = list(cfg.pop('tables', ('table1', 'table2', 'table3')))
        params = [_param('tables', tables)]
        params += [_param(k, v) for k, v in cfg.items()]
        params += [_param(f'locations.{n}', LOCATIONS[n])
                   for n in ['home', 'kitchen'] + tables]
        self.butler = ButlerNode(context=self.ctx, parameter_overrides=params)
        self.butler_logs = []                # texts of the core's Log commands
        execute = self.butler._execute

        def spy(commands):
            self.butler_logs += [c.text for c in commands if isinstance(c, Log)]
            execute(commands)
        self.butler._execute = spy
        self.exec = SingleThreadedExecutor(context=self.ctx)
        self.exec.add_node(self.butler)
        self.nav = None
        if with_nav:
            names = list(LOCATIONS)
            self.nav = FakeNav2(context=self.ctx, parameter_overrides=[
                _param('travel_time_sec', TRAVEL),
                _param('location_names', names),
                _param('behaviours', list(behaviours) or ['']),
            ] + [_param(f'locations.{n}', LOCATIONS[n]) for n in names])
            self.exec.add_node(self.nav)
        self.actor = Node('test_actor', context=self.ctx)
        self.exec.add_node(self.actor)
        self.statuses = []
        self.actor.create_subscription(ButlerStatus, 'butler/status',
                                       self.statuses.append, STATUS_QOS)
        self.cli = {
            'submit': self.actor.create_client(SubmitOrders,
                                               'butler/submit_orders'),
            'cancel': self.actor.create_client(CancelOrder,
                                               'butler/cancel_order'),
            'confirm': self.actor.create_client(Confirm, 'butler/confirm'),
            'resume': self.actor.create_client(Trigger, 'butler/resume'),
        }
        self.spin_until(lambda: all(c.service_is_ready()
                                    for c in self.cli.values())
                        and self.statuses, timeout=10.0)
        if with_nav:
            self.spin_until(self.butler.nav.action_client.server_is_ready,
                            timeout=10.0)

    def close(self):
        self.exec.shutdown()
        for n in (self.actor, self.nav, self.butler):
            if n is not None:
                n.destroy_node()
        rclpy.shutdown(context=self.ctx)

    # ------------------------------------------------------------- driving
    def spin_until(self, cond, timeout=20.0, react=None):
        end = time.monotonic() + timeout
        while not cond():
            if time.monotonic() > end:
                raise AssertionError('timed out; last status: '
                                     f'{self.status and self.status.message}')
            self.exec.spin_once(timeout_sec=0.02)
            problems = check_mission(self.butler.mission)
            assert not problems, problems
            if react is not None:
                react()

    def spin_for(self, seconds, react=None):
        end = time.monotonic() + seconds
        self.spin_until(lambda: time.monotonic() > end, seconds + 5, react)

    def call(self, name, **fields):
        client = self.cli[name]
        request = client.srv_type.Request(**fields)
        future = client.call_async(request)
        self.spin_until(future.done, timeout=5.0)
        return future.result()

    def call_async(self, name, **fields):
        client = self.cli[name]
        return client.call_async(client.srv_type.Request(**fields))

    @property
    def status(self):
        return self.statuses[-1] if self.statuses else None

    def order(self, table):
        return [o for o in self.status.orders if o.table == table][-1]


@pytest.fixture
def rig_factory():
    rigs = []

    def make(**kw):
        rigs.append(Rig(**kw))
        return rigs[-1]
    yield make
    for r in rigs:
        r.close()


# ------------------------------------------------------------ scenarios
class Actor:
    """Plays kitchen, customers and operator from a Scenario entry, reacting
    only to /butler/status (as a real actor would)."""

    def __init__(self, rig, sc):
        self.rig, self.sc = rig, sc
        self.done = set()

    def __call__(self):
        st = self.rig.status
        if st is None:
            return
        loc = st.stop_location
        if st.robot_state == ButlerStatus.STATE_WAITING and \
                loc in self.sc.confirm_at:
            key = ('confirm', st.batch_id, loc, st.wait_type)
            if key not in self.done:
                self.done.add(key)
                self.rig.call_async('confirm', type=st.wait_type,
                                    batch_id=st.batch_id, location=loc)
        if st.robot_state == ButlerStatus.STATE_NAVIGATING and \
                loc in self.sc.cancel_when_heading_to and \
                ('cancel', loc) not in self.done:
            self.done.add(('cancel', loc))
            table = self.sc.cancel_when_heading_to[loc]
            oid = next(o.order_id for o in st.orders
                       if o.table == table and o.status not in FINISHED)
            self.rig.call_async('cancel', order_id=oid)


def _finished(rig, sc):
    st = rig.status
    if st is None or not st.orders or rig.nav._pending:
        return False
    if sc.end_state.value == 'WAITING':
        return st.wait_type == 3            # HOME_UNLOADED
    return (st.robot_state == ButlerStatus.STATE_IDLE
            and all(o.status in FINISHED for o in st.orders))


@pytest.mark.parametrize('sc', SCENARIOS, ids=[s.id for s in SCENARIOS])
def test_scenario_over_ros(rig_factory, sc):
    rig = rig_factory(config=sc.config)
    actor = Actor(rig, sc)
    for tables, policy in sc.orders:
        r = rig.call('submit', tables=tables, return_policy=int(policy))
        assert r.accepted, r.message
    rig.spin_until(lambda: _finished(rig, sc), timeout=30.0, react=actor)
    rig.spin_for(0.3, react=actor)          # nothing else may happen
    assert _finished(rig, sc)

    assert rig.nav.arrivals == sc.arrivals[1:]
    assert rig.nav.goals == (sc.goals if sc.goals is not None
                             else sc.arrivals[1:])
    assert rig.nav.cancels == sc.preempted
    for table, (status, food, reason) in sc.final.items():
        o = rig.order(table)
        assert (o.status, o.food, o.reason) == (status, food, reason), table
    assert rig.status.robot_state == sc.end_state.value


# ------------------------------------------------- interface behaviour
def test_status_is_latched_for_late_subscribers(rig_factory):
    rig = rig_factory()
    late = []
    rig.actor.create_subscription(ButlerStatus, 'butler/status', late.append,
                                  STATUS_QOS)
    rig.spin_until(lambda: late, timeout=5.0)
    assert late[-1].robot_state == ButlerStatus.STATE_IDLE


def test_rejections_carry_srv_codes(rig_factory):
    rig = rig_factory()
    r = rig.call('submit', tables=['table9'], return_policy=0)
    assert (r.accepted, r.code) == (False, SubmitOrders.Response.UNKNOWN_TABLE)
    r = rig.call('submit', tables=[], return_policy=0)
    assert r.code == SubmitOrders.Response.EMPTY_REQUEST
    r = rig.call('submit', tables=['table1'], return_policy=9)
    assert r.code == SubmitOrders.Response.INVALID_POLICY
    r = rig.call('cancel', order_id='o99')
    assert r.code == CancelOrder.Response.UNKNOWN_ORDER
    r = rig.call('submit', tables=['table1', 'table2'], return_policy=0)
    assert r.accepted and list(r.order_ids) == ['o1', 'o2']
    rig.spin_until(lambda: rig.status.robot_state ==
                   ButlerStatus.STATE_WAITING, timeout=5.0)
    r = rig.call('confirm', type=Confirm.Request.KITCHEN_LOADED,
                 batch_id='b0', location='kitchen')
    assert r.code == Confirm.Response.STALE_BATCH
    r = rig.call('confirm', type=Confirm.Request.TABLE_RECEIVED,
                 batch_id='b1', location='kitchen')
    assert r.code == Confirm.Response.WRONG_TYPE
    r = rig.call('confirm', type=Confirm.Request.KITCHEN_LOADED,
                 batch_id='b1', location='table1')
    assert r.code == Confirm.Response.WRONG_LOCATION
    r = rig.call('resume')
    assert not r.success


def test_status_fields_while_waiting(rig_factory):
    rig = rig_factory()
    rig.call('submit', tables=['table2'], return_policy=0)
    rig.spin_until(lambda: rig.status.robot_state ==
                   ButlerStatus.STATE_WAITING, timeout=5.0)
    st = rig.status
    assert (st.batch_id, st.stop_location, st.stop_purpose) == (
        'b1', 'kitchen', ButlerStatus.PURPOSE_PICKUP)
    assert st.wait_type == Confirm.Request.KITCHEN_LOADED
    deadline = st.wait_deadline.sec + st.wait_deadline.nanosec * 1e-9
    stamp = st.stamp.sec + st.stamp.nanosec * 1e-9
    assert 0.0 < deadline - stamp <= FAST['kitchen_timeout_sec'] + 0.05
    o = st.orders[0]
    assert (o.order_id, o.table, o.status, o.food, o.return_policy) == (
        'o1', 'table2', Order.ASSIGNED, Order.FOOD_NOT_LOADED,
        Order.POLICY_VIA_KITCHEN)


# ------------------------------------------------- navigation failures
def test_e1_abort_at_table_over_ros(rig_factory):
    rig = rig_factory(behaviours=['table1:abort', 'table1:abort'])
    sc = Actor(rig, type('S', (), dict(confirm_at={'kitchen', 'table2'},
                                       cancel_when_heading_to={}))())
    rig.call('submit', tables=['table1', 'table2'], return_policy=0)
    rig.spin_until(lambda: rig.status.robot_state == ButlerStatus.STATE_IDLE
                   and rig.status.batch_id == '' and not rig.nav._pending
                   and len(rig.nav.goals) == 6, timeout=20.0, react=sc)
    assert rig.nav.goals == ['kitchen', 'table1', 'table1', 'table2',
                             'kitchen', 'home']
    o = rig.order('table1')
    assert (o.status, o.food, o.reason) == (
        Order.FAILED, Order.FOOD_RETURNED_TO_KITCHEN, Order.REASON_NAV_FAILED)
    assert rig.order('table2').status == Order.DELIVERED


def test_e3_rejected_goal_is_retried_over_ros(rig_factory):
    rig = rig_factory(behaviours=['kitchen:reject'],
                      config=dict(require_kitchen_confirmation=False,
                                  require_table_confirmation=False))
    rig.call('submit', tables=['table3'], return_policy=0)
    rig.spin_until(lambda: rig.nav.arrivals == ['kitchen', 'table3', 'home']
                   and rig.status.robot_state == ButlerStatus.STATE_IDLE,
                   timeout=10.0)
    assert rig.nav.goals == ['kitchen', 'kitchen', 'table3', 'home']
    assert rig.order('table3').status == Order.DELIVERED


def test_e14_watchdog_cancels_hung_goal_and_retries(rig_factory):
    rig = rig_factory(behaviours=['table1:hang', 'table1:hang'],
                      config=dict(nav_goal_timeout_sec=0.6,
                                  require_kitchen_confirmation=False,
                                  require_table_confirmation=False))
    rig.call('submit', tables=['table1'], return_policy=0)
    rig.spin_until(lambda: rig.status.robot_state == ButlerStatus.STATE_IDLE
                   and rig.status.batch_id == '' and not rig.nav._pending
                   and rig.nav.arrivals[-1:] == ['home'], timeout=15.0)
    assert rig.nav.goals == ['kitchen', 'table1', 'table1', 'kitchen', 'home']
    assert rig.nav.cancels == ['table1', 'table1']   # both hung goals
    o = rig.order('table1')
    assert (o.status, o.food, o.reason) == (
        Order.FAILED, Order.FOOD_RETURNED_TO_KITCHEN, Order.REASON_NAV_FAILED)
    # the late CANCELED replies of the abandoned goals were ignored as stale
    stale = [m for m in rig.butler_logs if 'stale nav result' in m]
    assert len(stale) == 2


def test_no_navigation_server_ends_in_error_and_resume(rig_factory):
    # Either the client sees no server (immediate rejection) or, if the DDS
    # graph still lists a server of an earlier test, the goal is lost and the
    # watchdog ends the attempt. Both paths must end in ERROR.
    rig = rig_factory(with_nav=False, config=dict(nav_goal_timeout_sec=0.5))
    rig.call('submit', tables=['table1'], return_policy=0)
    rig.spin_until(lambda: rig.status.robot_state == ButlerStatus.STATE_ERROR,
                   timeout=10.0)
    assert rig.status.operator_action_required
    o = rig.order('table1')
    assert (o.status, o.food, o.reason) == (
        Order.FAILED, Order.FOOD_NOT_LOADED, Order.REASON_NAV_FAILED)
    r = rig.call('resume')
    assert r.success                    # accepted, but home still unreachable
    rig.spin_until(lambda: rig.status.robot_state == ButlerStatus.STATE_ERROR,
                   timeout=10.0)
