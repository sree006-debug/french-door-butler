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

"""Navigation failures, retries, watchdog and stale replies (§11, E1-E3,
E13-E17). Many tests drive ``Mission`` directly to control every reply."""

from butler_robot.core import (
    CancelNav, CancelTimer, FailReason as R, FoodState as F, Mission,
    MissionConfig, NavOutcome as N, Navigate, OrderStatus as S, Purpose,
    ReturnPolicy, RobotState, StartTimer, TimerKind)
from harness import SimWorld

VIA, DIRECT = ReturnPolicy.VIA_KITCHEN, ReturnPolicy.DIRECT_HOME
ALL = {'kitchen', 'table1', 'table2', 'table3', 'home'}


def _cfg(**kw):
    kw.setdefault('batch_window_sec', 0.0)
    return MissionConfig(**kw)


def _kinds(cmds):
    return [type(c).__name__ for c in cmds if type(c).__name__ != 'Log']


def _started_mission(**kw):
    """A mission that has just sent its first goal (seq 1, to the kitchen)."""
    m = Mission(_cfg(**kw))
    m.submit_orders(['table1'], VIA, now=0.0)
    assert m.active_seq == 1 and m.stop.location == 'kitchen'
    return m


# ---------------------------------------------------------------- failures
def test_e1_abort_at_table_fails_that_table_and_continues():
    sim = SimWorld(_cfg(), confirm_at=ALL,
                   nav_script={'table1': ['abort', 'abort']})
    sim.submit(['table1', 'table2'], VIA)
    sim.run()
    assert sim.goals == ['kitchen', 'table1', 'table1', 'table2', 'kitchen',
                         'home']
    assert sim.outcome('table1') == (S.FAILED, F.RETURNED_TO_KITCHEN,
                                     R.NAV_FAILED)
    assert sim.outcome('table2')[0] == S.DELIVERED


def test_e2_abort_towards_kitchen_pickup_goes_home():
    sim = SimWorld(_cfg(), confirm_at=ALL,
                   nav_script={'kitchen': ['abort', 'abort']})
    sim.submit(['table1'], VIA)
    sim.run()
    assert sim.goals == ['kitchen', 'kitchen', 'home']
    assert sim.outcome('table1') == (S.FAILED, F.NOT_LOADED, R.NAV_FAILED)
    assert sim.m.state == RobotState.IDLE


def test_e3_rejected_goal_is_retried_with_a_new_seq():
    sim = SimWorld(_cfg(), confirm_at=ALL, nav_script={'kitchen': ['reject']})
    sim.submit(['table1'])
    sim.run()
    assert sim.goals == ['kitchen', 'kitchen', 'table1', 'home']
    assert sim.seqs == [1, 2, 3, 4]
    assert sim.outcome('table1')[0] == S.DELIVERED


def test_no_retries_when_nav_max_retries_is_zero():
    sim = SimWorld(_cfg(nav_max_retries=0), confirm_at=ALL,
                   nav_script={'table1': ['abort']})
    sim.submit(['table1'], VIA)
    sim.run()
    assert sim.goals == ['kitchen', 'table1', 'kitchen', 'home']


def test_attempt_counter_in_status():
    m = _started_mission()
    assert m.status().nav_attempt == 1
    m.on_nav_result(1, N.ABORTED, now=5.0)
    assert m.active_seq == 2 and m.status().nav_attempt == 2


def test_e13_kitchen_return_unreachable_goes_home_for_operator():
    sim = SimWorld(_cfg(), confirm_at={'kitchen'},
                   nav_script={'kitchen': ['ok', 'abort', 'abort']})
    sim.submit(['table1'], VIA)
    sim.run()
    assert sim.goals == ['kitchen', 'table1', 'kitchen', 'kitchen', 'home']
    assert sim.m.kitchen_return_failed
    assert sim.m.state == RobotState.WAITING and sim.status.\
        operator_action_required
    sim.confirm_current()
    assert sim.outcome('table1') == (S.FAILED, F.UNLOADED_AT_HOME,
                                     R.TABLE_TIMEOUT)
    assert sim.m.state == RobotState.IDLE
    assert not sim.m.kitchen_return_failed            # reset per batch


def test_e13_home_unreachable_enters_error_until_resume():
    sim = SimWorld(_cfg(), confirm_at=ALL,
                   nav_script={'home': ['abort', 'abort']})
    sim.submit(['table1'])
    sim.run()
    assert sim.m.state == RobotState.ERROR
    assert sim.status.operator_action_required
    assert sim.m.active_seq is None
    # orders still accepted meanwhile, but they wait
    assert sim.submit(['table2']).accepted
    assert sim.order('table2').status == S.PENDING
    assert sim.m.state == RobotState.ERROR
    assert sim.resume().accepted
    sim.run()
    assert sim.arrivals[-4:] == ['home', 'kitchen', 'table2', 'home']
    assert sim.m.state == RobotState.IDLE


def test_resume_outside_error_is_rejected():
    sim = SimWorld()
    assert not sim.resume().accepted


# ---------------------------------------------------------------- watchdog
def test_e14_watchdog_cancels_then_retries_with_new_seq():
    m = _started_mission(nav_goal_timeout_sec=60.0)
    cmds = m.on_timer(TimerKind.NAV_WATCHDOG, 1, now=60.0)
    assert _kinds(cmds)[:4] == ['CancelNav', 'CancelTimer', 'Navigate',
                                'StartTimer']
    assert CancelNav(1) in cmds
    assert Navigate(2, 'kitchen', Purpose.PICKUP) in cmds
    assert StartTimer(TimerKind.NAV_WATCHDOG, 2, 60.0) in cmds
    assert m.active_seq == 2


def test_e14_hanging_goal_end_to_end():
    sim = SimWorld(_cfg(nav_goal_timeout_sec=50.0), confirm_at=ALL,
                   nav_script={'table1': ['hang', 'hang']})
    sim.submit(['table1', 'table2'], VIA)
    sim.run()
    assert sim.goals == ['kitchen', 'table1', 'table1', 'table2', 'kitchen',
                         'home']
    assert sim.preempted == ['table1', 'table1']    # both hung goals cancelled
    assert sim.outcome('table1')[2] == R.NAV_FAILED


def test_watchdog_firing_early_or_with_old_token_is_ignored():
    m = _started_mission(nav_goal_timeout_sec=60.0)
    before = m.status()
    assert _kinds(m.on_timer(TimerKind.NAV_WATCHDOG, 1, now=59.0)) == []
    assert _kinds(m.on_timer(TimerKind.NAV_WATCHDOG, 0, now=99.0)) == []
    assert m.status() == before and m.active_seq == 1


def test_watchdog_disabled_with_zero_timeout():
    m = Mission(_cfg(nav_goal_timeout_sec=0.0))
    _, cmds = m.submit_orders(['table1'], now=0.0)
    assert not any(isinstance(c, StartTimer) for c in cmds)
    assert not any(isinstance(c, CancelTimer) for c in
                   m.on_nav_result(1, N.SUCCEEDED, now=1.0))


# ---------------------------------------------------------- stale replies
def test_e15_late_result_of_timed_out_goal_is_ignored():
    m = _started_mission(nav_goal_timeout_sec=60.0)
    m.on_timer(TimerKind.NAV_WATCHDOG, 1, now=60.0)       # seq 2 now current
    before = m.status()
    assert _kinds(m.on_nav_result(1, N.SUCCEEDED, now=61.0)) == []
    assert m.status() == before
    assert m.location is None                            # no phantom arrival


def test_e15_late_result_of_preempted_goal_is_ignored():
    m = _started_mission()
    m.cancel_order('o1', now=2.0)                        # pre-empt -> home
    assert m.active_seq == 2 and m.stop.location == 'home'
    before = m.status()
    for outcome in N:
        assert _kinds(m.on_nav_result(1, outcome, now=3.0)) == []
    assert m.status() == before


def test_e16_goal_accepted_after_it_was_abandoned_is_cancelled():
    m = _started_mission(nav_goal_timeout_sec=60.0)
    m.on_timer(TimerKind.NAV_WATCHDOG, 1, now=60.0)
    cmds = m.on_nav_goal_response(1, accepted=True, now=61.0)
    assert _kinds(cmds) == ['CancelNav'] and CancelNav(1) in cmds
    assert m.active_seq == 2
    # a late *rejection* of an abandoned goal needs nothing
    assert _kinds(m.on_nav_goal_response(1, accepted=False, now=62.0)) == []


def test_e17_external_cancel_of_current_goal_counts_as_failure():
    m = _started_mission()
    cmds = m.on_nav_result(1, N.CANCELED, now=4.0)
    assert Navigate(2, 'kitchen', Purpose.PICKUP) in cmds   # retried
    assert CancelNav(1) not in cmds        # it is already cancelled


def test_future_seq_is_ignored():
    m = _started_mission()
    assert _kinds(m.on_nav_result(7, N.SUCCEEDED, now=1.0)) == []
    assert m.active_seq == 1


def test_stale_wait_timer_is_ignored():
    m = _started_mission()
    m.on_nav_result(1, N.SUCCEEDED, now=10.0)            # waiting at kitchen
    token = m.wait.token
    m.confirm(1, m.batch_id, 'kitchen', now=12.0)        # window closed
    assert _kinds(m.on_timer(TimerKind.WAIT, token, now=40.0)) == []
    assert m.book['o1'].status == S.IN_DELIVERY


def test_wait_timer_before_deadline_is_ignored():
    m = _started_mission(kitchen_timeout_sec=30.0)
    m.on_nav_result(1, N.SUCCEEDED, now=10.0)
    assert m.wait.deadline == 40.0
    assert _kinds(m.on_timer(TimerKind.WAIT, m.wait.token, now=39.0)) == []
    assert m.state == RobotState.WAITING


def test_direct_home_cargo_and_watchdog_both_ok():
    """Sanity: DIRECT_HOME food survives a retried HOME leg."""
    sim = SimWorld(_cfg(), confirm_at={'kitchen', 'home'},
                   nav_script={'home': ['abort']})
    sim.submit(['table1'], DIRECT)
    sim.run()
    assert sim.goals == ['kitchen', 'table1', 'home', 'home']
    assert sim.outcome('table1')[1] == F.UNLOADED_AT_HOME
