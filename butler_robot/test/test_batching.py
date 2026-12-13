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

"""Order submission, batching and tray capacity (§13, E10, E11, E12)."""

import pytest

from butler_robot.core import (
    CancelNav, CancelTimer, MissionConfig, OrderStatus as S,
    ReturnPolicy as P,
    RobotState, StartTimer, SubmitCode, TimerKind)
from harness import SimWorld

ALL = {'kitchen', 'table1', 'table2', 'table3'}


@pytest.mark.parametrize('tables,policy,code', [
    ([], P.DEFAULT, SubmitCode.EMPTY_REQUEST),
    (['table9'], P.DEFAULT, SubmitCode.UNKNOWN_TABLE),
    (['table1', 'kitchen'], P.DEFAULT, SubmitCode.UNKNOWN_TABLE),
    (['table1'], 7, SubmitCode.INVALID_POLICY),
])
def test_e11_invalid_requests_are_rejected_atomically(tables, policy, code):
    sim = SimWorld()
    r = sim.submit(tables, policy)
    assert (r.accepted, r.code, r.order_ids) == (False, code, ())
    assert len(sim.m.book) == 0                  # all or none
    assert sim.m.state == RobotState.IDLE
    assert sim.statuses == []                    # nothing changed


def test_policy_is_resolved_and_stored_per_order():
    sim = SimWorld(MissionConfig(default_return_policy=P.DIRECT_HOME))
    sim.submit(['table1'])                       # DEFAULT -> config default
    sim.submit(['table2'], P.VIA_KITCHEN)        # explicit
    assert sim.m.book['o1'].return_policy == P.DIRECT_HOME
    assert sim.m.book['o2'].return_policy == P.VIA_KITCHEN


def test_batch_window_collects_orders_then_leaves():
    sim = SimWorld(MissionConfig(batch_window_sec=3.0), confirm_at=ALL)
    r = sim.submit(['table2'])
    assert r.accepted and r.order_ids == ('o1',)
    assert sim.m.state == RobotState.BATCHING
    assert StartTimer(TimerKind.BATCH_WINDOW, 1, 3.0) in sim.commands
    sim.at(1.0, lambda: sim.submit(['table1']))  # inside the window
    sim.run()
    assert sim.arrivals == ['home', 'kitchen', 'table2', 'table1', 'home']
    assert {o.batch_id for o in sim.m.book} == {'b1'}


def test_zero_batch_window_leaves_immediately():
    sim = SimWorld(MissionConfig(batch_window_sec=0.0))
    sim.submit(['table1'])
    assert sim.m.state == RobotState.NAVIGATING
    assert sim.goals == ['kitchen']


def test_e12_full_tray_leaves_without_waiting_for_the_window():
    sim = SimWorld(MissionConfig(tray_capacity=2, batch_window_sec=30.0),
                   confirm_at=ALL)
    sim.submit(['table1', 'table2', 'table3'])
    assert sim.m.state == RobotState.NAVIGATING          # left at t=0
    assert [o.status for o in sim.m.book] == [S.ASSIGNED, S.ASSIGNED,
                                              S.PENDING]
    sim.run()
    # table3 forms the next batch as soon as the robot is home again
    assert sim.arrivals == ['home', 'kitchen', 'table1', 'table2', 'home',
                            'kitchen', 'table3', 'home']
    assert [o.batch_id for o in sim.m.book] == ['b1', 'b1', 'b2']
    assert max(len([o for o in st.orders if o.food == 1])
               for st in sim.statuses) == 2


def test_e10_order_joins_before_pickup_without_preemption():
    sim = SimWorld(MissionConfig(batch_window_sec=0.0), confirm_at=ALL)
    sim.submit(['table1'])
    sim.at(2.0, lambda: sim.submit(['table2']))          # driving to kitchen
    sim.run_until(sim.waiting_at('kitchen'))
    assert sim.m.book['o2'].status == S.ASSIGNED
    assert sim.m.wait.expected == ['o1', 'o2']
    assert not any(isinstance(c, CancelNav) for c in sim.commands)
    sim.run()
    assert sim.arrivals == ['home', 'kitchen', 'table1', 'table2', 'home']


def test_e10_order_joins_while_waiting_at_kitchen():
    sim = SimWorld(MissionConfig(batch_window_sec=0.0))
    sim.submit(['table1'])
    sim.run_until(sim.waiting_at('kitchen'))
    sim.submit(['table3'])
    assert sim.m.wait.expected == ['o1', 'o2']


def test_e10_join_respects_tray_capacity():
    sim = SimWorld(MissionConfig(batch_window_sec=0.0, tray_capacity=2))
    sim.submit(['table1'])
    sim.run_until(sim.waiting_at('kitchen'))
    sim.submit(['table2', 'table3'])
    assert [o.status for o in sim.m.book] == [S.ASSIGNED, S.ASSIGNED,
                                              S.PENDING]
    assert sim.m.wait.expected == ['o1', 'o2']


def test_e10_order_after_pickup_waits_for_next_batch():
    sim = SimWorld(MissionConfig(batch_window_sec=0.0), confirm_at=ALL)
    sim.submit(['table1'])
    sim.run_until(sim.heading_to('table1'))
    sim.submit(['table2'])
    assert sim.m.book['o2'].status == S.PENDING
    sim.run()
    assert sim.arrivals == ['home', 'kitchen', 'table1', 'home',
                            'kitchen', 'table2', 'home']
    assert [o.batch_id for o in sim.m.book] == ['b1', 'b2']


def test_orders_during_home_unload_wait_for_the_operator():
    """Food must never stay on a robot that starts a new batch (§10)."""
    sim = SimWorld(MissionConfig(batch_window_sec=0.0), confirm_at={'kitchen'})
    sim.submit(['table1'], P.DIRECT_HOME)
    sim.run()
    assert sim.m.wait.location == 'home'
    sim.submit(['table2'])
    assert sim.m.state == RobotState.WAITING
    assert sim.m.book['o2'].status == S.PENDING
    sim.confirm_current()                     # operator unloads
    assert sim.m.state == RobotState.NAVIGATING
    assert sim.m.batch_id == 'b2' and sim.goals[-1] == 'kitchen'


def test_sequence_numbers_never_reset_between_batches():
    sim = SimWorld(MissionConfig(batch_window_sec=0.0), confirm_at=ALL)
    sim.submit(['table1'])
    sim.run()
    sim.submit(['table2'])
    sim.run()
    assert sim.seqs == sorted(set(sim.seqs))  # strictly increasing
    assert sim.seqs == [1, 2, 3, 4, 5, 6]


def test_unlimited_capacity_takes_all_pending():
    sim = SimWorld(MissionConfig(batch_window_sec=0.0, tray_capacity=0))
    sim.submit(['table1', 'table2', 'table3', 'table1'])
    assert all(o.status == S.ASSIGNED for o in sim.m.book)


def test_tray_filling_up_during_window_leaves_early():
    sim = SimWorld(MissionConfig(batch_window_sec=10.0, tray_capacity=2))
    sim.submit(['table1'])
    assert sim.m.state == RobotState.BATCHING
    sim.submit(['table2'])                       # tray now full
    assert sim.m.state == RobotState.NAVIGATING
    assert CancelTimer(TimerKind.BATCH_WINDOW) in sim.commands
