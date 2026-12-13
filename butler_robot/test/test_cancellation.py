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

"""Cancellation in every robot state (§6.3, §8.2 rule 4, E11)."""

from butler_robot.core import (
    CancelCode, ConfirmType as T, FoodState as F, MissionConfig, Navigate,
    OrderStatus as S, ReturnPolicy, RobotState, TimerKind)
from harness import SimWorld

VIA = ReturnPolicy.VIA_KITCHEN


def test_e11_cancel_unknown_and_finished_orders():
    sim = SimWorld(MissionConfig(batch_window_sec=0.0),
                   confirm_at={'kitchen', 'table1'})
    r = sim.cancel('o42')
    assert (r.accepted, r.code) == (False, CancelCode.UNKNOWN_ORDER)
    sim.submit(['table1'])
    sim.run()
    r = sim.cancel('o1')                                   # delivered
    assert (r.accepted, r.code) == (False, CancelCode.ALREADY_FINISHED)
    assert sim.order('table1').status == S.DELIVERED


def test_cancel_twice_second_is_already_finished():
    sim = SimWorld()
    sim.submit(['table1'])
    assert sim.cancel('o1').accepted
    r = sim.cancel('o1')
    assert (r.accepted, r.code) == (False, CancelCode.ALREADY_FINISHED)


def test_cancel_all_during_batch_window_returns_to_idle():
    sim = SimWorld()                                       # window 3 s
    sim.submit(['table1', 'table2'])
    assert sim.m.state == RobotState.BATCHING
    sim.cancel('o1')
    assert sim.m.state == RobotState.BATCHING              # o2 still pending
    sim.cancel('o2')
    assert sim.m.state == RobotState.IDLE
    sim.run()
    assert sim.goals == []                                 # never left home
    # the window timer was cancelled; a late expiry is ignored by the core
    cmds = sim.m.on_timer(TimerKind.BATCH_WINDOW, 1, 99.0)
    assert [type(c).__name__ for c in cmds] == ['Log']      # debug only
    assert sim.m.state == RobotState.IDLE


def test_cancel_one_of_two_while_waiting_at_kitchen():
    sim = SimWorld(MissionConfig(batch_window_sec=0.0))
    sim.submit(['table1', 'table2'], VIA)
    sim.run_until(sim.waiting_at('kitchen'))
    sim.cancel('o1')
    assert sim.m.wait.expected == ['o2']                   # window stays open
    assert sim.confirm(T.KITCHEN_LOADED, 'kitchen').accepted
    assert sim.m.book['o1'].food == F.NOT_LOADED           # never loaded
    assert sim.m.book['o2'].status == S.IN_DELIVERY


def test_cancel_last_order_while_waiting_at_kitchen_goes_home():
    sim = SimWorld(MissionConfig(batch_window_sec=0.0))
    sim.submit(['table1'], VIA)
    sim.run_until(sim.waiting_at('kitchen'))
    sim.cancel('o1')
    assert sim.m.wait is None
    sim.run()
    assert sim.arrivals == ['home', 'kitchen', 'home']
    assert sim.m.state == RobotState.IDLE


def test_cancel_while_waiting_at_table_closes_window_and_returns_food():
    sim = SimWorld(MissionConfig(batch_window_sec=0.0), confirm_at={'kitchen'})
    sim.submit(['table1'], VIA)
    sim.run_until(sim.waiting_at('table1'))
    sim.cancel('o1')
    sim.run()
    assert sim.arrivals == ['home', 'kitchen', 'table1', 'kitchen', 'home']
    assert sim.outcome('table1')[:2] == (S.CANCELLED, F.RETURNED_TO_KITCHEN)


def test_cancel_non_target_while_waiting_does_not_leave_early():
    sim = SimWorld(MissionConfig(batch_window_sec=0.0), confirm_at={'kitchen'})
    sim.submit(['table1', 'table2'], VIA)
    sim.run_until(sim.waiting_at('table1'))
    _, cmds = sim.m.cancel_order('o2', sim.now)
    assert not any(isinstance(c, Navigate) for c in cmds)
    assert sim.m.state == RobotState.WAITING and sim.m.wait.location == 'table1'


def test_cancel_pending_order_queued_for_next_batch():
    sim = SimWorld(MissionConfig(batch_window_sec=0.0),
                   confirm_at={'kitchen', 'table1'})
    sim.submit(['table1'])
    sim.run_until(sim.heading_to('table1'))                # after pickup
    sim.submit(['table2'])                                 # queued PENDING
    assert sim.order('table2').status == S.PENDING
    _, cmds = sim.m.cancel_order('o2', sim.now)
    assert not any(isinstance(c, Navigate) for c in cmds)  # no goal churn
    sim.run()
    assert sim.arrivals == ['home', 'kitchen', 'table1', 'home']
    assert sim.m.state == RobotState.IDLE                  # no second batch
