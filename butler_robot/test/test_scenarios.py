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

"""The seven assessment scenarios (design §3.1) plus route-level edge cases.

Each scenario is *data*: configuration, submitted orders, who confirms, what
gets cancelled when, and the expected outcome. One generic runner executes all
of them against the core inside ``SimWorld``; invariants are checked after every
event. (In M3 the same entries move to ``scenarios.yaml`` and are replayed
against the real node.)

Route notation: ``arrivals`` lists the locations actually reached, starting at
home; ``goals`` lists every navigation goal sent (including pre-empted ones);
``preempted`` lists the goals we cancelled ourselves.
"""

from __future__ import annotations

from dataclasses import dataclass, field

import pytest

from butler_robot.core import (
    FailReason as R, FoodState as F, MissionConfig, OrderStatus as S,
    ReturnPolicy as P, RobotState)
from harness import SimWorld

H, K, T1, T2, T3, T4 = 'home', 'kitchen', 'table1', 'table2', 'table3', 'table4'
VIA, DIRECT = P.VIA_KITCHEN, P.DIRECT_HOME

DELIVERED = (S.DELIVERED, F.HANDED_OVER, R.NONE)


@dataclass
class Scenario:
    id: str
    orders: list                          # [(tables, policy), ...] at t=0
    confirm_at: set
    arrivals: list
    final: dict                           # table -> (status, food, reason)
    goals: list | None = None             # default: arrivals[1:]
    preempted: list = field(default_factory=list)
    cancel_when_heading_to: dict = field(default_factory=dict)  # loc->table
    config: dict = field(default_factory=dict)
    end_state: RobotState = RobotState.IDLE


SCENARIOS = [
    # S1: no confirmations at all; arrival synthesises them (§3.2 A1).
    Scenario('S1', [([T1], P.DEFAULT)], set(),
             [H, K, T1, H], {T1: DELIVERED},
             config=dict(require_kitchen_confirmation=False,
                         require_table_confirmation=False)),
    # S2, kitchen side: nobody loads the food -> home. Same under any policy.
    Scenario('S2K', [([T1], DIRECT)], set(),
             [H, K, H], {T1: (S.FAILED, F.NOT_LOADED, R.KITCHEN_TIMEOUT)}),
    # S2, table side: DIRECT_HOME policy -> table -> home, operator unloads.
    Scenario('S2T', [([T1], DIRECT)], {K, H},
             [H, K, T1, H],
             {T1: (S.FAILED, F.UNLOADED_AT_HOME, R.TABLE_TIMEOUT)}),
    # S3a: no kitchen confirmation -> home.
    Scenario('S3A', [([T1], VIA)], set(),
             [H, K, H], {T1: (S.FAILED, F.NOT_LOADED, R.KITCHEN_TIMEOUT)}),
    # S3b: kitchen confirms, table does not -> kitchen -> home.
    Scenario('S3B', [([T1], VIA)], {K},
             [H, K, T1, K, H],
             {T1: (S.FAILED, F.RETURNED_TO_KITCHEN, R.TABLE_TIMEOUT)}),
    # S4a: cancelled on the way to the kitchen -> pre-empt -> home.
    Scenario('S4A', [([T1], VIA)], {K, T1},
             [H, H], {T1: (S.CANCELLED, F.NOT_LOADED, R.NONE)},
             goals=[K, H], preempted=[K], cancel_when_heading_to={K: T1}),
    # S4b: cancelled on the way to the table -> pre-empt -> kitchen -> home.
    Scenario('S4B', [([T1], VIA)], {K, T1},
             [H, K, K, H],
             {T1: (S.CANCELLED, F.RETURNED_TO_KITCHEN, R.NONE)},
             goals=[K, T1, K, H], preempted=[T1],
             cancel_when_heading_to={T1: T1}),
    # S5: several tables, all confirmed.
    Scenario('S5', [([T1, T2, T3], P.DEFAULT)], {K, T1, T2, T3},
             [H, K, T1, T2, T3, H], {T1: DELIVERED, T2: DELIVERED,
                                     T3: DELIVERED}),
    # S6: table1 does not confirm -> skipped, food back to the kitchen.
    Scenario('S6', [([T1, T2, T3], VIA)], {K, T2, T3},
             [H, K, T1, T2, T3, K, H],
             {T1: (S.FAILED, F.RETURNED_TO_KITCHEN, R.TABLE_TIMEOUT),
              T2: DELIVERED, T3: DELIVERED}),
    # S7: table2 cancelled after pickup (while driving to table1). Target is
    # unchanged, so there is NO pre-emption; table2 is simply skipped.
    Scenario('S7', [([T1, T2, T3], VIA)], {K, T1, T2, T3},
             [H, K, T1, T3, K, H],
             {T1: DELIVERED, T3: DELIVERED,
              T2: (S.CANCELLED, F.RETURNED_TO_KITCHEN, R.NONE)},
             cancel_when_heading_to={T1: T2}),

    # ---- route-level edge cases ------------------------------------------
    # E8: S7 variant, cancelled BEFORE pickup: food never loaded -> no return.
    Scenario('E8', [([T1, T2, T3], VIA)], {K, T1, T2, T3},
             [H, K, T1, T3, H],
             {T1: DELIVERED, T3: DELIVERED,
              T2: (S.CANCELLED, F.NOT_LOADED, R.NONE)},
             cancel_when_heading_to={K: T2}),
    # S4b with DIRECT_HOME: cancelled food goes home for the operator.
    Scenario('S4B-direct', [([T1], DIRECT)], {K, T1, H},
             [H, K, H],
             {T1: (S.CANCELLED, F.UNLOADED_AT_HOME, R.NONE)},
             goals=[K, T1, H], preempted=[T1],
             cancel_when_heading_to={T1: T1}),
    # S6 with DIRECT_HOME: unconfirmed food goes home, not to the kitchen.
    Scenario('S6-direct', [([T1, T2, T3], DIRECT)], {K, T2, T3, H},
             [H, K, T1, T2, T3, H],
             {T1: (S.FAILED, F.UNLOADED_AT_HOME, R.TABLE_TIMEOUT),
              T2: DELIVERED, T3: DELIVERED}),
    # E18: mixed policies in one batch -> kitchen for the VIA_KITCHEN food
    # only; the DIRECT_HOME food stays on board and is unloaded at home.
    Scenario('E18', [([T1], VIA), ([T2], DIRECT)], {K, H},
             [H, K, T1, T2, K, H],
             {T1: (S.FAILED, F.RETURNED_TO_KITCHEN, R.TABLE_TIMEOUT),
              T2: (S.FAILED, F.UNLOADED_AT_HOME, R.TABLE_TIMEOUT)}),
    # E19: auto_unload_at_home for unattended demos: no operator needed.
    Scenario('E19', [([T1], DIRECT)], {K},
             [H, K, T1, H],
             {T1: (S.FAILED, F.UNLOADED_AT_HOME, R.TABLE_TIMEOUT)},
             config=dict(auto_unload_at_home=True)),
    # S2T without an operator: robot holds at home, food still on board.
    Scenario('S2T-no-operator', [([T1], DIRECT)], {K},
             [H, K, T1, H],
             {T1: (S.FAILED, F.ON_BOARD, R.TABLE_TIMEOUT)},
             end_state=RobotState.WAITING),
    # FIFO visiting order follows submission order, not table names.
    Scenario('FIFO', [([T3, T1], P.DEFAULT)], {K, T1, T3},
             [H, K, T3, T1, H], {T1: DELIVERED, T3: DELIVERED}),
    # GEN: a fourth table exists only in configuration.
    Scenario('GEN', [([T1, T4, T2], P.DEFAULT)], {K, T1, T2, T4},
             [H, K, T1, T4, T2, H],
             {T1: DELIVERED, T2: DELIVERED, T4: DELIVERED},
             config=dict(tables=(T1, T2, T3, T4))),
]


def run_scenario(sc: Scenario) -> SimWorld:
    sim = SimWorld(MissionConfig(**sc.config), confirm_at=sc.confirm_at)
    for loc, table in sc.cancel_when_heading_to.items():
        sim.on_navigate[loc] = (lambda t=table: sim.cancel_table(t))
    for tables, policy in sc.orders:
        assert sim.submit(tables, policy).accepted
    return sim.run()


@pytest.mark.parametrize('sc', SCENARIOS, ids=[s.id for s in SCENARIOS])
def test_scenario(sc: Scenario):
    sim = run_scenario(sc)
    assert sim.arrivals == sc.arrivals
    assert sim.goals == (sc.goals if sc.goals is not None else sc.arrivals[1:])
    assert sim.preempted == sc.preempted
    for table, expected in sc.final.items():
        assert sim.outcome(table) == expected, table
    assert sim.m.state == sc.end_state
    assert sim.m.location == 'home'
    if sc.end_state == RobotState.IDLE:
        assert sim.m.batch_id == ''
        assert sim.m.book.cargo() == []        # never idle with food on board


def test_s2t_operator_flag_and_message():
    """Food brought home is neither delivered nor returned: operator needed."""
    sim = run_scenario(next(s for s in SCENARIOS
                            if s.id == 'S2T-no-operator'))
    st = sim.status
    assert st.operator_action_required
    assert st.wait_deadline is None            # no timeout for home unload
    assert 'o1' in st.message
    # the operator finally unloads -> batch closes
    assert sim.confirm_current().accepted
    assert sim.m.state == RobotState.IDLE
    assert sim.outcome(T1) == (S.FAILED, F.UNLOADED_AT_HOME, R.TABLE_TIMEOUT)


def test_s7_cancel_sends_no_goal_cancel():
    """S7: cancelling a non-target table must not churn the current goal."""
    sim = run_scenario(next(s for s in SCENARIOS if s.id == 'S7'))
    assert sim.preempted == []
    assert len(sim.goals) == len(set(sim.seqs)) == 5


def test_s4a_cancel_preempts_before_arrival():
    """S4a: the kitchen goal is cancelled and HOME is sent in the same step."""
    sim = run_scenario(next(s for s in SCENARIOS if s.id == 'S4A'))
    names = [type(c).__name__ for c in sim.commands]
    i = names.index('CancelNav')
    assert names[i + 1:i + 3] == ['CancelTimer', 'Navigate']


def test_timeouts_use_configured_durations():
    """S3b timeline: kitchen waits are bounded by kitchen_timeout_sec etc."""
    cfg = MissionConfig(table_timeout_sec=7.0, batch_window_sec=0.0)
    sim = SimWorld(cfg, confirm_at={K}, travel_time=10.0, confirm_delay=2.0)
    sim.submit([T1], VIA)
    sim.run()
    # 0 -> kitchen at 10, confirm at 12, table1 at 22, timeout at 29,
    # kitchen at 39, home at 49.
    assert sim.arrivals == [H, K, T1, K, H]
    assert sim.arrival_times == pytest.approx([0.0, 10.0, 22.0, 39.0, 49.0])


def test_e18_mixed_policy_kitchen_unloads_only_via_kitchen_food():
    """Regression: visiting the kitchen must not unload DIRECT_HOME food."""
    sim = SimWorld(MissionConfig(), confirm_at={K})
    sim.submit([T1], VIA)                        # order A
    sim.submit([T2], DIRECT)                     # order B, same batch
    sim.run_until(lambda: sim.arrivals[-2:] == [T2, K])   # kitchen return
    a, b = sim.order(T1), sim.order(T2)
    assert a.batch_id == b.batch_id == 'b1'               # same batch
    assert sim.outcome(T1)[1] == F.RETURNED_TO_KITCHEN
    assert sim.outcome(T2)[1] == F.ON_BOARD               # B stays on board
    assert sim.heading_to(H)()
    sim.run()
    assert sim.arrivals == [H, K, T1, T2, K, H]
    assert sim.m.state == RobotState.WAITING              # operator unload
    assert sim.m.wait.expected == [b.order_id]
    assert sim.status.operator_action_required
    assert sim.confirm_current().accepted
    assert sim.outcome(T1) == (S.FAILED, F.RETURNED_TO_KITCHEN,
                               R.TABLE_TIMEOUT)
    assert sim.outcome(T2) == (S.FAILED, F.UNLOADED_AT_HOME, R.TABLE_TIMEOUT)
    assert sim.m.state == RobotState.IDLE
