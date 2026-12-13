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

"""Confirmation correlation and stale-event protection (§5.3, E4-E7, E9)."""

import pytest

from butler_robot.core import (
    ConfirmCode as C, ConfirmType as T, FailReason as R, FoodState as F,
    MissionConfig, OrderStatus as S, PublishStatus, ReturnPolicy, RobotState)
from harness import SimWorld

VIA = ReturnPolicy.VIA_KITCHEN


def _sim(**cfg):
    cfg.setdefault('batch_window_sec', 0.0)
    return SimWorld(MissionConfig(**cfg))


def _assert_rejected_without_effect(sim, code, **kwargs):
    """A rejected confirmation must change nothing (no status publish)."""
    before = sim.m.status()
    n_status = len(sim.statuses)
    r = sim.confirm(**kwargs)
    assert (r.accepted, r.code) == (False, code)
    assert sim.m.status() == before
    assert len(sim.statuses) == n_status


def test_e4_late_kitchen_confirmation_after_timeout():
    sim = _sim()
    sim.submit(['table1'], VIA)
    sim.run_until(sim.heading_to('home'))      # kitchen timed out
    _assert_rejected_without_effect(
        sim, C.NOT_WAITING, type_=T.KITCHEN_LOADED, location='kitchen')
    assert sim.order('table1').status == S.FAILED


def test_e5_late_table1_confirmation_while_waiting_at_table2():
    sim = _sim()
    sim.confirm_at = {'kitchen'}
    sim.submit(['table1', 'table2'], VIA)
    sim.run_until(sim.waiting_at('table2'))        # table1 timed out
    t1 = sim.order('table1').order_id
    _assert_rejected_without_effect(
        sim, C.WRONG_LOCATION, type_=T.TABLE_RECEIVED,
        location='table1', order_ids=[t1])
    # also with the right location string but table1's order id
    _assert_rejected_without_effect(
        sim, C.UNKNOWN_ORDER, type_=T.TABLE_RECEIVED,
        location='table2', order_ids=[t1])
    assert sim.outcome('table1') == (S.FAILED, F.ON_BOARD, R.TABLE_TIMEOUT)


def test_e6_previous_batch_id_is_stale():
    sim = _sim()
    sim.confirm_at = {'kitchen', 'table1'}
    sim.submit(['table1'])
    sim.run()
    assert sim.m.state == RobotState.IDLE
    sim.confirm_at = set()
    sim.submit(['table2'])
    sim.run_until(sim.waiting_at('kitchen'))
    assert sim.m.batch_id == 'b2'
    for bid in ('b1', '', 'b99'):
        _assert_rejected_without_effect(
            sim, C.STALE_BATCH, type_=T.KITCHEN_LOADED,
            location='kitchen', batch_id=bid)
    assert sim.confirm(T.KITCHEN_LOADED, 'kitchen').accepted


def test_e7_duplicate_and_partial_table_confirmation():
    """Two orders at one table: one window, closes when both are confirmed."""
    sim = _sim()
    sim.confirm_at = {'kitchen'}
    sim.submit(['table1', 'table1'], VIA)
    sim.run_until(sim.waiting_at('table1'))
    o1, o2 = (o.order_id for o in sim.m.book)
    assert sim.m.wait.expected == [o1, o2]
    assert sim.confirm(T.TABLE_RECEIVED, 'table1', [o1]).accepted
    assert sim.m.state == RobotState.WAITING          # o2 still outstanding
    _assert_rejected_without_effect(
        sim, C.DUPLICATE, type_=T.TABLE_RECEIVED, location='table1',
        order_ids=[o1])
    # a list mixing a duplicate and a valid id is rejected as a whole
    _assert_rejected_without_effect(
        sim, C.DUPLICATE, type_=T.TABLE_RECEIVED, location='table1',
        order_ids=[o2, o1])
    assert sim.m.book[o2].status == S.IN_DELIVERY
    assert sim.confirm(T.TABLE_RECEIVED, 'table1').accepted  # empty = rest
    assert sim.m.book[o2].status == S.DELIVERED
    assert sim.m.wait is None


def test_partial_table_confirmation_then_timeout():
    sim = _sim()
    sim.confirm_at = {'kitchen'}
    sim.submit(['table1', 'table1'], VIA)
    sim.run_until(sim.waiting_at('table1'))
    o1, o2 = (o.order_id for o in sim.m.book)
    sim.confirm(T.TABLE_RECEIVED, 'table1', [o1])
    sim.run()
    assert sim.m.book[o1].status == S.DELIVERED
    assert (sim.m.book[o2].status, sim.m.book[o2].food) == (
        S.FAILED, F.RETURNED_TO_KITCHEN)
    assert sim.arrivals == ['home', 'kitchen', 'table1', 'kitchen', 'home']


@pytest.mark.parametrize('type_', [T.TABLE_RECEIVED, T.HOME_UNLOADED,
                                   T.NONE, 99])
def test_wrong_type_at_kitchen(type_):
    sim = _sim()
    sim.submit(['table1'])
    sim.run_until(sim.waiting_at('kitchen'))
    _assert_rejected_without_effect(sim, C.WRONG_TYPE, type_=type_,
                                    location='kitchen')


def test_wrong_location_for_kitchen_confirmation():
    sim = _sim()
    sim.submit(['table1'])
    sim.run_until(sim.waiting_at('kitchen'))
    _assert_rejected_without_effect(sim, C.WRONG_LOCATION,
                                    type_=T.KITCHEN_LOADED, location='table1')


def test_confirmation_while_navigating_is_not_waiting():
    sim = _sim()
    sim.submit(['table1'])
    assert sim.m.state == RobotState.NAVIGATING
    _assert_rejected_without_effect(sim, C.NOT_WAITING,
                                    type_=T.KITCHEN_LOADED, location='kitchen')


def test_e9_partial_kitchen_load_requeues_the_rest():
    """Kitchen loads only o1; o2 goes back to PENDING and forms batch b2."""
    sim = _sim()
    sim.submit(['table1', 'table2'], VIA)
    sim.run_until(sim.waiting_at('kitchen'))
    o1, o2 = (o.order_id for o in sim.m.book)
    r = sim.confirm(T.KITCHEN_LOADED, 'kitchen', [o1])
    assert r.accepted and r.order_ids == (o1,)
    assert sim.m.book[o1].status == S.IN_DELIVERY
    assert (sim.m.book[o2].status, sim.m.book[o2].batch_id) == (S.PENDING, '')
    sim.confirm_at = {'kitchen', 'table1', 'table2'}
    sim.run()
    assert sim.arrivals == ['home', 'kitchen', 'table1', 'home',
                            'kitchen', 'table2', 'home']
    assert sim.m.book[o2].batch_id == 'b2'
    assert all(o.status == S.DELIVERED for o in sim.m.book)


def test_accepted_confirmation_publishes_status():
    sim = _sim()
    sim.submit(['table1'])
    sim.run_until(sim.waiting_at('kitchen'))
    _, cmds = sim.m.confirm(T.KITCHEN_LOADED, sim.m.batch_id, 'kitchen',
                            (), sim.now)
    assert any(isinstance(c, PublishStatus) for c in cmds)


def test_confirm_with_duplicate_ids_in_one_request_is_deduplicated():
    sim = _sim()
    sim.submit(['table1'])
    sim.run_until(sim.waiting_at('kitchen'))
    r = sim.confirm(T.KITCHEN_LOADED, 'kitchen', ['o1', 'o1'])
    assert r.accepted and r.order_ids == ('o1',)


def test_home_unload_requires_home_location():
    sim = _sim()
    sim.confirm_at = {'kitchen'}
    sim.submit(['table1'], ReturnPolicy.DIRECT_HOME)
    sim.run()
    assert sim.m.wait.type == T.HOME_UNLOADED
    _assert_rejected_without_effect(sim, C.WRONG_LOCATION,
                                    type_=T.HOME_UNLOADED, location='kitchen')
    assert sim.confirm(T.HOME_UNLOADED, 'home').accepted
    assert sim.m.state == RobotState.IDLE
