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

"""OrderBook: guarded transitions and the status/food separation (§6)."""

import pytest

from butler_robot.core import (
    FailReason, FoodState as F, OrderBook, OrderStatus as S, ReturnPolicy,
    TransitionError)
from butler_robot.core.model import ALLOWED_FOOD
from butler_robot.core.order_book import table_order

VIA = ReturnPolicy.VIA_KITCHEN


def _book(*tables):
    b = OrderBook()
    ids = [b.add(t, VIA).order_id for t in tables]
    return b, ids


def test_add_creates_pending_orders_with_fifo_ids():
    b, ids = _book('table2', 'table1')
    assert ids == ['o1', 'o2']
    o = b['o1']
    assert (o.status, o.food, o.reason, o.batch_id) == (
        S.PENDING, F.NOT_LOADED, FailReason.NONE, '')
    assert [o.fifo for o in b] == [1, 2]


def test_add_rejects_unresolved_policy():
    with pytest.raises(TransitionError):
        OrderBook().add('table1', ReturnPolicy.DEFAULT)


def test_happy_path_moves_status_and_food_together():
    b, (oid,) = _book('table1')
    b.assign(oid, 'b1')
    assert (b[oid].status, b[oid].batch_id) == (S.ASSIGNED, 'b1')
    b.load(oid)
    assert (b[oid].status, b[oid].food) == (S.IN_DELIVERY, F.ON_BOARD)
    assert b.cargo() == [b[oid]]
    b.hand_over(oid)
    assert (b[oid].status, b[oid].food) == (S.DELIVERED, F.HANDED_OVER)
    assert b.cargo() == []


def test_cancel_after_pickup_leaves_food_on_board():
    """'Cancelled' is a decision; it cannot make food vanish from the tray."""
    b, (oid,) = _book('table1')
    b.assign(oid, 'b1')
    b.load(oid)
    b.cancel(oid)
    assert (b[oid].status, b[oid].food) == (S.CANCELLED, F.ON_BOARD)
    assert b.cargo() == [b[oid]]
    b.return_to_kitchen(oid)
    assert b[oid].food == F.RETURNED_TO_KITCHEN
    assert b[oid].status == S.CANCELLED


def test_fail_is_business_only_and_needs_reason():
    b, (oid,) = _book('table1')
    b.assign(oid, 'b1')
    b.load(oid)
    with pytest.raises(TransitionError):
        b.fail(oid, FailReason.NONE)
    b.fail(oid, FailReason.TABLE_TIMEOUT)
    assert (b[oid].status, b[oid].food, b[oid].reason) == (
        S.FAILED, F.ON_BOARD, FailReason.TABLE_TIMEOUT)
    b.unload_at_home(oid)
    assert b[oid].food == F.UNLOADED_AT_HOME


def test_unassign_requeues_and_clears_batch():
    b, (oid,) = _book('table1')
    b.assign(oid, 'b1')
    b.unassign(oid)
    assert (b[oid].status, b[oid].batch_id) == (S.PENDING, '')


@pytest.mark.parametrize('illegal', [
    lambda b, i: b.load(i),                  # PENDING cannot be loaded
    lambda b, i: b.hand_over(i),             # nothing on board
    lambda b, i: b.return_to_kitchen(i),     # nothing on board
    lambda b, i: b.unload_at_home(i),
    lambda b, i: b.fail(i, FailReason.NAV_FAILED),  # PENDING cannot fail
    lambda b, i: b.unassign(i),
])
def test_illegal_transitions_from_pending_raise(illegal):
    b, (oid,) = _book('table1')
    with pytest.raises(TransitionError):
        illegal(b, oid)
    assert b[oid].status == S.PENDING     # unchanged after the failed attempt


def test_in_delivery_food_cannot_be_returned_or_unloaded():
    """Only finished (cancelled/failed) orders give their food back."""
    b, (oid,) = _book('table1')
    b.assign(oid, 'b1')
    b.load(oid)
    for op in (b.return_to_kitchen, b.unload_at_home):
        with pytest.raises(TransitionError):
            op(oid)


@pytest.mark.parametrize('finish', ['deliver', 'cancel', 'fail'])
def test_finished_orders_never_change(finish):
    b, (oid,) = _book('table1')
    b.assign(oid, 'b1')
    b.load(oid)
    {'deliver': lambda: b.hand_over(oid),
     'cancel': lambda: b.cancel(oid),
     'fail': lambda: b.fail(oid, FailReason.TABLE_TIMEOUT)}[finish]()
    before = b[oid].status
    for op in (lambda: b.cancel(oid), lambda: b.hand_over(oid),
               lambda: b.fail(oid, FailReason.NAV_FAILED),
               lambda: b.assign(oid, 'b2'), lambda: b.load(oid)):
        with pytest.raises(TransitionError):
            op()
    assert b[oid].status == before


def test_food_never_moves_backwards():
    b, (oid,) = _book('table1')
    b.assign(oid, 'b1')
    b.load(oid)
    b.cancel(oid)
    b.return_to_kitchen(oid)
    with pytest.raises(TransitionError):
        b.unload_at_home(oid)           # already off the robot


def test_unknown_order_raises():
    with pytest.raises(TransitionError):
        OrderBook().cancel('nope')


def test_table_order_is_fifo_and_distinct():
    b, _ = _book('table3', 'table1', 'table3', 'table2')
    assert table_order(b) == ['table3', 'table1', 'table2']


def test_allowed_food_table_matches_design_6_4():
    assert ALLOWED_FOOD[S.IN_DELIVERY] == {F.ON_BOARD}
    assert ALLOWED_FOOD[S.DELIVERED] == {F.HANDED_OVER}
    assert F.HANDED_OVER not in ALLOWED_FOOD[S.CANCELLED]
    assert F.HANDED_OVER not in ALLOWED_FOOD[S.FAILED]
