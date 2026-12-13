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

"""next_stop(): the single decision rule, rule by rule (§8.1)."""

from butler_robot.core import (
    FailReason, OrderBook, Purpose, ReturnPolicy, Stop, next_stop)

VIA, DIRECT = ReturnPolicy.VIA_KITCHEN, ReturnPolicy.DIRECT_HOME
KITCHEN_PICKUP = Stop('kitchen', Purpose.PICKUP)
KITCHEN_RETURN = Stop('kitchen', Purpose.RETURN)
HOME = Stop('home', Purpose.HOME)


def ns(book, failed=False):
    return next_stop(book, kitchen='kitchen', home='home',
                     kitchen_return_failed=failed)


def loaded(book, table, policy=VIA):
    o = book.add(table, policy)
    book.assign(o.order_id, 'b1')
    book.load(o.order_id)
    return o.order_id


def test_empty_book_goes_home():
    assert ns(OrderBook()) == HOME


def test_pending_orders_alone_do_not_move_the_robot():
    b = OrderBook()
    b.add('table1', VIA)
    assert ns(b) == HOME


def test_rule1_assigned_means_kitchen_pickup():
    b = OrderBook()
    b.assign(b.add('table2', VIA).order_id, 'b1')
    assert ns(b) == KITCHEN_PICKUP


def test_rule2_first_table_in_fifo_order():
    b = OrderBook()
    loaded(b, 'table3')
    loaded(b, 'table1')
    assert ns(b) == Stop('table3', Purpose.DELIVER)


def test_rule2_finished_table_is_no_longer_a_destination():
    b = OrderBook()
    first = loaded(b, 'table1')
    loaded(b, 'table2')
    b.fail(first, FailReason.TABLE_TIMEOUT)          # whatever the outcome
    assert ns(b) == Stop('table2', Purpose.DELIVER)


def test_rule2_delivery_before_return():
    b = OrderBook()
    leftover = loaded(b, 'table1')
    b.cancel(leftover)
    loaded(b, 'table2')
    assert ns(b) == Stop('table2', Purpose.DELIVER)


def test_rule3_via_kitchen_leftover_returns_to_kitchen():
    b = OrderBook()
    b.cancel(loaded(b, 'table1', VIA))
    assert ns(b) == KITCHEN_RETURN


def test_rule3_direct_home_leftover_goes_home():
    b = OrderBook()
    b.cancel(loaded(b, 'table1', DIRECT))
    assert ns(b) == HOME


def test_rule3_any_via_kitchen_order_wins_for_the_batch():
    b = OrderBook()
    b.cancel(loaded(b, 'table1', DIRECT))
    b.fail(loaded(b, 'table2', VIA), FailReason.TABLE_TIMEOUT)
    assert ns(b) == KITCHEN_RETURN


def test_rule3_skipped_when_kitchen_return_failed():
    b = OrderBook()
    b.cancel(loaded(b, 'table1', VIA))
    assert ns(b, failed=True) == HOME


def test_cancelled_before_pickup_has_nothing_to_return():
    b = OrderBook()
    o = b.add('table1', VIA)
    b.assign(o.order_id, 'b1')
    b.cancel(o.order_id)
    assert ns(b) == HOME


def test_returned_food_no_longer_triggers_return():
    b = OrderBook()
    oid = loaded(b, 'table1', VIA)
    b.cancel(oid)
    b.return_to_kitchen(oid)
    assert ns(b) == HOME
