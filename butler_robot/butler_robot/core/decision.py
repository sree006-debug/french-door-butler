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

"""The single decision rule (design §8).

``next_stop`` reads only the order book (plus one failure flag) and answers
"where should the robot go now?". There is no branch per scenario: every route
of S1-S7 falls out of these four prioritised rules.
"""

from __future__ import annotations

from .model import FoodState, Purpose, ReturnPolicy, Stop
from .order_book import OrderBook, table_order


def next_stop(book: OrderBook, *, kitchen: str, home: str,
              kitchen_return_failed: bool = False) -> Stop:
    # 1. Food cannot be delivered before it is loaded.
    if book.assigned():
        return Stop(kitchen, Purpose.PICKUP)

    # 2. Deliver everything deliverable, first table in FIFO order.
    deliverable = book.in_delivery()
    if deliverable:
        return Stop(table_order(deliverable)[0], Purpose.DELIVER)

    # 3. Leftover food whose policy says "kitchen" never goes home first.
    if not kitchen_return_failed and any(
            o.return_policy == ReturnPolicy.VIA_KITCHEN
            for o in book if o.food == FoodState.ON_BOARD):
        return Stop(kitchen, Purpose.RETURN)

    # 4. Nothing else to do.
    return Stop(home, Purpose.HOME)
