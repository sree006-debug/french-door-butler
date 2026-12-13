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

"""The order book: single source of truth for every order and its food (§6).

Each transition is a named method with a guard. The guards encode the table in
design §6.2, so an illegal change (e.g. delivering food that was never loaded,
or touching a finished order) raises ``TransitionError`` instead of silently
corrupting state. ``TransitionError`` therefore always means a bug in the
caller, never a bad user request: requests are validated by ``Mission`` first.

Cargo is *derived* (``cargo()``), never stored, so it cannot drift out of sync.
"""

from __future__ import annotations

from dataclasses import replace
from typing import Iterable, Iterator

from .model import (
    ALLOWED_FOOD, FailReason, FoodState, Order, OrderStatus, ReturnPolicy)


class TransitionError(RuntimeError):
    pass


class OrderBook:

    def __init__(self) -> None:
        self._orders: dict[str, Order] = {}   # insertion order == FIFO
        self._counter = 0

    # ------------------------------------------------------------- queries
    def __iter__(self) -> Iterator[Order]:
        return iter(self._orders.values())

    def __len__(self) -> int:
        return len(self._orders)

    def __contains__(self, order_id: object) -> bool:
        return order_id in self._orders

    def get(self, order_id: str) -> Order | None:
        return self._orders.get(order_id)

    def __getitem__(self, order_id: str) -> Order:
        return self._orders[order_id]

    def with_status(self, *statuses: OrderStatus) -> list[Order]:
        return [o for o in self if o.status in statuses]

    def pending(self) -> list[Order]:
        return self.with_status(OrderStatus.PENDING)

    def assigned(self) -> list[Order]:
        return self.with_status(OrderStatus.ASSIGNED)

    def in_delivery(self) -> list[Order]:
        return self.with_status(OrderStatus.IN_DELIVERY)

    def cargo(self) -> list[Order]:
        """Orders whose food is physically on the robot."""
        return [o for o in self if o.food == FoodState.ON_BOARD]

    def in_batch(self, batch_id: str) -> list[Order]:
        return [o for o in self if batch_id and o.batch_id == batch_id]

    def snapshot(self) -> tuple[Order, ...]:
        return tuple(self._orders.values())

    # --------------------------------------------------------- transitions
    def add(self, table: str, policy: ReturnPolicy) -> Order:
        if policy not in (ReturnPolicy.VIA_KITCHEN, ReturnPolicy.DIRECT_HOME):
            raise TransitionError(f'unresolved return policy {policy!r}')
        self._counter += 1
        order = Order(order_id=f'o{self._counter}', table=table,
                      return_policy=policy, fifo=self._counter)
        self._orders[order.order_id] = order
        return order

    def assign(self, order_id: str, batch_id: str) -> Order:
        """Business: PENDING -> ASSIGNED (order joins a batch)."""
        return self._set(order_id, {OrderStatus.PENDING}, None,
                         status=OrderStatus.ASSIGNED, batch_id=batch_id)

    def unassign(self, order_id: str) -> Order:
        """Business: ASSIGNED -> PENDING (kitchen did not load it, §3.2 A4)."""
        return self._set(order_id, {OrderStatus.ASSIGNED}, None,
                         status=OrderStatus.PENDING, batch_id='')

    def load(self, order_id: str) -> Order:
        """Physical: kitchen put the food on the tray."""
        return self._set(order_id, {OrderStatus.ASSIGNED},
                         {FoodState.NOT_LOADED},
                         status=OrderStatus.IN_DELIVERY,
                         food=FoodState.ON_BOARD)

    def hand_over(self, order_id: str) -> Order:
        """Physical: the customer took the food."""
        return self._set(order_id, {OrderStatus.IN_DELIVERY},
                         {FoodState.ON_BOARD},
                         status=OrderStatus.DELIVERED,
                         food=FoodState.HANDED_OVER)

    def cancel(self, order_id: str) -> Order:
        """Business only: the food stays wherever it is (§6.3)."""
        return self._set(order_id, {OrderStatus.PENDING, OrderStatus.ASSIGNED,
                                    OrderStatus.IN_DELIVERY}, None,
                         status=OrderStatus.CANCELLED)

    def fail(self, order_id: str, reason: FailReason) -> Order:
        """Business only: timeouts and navigation failures move no food."""
        if reason == FailReason.NONE:
            raise TransitionError('fail() needs a reason')
        return self._set(order_id, {OrderStatus.ASSIGNED,
                                    OrderStatus.IN_DELIVERY}, None,
                         status=OrderStatus.FAILED, reason=reason)

    def return_to_kitchen(self, order_id: str) -> Order:
        """Physical: undelivered food taken off at the kitchen."""
        return self._set(order_id, {OrderStatus.CANCELLED, OrderStatus.FAILED},
                         {FoodState.ON_BOARD},
                         food=FoodState.RETURNED_TO_KITCHEN)

    def unload_at_home(self, order_id: str) -> Order:
        """Physical: an operator took undelivered food off at home (§10)."""
        return self._set(order_id, {OrderStatus.CANCELLED, OrderStatus.FAILED},
                         {FoodState.ON_BOARD},
                         food=FoodState.UNLOADED_AT_HOME)

    # ------------------------------------------------------------ internals
    def _set(self, order_id: str, from_status: Iterable[OrderStatus],
             from_food: Iterable[FoodState] | None, **changes) -> Order:
        old = self._orders.get(order_id)
        if old is None:
            raise TransitionError(f'unknown order {order_id}')
        if old.status not in from_status:
            raise TransitionError(
                f'{order_id}: status {old.status.name} does not allow '
                f'{changes}')
        if from_food is not None and old.food not in from_food:
            raise TransitionError(
                f'{order_id}: food {old.food.name} does not allow {changes}')
        new = replace(old, **changes)
        if new.food not in ALLOWED_FOOD[new.status]:      # defensive, §6.4
            raise TransitionError(
                f'{order_id}: ({new.status.name}, {new.food.name}) not allowed')
        self._orders[order_id] = new
        return new


def table_order(orders: Iterable[Order]) -> list[str]:
    """Distinct tables in FIFO order of their first order (§3.2 A7)."""
    seen: dict[str, None] = {}
    for o in sorted(orders, key=lambda o: o.fifo):
        seen.setdefault(o.table, None)
    return list(seen)
