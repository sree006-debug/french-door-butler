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

"""Invariants of design §15, as executable checks.

* ``check_status`` uses only a published ``MissionStatus``, so the M3
  integration tests can run it on every ``/butler/status`` message.
* ``check_mission`` adds checks that need the core's internals.
* ``InvariantMonitor`` compares consecutive snapshots for the history-based
  invariants (food only moves forward, finished orders never change).

Each function returns a list of violation strings; empty means OK.
"""

from __future__ import annotations

from .mission import Mission
from .model import (
    ALLOWED_FOOD, FOOD_TRANSITIONS, ConfirmType, FoodState, MissionStatus,
    OrderStatus, Purpose, RobotState)


def check_status(st: MissionStatus, tray_capacity: int = 0) -> list[str]:
    errors: list[str] = []
    orders = st.orders
    # 1. allowed (status, food) pairs
    for o in orders:
        if o.food not in ALLOWED_FOOD[o.status]:
            errors.append(f'{o.order_id}: ({o.status.name}, {o.food.name}) '
                          'not allowed')
    # 4. ASSIGNED and IN_DELIVERY never coexist
    statuses = {o.status for o in orders}
    if {OrderStatus.ASSIGNED, OrderStatus.IN_DELIVERY} <= statuses:
        errors.append('ASSIGNED and IN_DELIVERY orders coexist')
    cargo = [o for o in orders if o.food == FoodState.ON_BOARD]
    active = [o for o in orders if o.status in (OrderStatus.ASSIGNED,
                                                OrderStatus.IN_DELIVERY)]
    # 6. no batch -> no food on board, no active orders
    if not st.batch_id and (cargo or active):
        errors.append('food on board or active orders without a batch')
    for o in active:
        if o.batch_id != st.batch_id:
            errors.append(f'{o.order_id} active in batch {o.batch_id!r}, '
                          f'current is {st.batch_id!r}')
    # 8. tray capacity; tables are targeted only with an order to deliver
    if tray_capacity and len(cargo) > tray_capacity:
        errors.append(f'{len(cargo)} on board > capacity {tray_capacity}')
    if st.stop_purpose == Purpose.DELIVER.value and not any(
            o.table == st.stop_location and o.status == OrderStatus.IN_DELIVERY
            for o in orders):
        errors.append(f'targeting {st.stop_location} with nothing to deliver')
    # robot-state consistency
    if st.robot_state in (RobotState.IDLE, RobotState.BATCHING):
        if st.batch_id or cargo or active:
            errors.append(f'{st.robot_state.value} with an open batch')
    if st.robot_state == RobotState.WAITING and st.wait_type == ConfirmType.NONE:
        errors.append('WAITING without a wait window')
    if st.robot_state != RobotState.WAITING and st.wait_type != ConfirmType.NONE:
        errors.append(f'wait window open in {st.robot_state.value}')
    return errors


def check_mission(m: Mission) -> list[str]:
    errors = check_status(m.status(), m.cfg.tray_capacity)
    # 5. exactly one of: a current goal / an open window / neither
    if m.state == RobotState.NAVIGATING and m.active_seq is None:
        errors.append('NAVIGATING without a current goal')
    if m.state != RobotState.NAVIGATING and m.active_seq is not None:
        errors.append(f'current goal while {m.state.value}')
    if (m.state == RobotState.WAITING) != (m.wait is not None):
        errors.append('wait window does not match WAITING state')
    if m.state in (RobotState.IDLE, RobotState.BATCHING) and \
            m.location != m.cfg.home:
        errors.append(f'{m.state.value} away from home')
    w = m.wait
    if w is not None:
        want = {ConfirmType.KITCHEN_LOADED: OrderStatus.ASSIGNED,
                ConfirmType.TABLE_RECEIVED: OrderStatus.IN_DELIVERY}.get(w.type)
        for oid in w.expected:
            o = m.book[oid]
            if want is not None and o.status != want:
                errors.append(f'{oid} expected in {w.type.name} window but '
                              f'is {o.status.name}')
            if w.type == ConfirmType.HOME_UNLOADED and \
                    o.food != FoodState.ON_BOARD:
                errors.append(f'{oid} expected for unload but not on board')
        if w.batch_id != m.batch_id:
            errors.append('wait window belongs to another batch')
    return errors


class InvariantMonitor:
    """Feeds on successive snapshots; checks invariants 2 and 3."""

    def __init__(self) -> None:
        self._last: dict = {}

    def check(self, st: MissionStatus) -> list[str]:
        errors: list[str] = []
        current = {o.order_id: o for o in st.orders}
        for oid, old in self._last.items():
            new = current.get(oid)
            if new is None:
                errors.append(f'{oid} disappeared')
                continue
            if old.finished and new.status != old.status:
                errors.append(f'{oid}: finished status {old.status.name} '
                              f'changed to {new.status.name}')
            if new.food != old.food and \
                    new.food not in FOOD_TRANSITIONS[old.food]:
                errors.append(f'{oid}: food {old.food.name} -> '
                              f'{new.food.name} is not forward')
        self._last = current
        return errors
