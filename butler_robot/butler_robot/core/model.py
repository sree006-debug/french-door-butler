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

"""Value types shared by the mission core (design §5.1, §6, §7).

Everything here is plain data: enums and frozen dataclasses. Integer enum values
match the constants planned for ``butler_interfaces`` so the ROS shell can copy
them into messages without a lookup table.
"""

from __future__ import annotations

from dataclasses import dataclass
from enum import Enum, IntEnum


class OrderStatus(IntEnum):
    """Business lifecycle of an order, as the café sees it."""

    PENDING = 0
    ASSIGNED = 1
    IN_DELIVERY = 2
    DELIVERED = 3
    CANCELLED = 4
    FAILED = 5


FINISHED_STATUSES = frozenset(
    {OrderStatus.DELIVERED, OrderStatus.CANCELLED, OrderStatus.FAILED})


class FoodState(IntEnum):
    """Physical location of an order's food. Only ever moves forward."""

    NOT_LOADED = 0
    ON_BOARD = 1
    HANDED_OVER = 2
    RETURNED_TO_KITCHEN = 3
    UNLOADED_AT_HOME = 4


class FailReason(IntEnum):
    NONE = 0
    KITCHEN_TIMEOUT = 1
    TABLE_TIMEOUT = 2
    NAV_FAILED = 3


class ReturnPolicy(IntEnum):
    """Where undelivered food goes (design §9). DEFAULT is only valid on input."""

    DEFAULT = 0
    VIA_KITCHEN = 1
    DIRECT_HOME = 2


class ConfirmType(IntEnum):
    NONE = 0
    KITCHEN_LOADED = 1
    TABLE_RECEIVED = 2
    HOME_UNLOADED = 3


class Purpose(str, Enum):
    """Why the robot goes to a location. Stops are (location, purpose) pairs."""

    PICKUP = 'PICKUP'
    DELIVER = 'DELIVER'
    RETURN = 'RETURN'
    HOME = 'HOME'


class RobotState(str, Enum):
    IDLE = 'IDLE'
    BATCHING = 'BATCHING'
    NAVIGATING = 'NAVIGATING'
    WAITING = 'WAITING'
    ERROR = 'ERROR'


class NavOutcome(str, Enum):
    """Terminal status of a NavigateToPose goal (its result message is empty)."""

    SUCCEEDED = 'SUCCEEDED'
    ABORTED = 'ABORTED'
    CANCELED = 'CANCELED'


class TimerKind(str, Enum):
    BATCH_WINDOW = 'BATCH_WINDOW'
    WAIT = 'WAIT'
    NAV_WATCHDOG = 'NAV_WATCHDOG'


# --- service reply codes (match the planned .srv constants) -----------------

class SubmitCode(IntEnum):
    ACCEPTED = 0
    EMPTY_REQUEST = 1
    UNKNOWN_TABLE = 2
    INVALID_POLICY = 3


class CancelCode(IntEnum):
    ACCEPTED = 0
    UNKNOWN_ORDER = 1
    ALREADY_FINISHED = 2


class ConfirmCode(IntEnum):
    ACCEPTED = 0
    STALE_BATCH = 1
    NOT_WAITING = 2
    WRONG_LOCATION = 3
    WRONG_TYPE = 4
    UNKNOWN_ORDER = 5
    DUPLICATE = 6


# --- allowed (status, food) combinations, design §6.4 -----------------------

_AFTER_PICKUP_FAILURE = frozenset({
    FoodState.NOT_LOADED, FoodState.ON_BOARD,
    FoodState.RETURNED_TO_KITCHEN, FoodState.UNLOADED_AT_HOME})

ALLOWED_FOOD = {
    OrderStatus.PENDING: frozenset({FoodState.NOT_LOADED}),
    OrderStatus.ASSIGNED: frozenset({FoodState.NOT_LOADED}),
    OrderStatus.IN_DELIVERY: frozenset({FoodState.ON_BOARD}),
    OrderStatus.DELIVERED: frozenset({FoodState.HANDED_OVER}),
    OrderStatus.CANCELLED: _AFTER_PICKUP_FAILURE,
    OrderStatus.FAILED: _AFTER_PICKUP_FAILURE,
}

# Forward-only physical transitions (invariant 2).
FOOD_TRANSITIONS = {
    FoodState.NOT_LOADED: frozenset({FoodState.ON_BOARD}),
    FoodState.ON_BOARD: frozenset({
        FoodState.HANDED_OVER, FoodState.RETURNED_TO_KITCHEN,
        FoodState.UNLOADED_AT_HOME}),
    FoodState.HANDED_OVER: frozenset(),
    FoodState.RETURNED_TO_KITCHEN: frozenset(),
    FoodState.UNLOADED_AT_HOME: frozenset(),
}


@dataclass(frozen=True)
class Order:
    """One order. Immutable: the OrderBook replaces it on every transition."""

    order_id: str
    table: str
    return_policy: ReturnPolicy      # always resolved (never DEFAULT)
    fifo: int                        # submission index; defines visiting order
    status: OrderStatus = OrderStatus.PENDING
    food: FoodState = FoodState.NOT_LOADED
    reason: FailReason = FailReason.NONE
    batch_id: str = ''

    @property
    def finished(self) -> bool:
        return self.status in FINISHED_STATUSES


@dataclass(frozen=True)
class Stop:
    location: str
    purpose: Purpose

    def __str__(self) -> str:
        return f'{self.purpose.value}@{self.location}'


@dataclass(frozen=True)
class Reply:
    """Answer to a service-like request (submit / cancel / confirm / resume)."""

    accepted: bool
    code: int
    message: str
    order_ids: tuple[str, ...] = ()


@dataclass(frozen=True)
class MissionStatus:
    """Everything ``/butler/status`` will publish. Compared to detect changes."""

    robot_state: RobotState
    batch_id: str
    stop_location: str
    stop_purpose: str
    wait_type: ConfirmType
    wait_deadline: float | None      # None: no wait, or home unload (no timeout)
    nav_attempt: int
    operator_action_required: bool
    message: str
    orders: tuple[Order, ...]
