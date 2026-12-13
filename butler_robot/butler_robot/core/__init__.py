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

"""Pure-Python mission core of the butler robot.

No ROS imports are allowed anywhere in this package (checked by
``test/test_core_infrastructure.py``). The rclpy shell lives outside it.
"""

from .commands import (
    CancelNav, CancelTimer, Command, Log, Navigate, PublishStatus, StartTimer)
from .config import ConfigError, MissionConfig
from .decision import next_stop
from .invariants import InvariantMonitor, check_mission, check_status
from .mission import Mission, WaitWindow
from .model import (
    CancelCode, ConfirmCode, ConfirmType, FailReason, FoodState,
    MissionStatus, NavOutcome, Order, OrderStatus, Purpose, Reply,
    ReturnPolicy, RobotState, Stop, SubmitCode, TimerKind)
from .order_book import OrderBook, TransitionError

__all__ = [
    'CancelCode', 'CancelNav', 'CancelTimer', 'Command', 'ConfigError',
    'ConfirmCode', 'ConfirmType', 'FailReason', 'FoodState',
    'InvariantMonitor', 'Log', 'Mission', 'MissionConfig', 'MissionStatus',
    'NavOutcome', 'Navigate', 'Order', 'OrderBook', 'OrderStatus',
    'PublishStatus', 'Purpose', 'Reply', 'ReturnPolicy', 'RobotState',
    'StartTimer', 'Stop', 'SubmitCode', 'TimerKind', 'TransitionError',
    'WaitWindow', 'check_mission', 'check_status', 'next_stop',
]
