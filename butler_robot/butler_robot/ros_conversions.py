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

"""Pure data conversions between core types and ROS messages.

No decisions here: only field copying. Integer enum values of the core equal
the msg/srv constants (checked by ``test/test_ros_conversions.py``).
"""

from __future__ import annotations

import math

from action_msgs.msg import GoalStatus
from builtin_interfaces.msg import Time
from butler_interfaces.msg import ButlerStatus, Order as OrderMsg
from geometry_msgs.msg import PoseStamped

from .core import MissionStatus, NavOutcome, Order

_GOAL_STATUS_TO_OUTCOME = {
    GoalStatus.STATUS_SUCCEEDED: NavOutcome.SUCCEEDED,
    GoalStatus.STATUS_ABORTED: NavOutcome.ABORTED,
    GoalStatus.STATUS_CANCELED: NavOutcome.CANCELED,
}


def outcome_from_goal_status(status: int) -> NavOutcome:
    """Map a terminal action status to the core's outcome.

    Anything unexpected (e.g. STATUS_UNKNOWN) counts as ABORTED, i.e. a failure.
    """
    return _GOAL_STATUS_TO_OUTCOME.get(status, NavOutcome.ABORTED)


def seconds_to_time(t: float | None) -> Time:
    """Float seconds of the node clock -> builtin Time; None -> zero."""
    if t is None:
        return Time()
    sec = math.floor(t)
    return Time(sec=int(sec), nanosec=int(round((t - sec) * 1e9)) % 1_000_000_000)


def order_to_msg(o: Order) -> OrderMsg:
    return OrderMsg(order_id=o.order_id, table=o.table, batch_id=o.batch_id,
                    status=int(o.status), food=int(o.food),
                    reason=int(o.reason), return_policy=int(o.return_policy))


def status_to_msg(st: MissionStatus, stamp: Time) -> ButlerStatus:
    return ButlerStatus(
        stamp=stamp,
        robot_state=st.robot_state.value,
        batch_id=st.batch_id,
        stop_location=st.stop_location,
        stop_purpose=st.stop_purpose,
        wait_type=int(st.wait_type),
        wait_deadline=seconds_to_time(st.wait_deadline),
        nav_attempt=st.nav_attempt,
        operator_action_required=st.operator_action_required,
        message=st.message,
        orders=[order_to_msg(o) for o in st.orders],
    )


def pose_stamped(frame_id: str, x: float, y: float, yaw: float) -> PoseStamped:
    """A planar pose; stamp zero means 'latest available transform' to Nav2."""
    p = PoseStamped()
    p.header.frame_id = frame_id
    p.pose.position.x = float(x)
    p.pose.position.y = float(y)
    p.pose.orientation.z = math.sin(yaw / 2.0)
    p.pose.orientation.w = math.cos(yaw / 2.0)
    return p
