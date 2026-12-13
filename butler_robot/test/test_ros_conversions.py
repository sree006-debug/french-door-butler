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

"""Core <-> ROS message conversions and constant agreement (no DDS needed).

Skipped automatically when ROS 2 is not sourced.
"""

import math

import pytest

pytest.importorskip('rclpy')

from action_msgs.msg import GoalStatus  # noqa: E402
from butler_interfaces.msg import ButlerStatus, Order as OrderMsg  # noqa: E402
from butler_interfaces.srv import (  # noqa: E402
    CancelOrder, Confirm, SubmitOrders)

from butler_robot.core import (  # noqa: E402
    CancelCode, ConfirmCode, ConfirmType, FailReason, FoodState, Mission,
    MissionConfig, NavOutcome, OrderStatus, Purpose, ReturnPolicy, RobotState,
    SubmitCode)
from butler_robot.ros_conversions import (  # noqa: E402
    outcome_from_goal_status, pose_stamped, seconds_to_time, status_to_msg)


@pytest.mark.parametrize('enum,cls,prefix', [
    (OrderStatus, OrderMsg, ''), (FoodState, OrderMsg, 'FOOD_'),
    (FailReason, OrderMsg, 'REASON_'),
    (SubmitCode, SubmitOrders.Response, ''),
    (CancelCode, CancelOrder.Response, ''),
    (ConfirmCode, Confirm.Response, ''),
    (ReturnPolicy, SubmitOrders.Request, 'POLICY_'),
    (RobotState, ButlerStatus, 'STATE_'), (Purpose, ButlerStatus, 'PURPOSE_'),
])
def test_interface_constants_equal_core_enums(enum, cls, prefix):
    for member in enum:
        assert getattr(cls, prefix + member.name) == member.value


def test_confirm_types_and_order_policies():
    for t in (ConfirmType.KITCHEN_LOADED, ConfirmType.TABLE_RECEIVED,
              ConfirmType.HOME_UNLOADED):
        assert getattr(Confirm.Request, t.name) == t.value
    assert OrderMsg.POLICY_VIA_KITCHEN == ReturnPolicy.VIA_KITCHEN
    assert OrderMsg.POLICY_DIRECT_HOME == ReturnPolicy.DIRECT_HOME


def test_goal_status_mapping():
    assert outcome_from_goal_status(GoalStatus.STATUS_SUCCEEDED) == \
        NavOutcome.SUCCEEDED
    assert outcome_from_goal_status(GoalStatus.STATUS_ABORTED) == \
        NavOutcome.ABORTED
    assert outcome_from_goal_status(GoalStatus.STATUS_CANCELED) == \
        NavOutcome.CANCELED
    # anything unexpected is a failure, never a success
    assert outcome_from_goal_status(GoalStatus.STATUS_UNKNOWN) == \
        NavOutcome.ABORTED


def test_seconds_to_time():
    t = seconds_to_time(12.25)
    assert (t.sec, t.nanosec) == (12, 250_000_000)
    zero = seconds_to_time(None)
    assert (zero.sec, zero.nanosec) == (0, 0)


def test_pose_stamped_yaw_to_quaternion():
    p = pose_stamped('map', 1.0, 2.0, math.pi / 2)
    assert p.header.frame_id == 'map'
    assert (p.pose.position.x, p.pose.position.y) == (1.0, 2.0)
    assert p.pose.orientation.z == pytest.approx(math.sqrt(0.5))
    assert p.pose.orientation.w == pytest.approx(math.sqrt(0.5))


def test_status_to_msg_copies_every_field():
    m = Mission(MissionConfig(batch_window_sec=0.0))
    m.submit_orders(['table2'], ReturnPolicy.DIRECT_HOME, now=5.0)
    m.on_nav_result(1, NavOutcome.SUCCEEDED, now=8.0)       # waiting at K
    st = m.status()
    msg = status_to_msg(st, seconds_to_time(8.0))
    assert msg.robot_state == ButlerStatus.STATE_WAITING
    assert (msg.batch_id, msg.stop_location, msg.stop_purpose) == (
        'b1', 'kitchen', ButlerStatus.PURPOSE_PICKUP)
    assert msg.wait_type == Confirm.Request.KITCHEN_LOADED
    assert (msg.wait_deadline.sec, msg.wait_deadline.nanosec) == (38, 0)
    assert msg.message == st.message and not msg.operator_action_required
    (o,) = msg.orders
    assert (o.order_id, o.table, o.batch_id, o.status, o.food, o.reason,
            o.return_policy) == ('o1', 'table2', 'b1', OrderMsg.ASSIGNED,
                                 OrderMsg.FOOD_NOT_LOADED,
                                 OrderMsg.REASON_NONE,
                                 OrderMsg.POLICY_DIRECT_HOME)
