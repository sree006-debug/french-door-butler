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

"""Non-blocking NavigateToPose client (design §11).

It never decides anything. It tags every callback with the attempt's ``seq``
(``functools.partial``) and forwards it to the node, which hands it to the core.
The core alone decides whether a reply is current or stale.
"""

from __future__ import annotations

from functools import partial
from typing import Callable

from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.node import Node

from .core import NavOutcome
from .ros_conversions import outcome_from_goal_status


class NavClient:

    def __init__(self, node: Node, action_name: str,
                 on_goal_response: Callable[[int, bool], None],
                 on_result: Callable[[int, NavOutcome], None]) -> None:
        self._node = node
        self._client = ActionClient(node, NavigateToPose, action_name)
        self._on_goal_response = on_goal_response
        self._on_result = on_result
        self._handles = {}           # seq -> ClientGoalHandle (accepted goals)

    @property
    def action_client(self) -> ActionClient:
        return self._client

    def send(self, seq: int, pose) -> None:
        """Send a goal for attempt ``seq``; never blocks."""
        if not self._client.server_is_ready():
            # No server: report a rejection instead of a goal that can never
            # complete. The core counts it as a failed attempt. The report is
            # deferred to the executor: calling back synchronously would
            # re-enter the core while the node is still executing the
            # commands of the current event (found by the INT tests).
            self._node.get_logger().warning(
                f'navigation server not available (seq={seq})')
            self._defer(partial(self._on_goal_response, seq, False))
            return
        goal = NavigateToPose.Goal(pose=pose)
        future = self._client.send_goal_async(
            goal, feedback_callback=partial(self._feedback, seq))
        future.add_done_callback(partial(self._goal_response, seq))

    def cancel(self, seq: int) -> None:
        """Cancel attempt ``seq`` (fire and forget).

        If the goal response has not arrived yet there is no handle; when the
        acceptance arrives later the core sees a stale ``seq`` and asks for the
        cancel again (orphan goal, §11.1), and then the handle exists.
        """
        handle = self._handles.pop(seq, None)
        if handle is not None:
            handle.cancel_goal_async()

    def _defer(self, fn) -> None:
        """Run ``fn`` from the executor as soon as possible (one-shot)."""
        timer = None

        def run():
            timer.cancel()
            self._node.destroy_timer(timer)
            fn()
        timer = self._node.create_timer(1e-3, run)

    # -------------------------------------------------------------- callbacks
    def _goal_response(self, seq: int, future) -> None:
        handle = None if future.exception() else future.result()
        accepted = handle is not None and handle.accepted
        if accepted:
            self._handles[seq] = handle
            handle.get_result_async().add_done_callback(
                partial(self._result, seq))
        self._on_goal_response(seq, accepted)

    def _result(self, seq: int, future) -> None:
        self._handles.pop(seq, None)
        if future.exception():
            outcome = NavOutcome.ABORTED
        else:
            outcome = outcome_from_goal_status(future.result().status)
        self._on_result(seq, outcome)

    def _feedback(self, seq: int, _msg) -> None:
        pass     # not needed by the core; kept for logging / future use
