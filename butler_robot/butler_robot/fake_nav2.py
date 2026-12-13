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

"""``fake_nav2``: a scriptable NavigateToPose action server for tests (§16.2).

* Every goal pose is mapped to the nearest configured location name.
* By default a goal succeeds after ``travel_time_sec``.
* ``behaviours`` (string array, ``"<location>:<outcome>"``) scripts the next
  goals to a location, consumed in order: ``ok``, ``abort``, ``reject`` or
  ``hang`` (accepted, never finishes unless cancelled).
* Cancel requests are always accepted and end the goal as CANCELED.

Nothing blocks: the execute callback is a coroutine that awaits a future
completed by a one-shot timer or by a cancel request.
"""

from __future__ import annotations

import math
from collections import defaultdict, deque

import rclpy
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.task import Future

from .parameters import declare_locations

OUTCOMES = ('ok', 'abort', 'reject', 'hang')


class FakeNav2(Node):

    def __init__(self, **kwargs) -> None:
        super().__init__('fake_nav2', **kwargs)
        self.declare_parameter('action_name', 'navigate_to_pose')
        self.declare_parameter('travel_time_sec', 2.0)
        self.declare_parameter('location_names',
                               ['home', 'kitchen', 'table1', 'table2', 'table3'])
        self.declare_parameter('behaviours', [''])
        names = list(self.get_parameter('location_names').value)
        declare_locations(self, names)
        self.locations = {n: self.get_parameter(f'locations.{n}').value
                          for n in names}
        self.locations = {n: v for n, v in self.locations.items() if v}
        self.travel_time = float(self.get_parameter('travel_time_sec').value)
        self.script = defaultdict(deque)
        for entry in self.get_parameter('behaviours').value:
            if entry:
                self.add_behaviour(*entry.split(':', 1))

        # observable log for tests and demos
        self.goals = []          # location of every goal received
        self.arrivals = []       # location of every goal that succeeded
        self.cancels = []        # location of every goal cancelled by a client
        self._pending = {}       # goal uuid bytes -> (Future, location)

        self._server = ActionServer(
            self, NavigateToPose, self.get_parameter('action_name').value,
            execute_callback=self._execute,
            goal_callback=self._on_goal,
            cancel_callback=self._on_cancel)

    def add_behaviour(self, location: str, outcome: str) -> None:
        if outcome not in OUTCOMES:
            raise ValueError(f'unknown outcome {outcome!r}; use {OUTCOMES}')
        self.script[location].append(outcome)

    def location_of(self, pose_stamped) -> str:
        p = pose_stamped.pose.position
        best, dist = 'unknown', 0.5
        for name, (x, y, _yaw) in self.locations.items():
            d = math.hypot(p.x - x, p.y - y)
            if d < dist:
                best, dist = name, d
        return best

    # -------------------------------------------------------------- server
    def _on_goal(self, goal_request) -> GoalResponse:
        loc = self.location_of(goal_request.pose)
        self.goals.append(loc)
        script = self.script[loc]
        if script and script[0] == 'reject':
            script.popleft()
            self.get_logger().info(f'goal to {loc}: REJECTED (scripted)')
            return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    def _on_cancel(self, goal_handle) -> CancelResponse:
        key = bytes(goal_handle.goal_id.uuid)
        pending = self._pending.get(key)
        if pending is not None:
            future, loc = pending
            self.cancels.append(loc)
            if not future.done():
                future.set_result('cancel')
        return CancelResponse.ACCEPT

    async def _execute(self, goal_handle):
        loc = self.location_of(goal_handle.request.pose)
        script = self.script[loc]
        behaviour = script.popleft() if script else 'ok'
        future = Future()
        key = bytes(goal_handle.goal_id.uuid)
        self._pending[key] = (future, loc)

        if behaviour in ('ok', 'abort'):
            delay = self.travel_time if behaviour == 'ok' else self.travel_time / 2
            timer = None

            def done():
                timer.cancel()
                self.destroy_timer(timer)
                if not future.done():
                    future.set_result(behaviour)
            timer = self.create_timer(max(delay, 1e-3), done)

        fb = NavigateToPose.Feedback()
        fb.current_pose.header.frame_id = goal_handle.request.pose.header.frame_id
        goal_handle.publish_feedback(fb)

        outcome = await future
        del self._pending[key]
        if outcome == 'cancel':
            goal_handle.canceled()
        elif outcome == 'abort':
            goal_handle.abort()
        else:
            self.arrivals.append(loc)
            goal_handle.succeed()
        self.get_logger().info(f'goal to {loc}: {outcome}')
        return NavigateToPose.Result()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = FakeNav2()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
