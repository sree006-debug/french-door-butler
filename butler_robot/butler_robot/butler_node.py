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

"""``butler_manager`` node: the imperative shell around the mission core.

Every ROS callback does the same three things (design §4.1):

1. read the node clock,
2. pass the event to ``Mission`` (the only place where decisions are made),
3. execute the returned commands (goals, cancels, timers, status, logs).

Nothing blocks: services reply immediately, navigation uses async action
calls with done-callbacks, waits are one-shot timers. A SingleThreadedExecutor
therefore serialises all events and the core needs no locks (§12).
"""

from __future__ import annotations

from collections import deque

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_srvs.srv import Trigger

from butler_interfaces.msg import ButlerStatus
from butler_interfaces.srv import CancelOrder, Confirm, SubmitOrders

from . import parameters
from .core import (
    CancelNav, CancelTimer, ConfigError, Log, Mission, Navigate,
    PublishStatus, StartTimer)
from .nav_client import NavClient
from .ros_conversions import pose_stamped, status_to_msg

STATUS_QOS = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                        durability=DurabilityPolicy.TRANSIENT_LOCAL)


class ButlerNode(Node):

    def __init__(self, **kwargs) -> None:
        super().__init__('butler_manager', **kwargs)
        self.cfg = parameters.load(self)
        self.mission = Mission(self.cfg.mission)
        self._one_shot = {}                              # TimerKind -> Timer
        self._events = deque()       # serialises events (see _dispatch)
        self._busy = False

        self._status_pub = self.create_publisher(ButlerStatus, 'butler/status',
                                                 STATUS_QOS)
        self.create_service(SubmitOrders, 'butler/submit_orders', self._submit)
        self.create_service(CancelOrder, 'butler/cancel_order', self._cancel)
        self.create_service(Confirm, 'butler/confirm', self._confirm)
        self.create_service(Trigger, 'butler/resume', self._resume)
        self.nav = NavClient(self, self.cfg.nav_action_name,
                             self._on_goal_response, self._on_nav_result)

        self._publish(self.mission.status())           # initial, latched
        self.get_logger().info(
            f'butler_manager ready: tables={list(self.cfg.mission.tables)}, '
            f'action={self.cfg.nav_action_name}')

    # ------------------------------------------------------------- helpers
    def _now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _dispatch(self, event) -> None:
        """Feed one event (``event(now) -> commands``) to the core.

        If a callback ever fires while the commands of another event are still
        being executed (e.g. a future that is already done calls its callback
        synchronously), the new event is queued and handled afterwards, so the
        core always sees whole events in order and commands never interleave.
        """
        self._events.append(event)
        if self._busy:
            return
        self._busy = True
        try:
            while self._events:
                self._execute(self._events.popleft()(self._now()))
        finally:
            self._busy = False

    def _execute(self, commands) -> None:
        for c in commands:
            if isinstance(c, Navigate):
                x, y, yaw = self.cfg.poses[c.location]
                self.nav.send(c.seq, pose_stamped(self.cfg.frame_id, x, y, yaw))
            elif isinstance(c, CancelNav):
                self.nav.cancel(c.seq)
            elif isinstance(c, StartTimer):
                self._start_timer(c)
            elif isinstance(c, CancelTimer):
                self._cancel_timer(c.kind)
            elif isinstance(c, PublishStatus):
                self._publish(c.status)
            elif isinstance(c, Log):
                self._log(c.level, c.text)

    def _log(self, level: str, text: str) -> None:
        # One call site per severity: rclpy refuses to change the severity
        # used at a given call site between calls.
        log = self.get_logger()
        if level == 'debug':
            log.debug(text)
        elif level == 'warn':
            log.warning(text)
        elif level == 'error':
            log.error(text)
        else:
            log.info(text)

    def _publish(self, status) -> None:
        self._status_pub.publish(
            status_to_msg(status, self.get_clock().now().to_msg()))

    def _start_timer(self, c: StartTimer) -> None:
        """(Re-)arm the one-shot timer of ``c.kind``.

        A stale expiry (already queued when re-armed) is harmless: the core
        checks token and deadline.
        """
        self._cancel_timer(c.kind)

        def fire(kind=c.kind, token=c.token):
            self._cancel_timer(kind)                   # one-shot
            self._dispatch(lambda now: self.mission.on_timer(kind, token, now))

        self._one_shot[c.kind] = self.create_timer(max(c.delay, 1e-3), fire)

    def _cancel_timer(self, kind) -> None:
        timer = self._one_shot.pop(kind, None)
        if timer is not None:
            timer.cancel()
            self.destroy_timer(timer)

    # ------------------------------------------------- navigation callbacks
    def _on_goal_response(self, seq: int, accepted: bool) -> None:
        self._dispatch(lambda now: self.mission.on_nav_goal_response(
            seq, accepted, now))

    def _on_nav_result(self, seq: int, outcome) -> None:
        self._dispatch(lambda now: self.mission.on_nav_result(
            seq, outcome, now))

    # ---------------------------------------------------- service callbacks
    def _request(self, call):
        """Run a service-type event through _dispatch and return its Reply."""
        box = []

        def event(now):
            reply, cmds = call(now)
            box.append(reply)
            return cmds
        self._dispatch(event)
        # Service callbacks only come from the executor, never from inside
        # _dispatch, so the event has always run here.
        assert box, 'service request arrived while an event was executing'
        return box[0]

    def _submit(self, request, response):
        reply = self._request(lambda now: self.mission.submit_orders(
            list(request.tables), request.return_policy, now))
        response.accepted, response.code = reply.accepted, int(reply.code)
        response.message, response.order_ids = reply.message, list(reply.order_ids)
        return response

    def _cancel(self, request, response):
        reply = self._request(lambda now: self.mission.cancel_order(
            request.order_id, now))
        response.accepted, response.code = reply.accepted, int(reply.code)
        response.message = reply.message
        return response

    def _confirm(self, request, response):
        reply = self._request(lambda now: self.mission.confirm(
            request.type, request.batch_id, request.location,
            list(request.order_ids), now))
        response.accepted, response.code = reply.accepted, int(reply.code)
        response.message = reply.message
        return response

    def _resume(self, _request, response):
        reply = self._request(self.mission.resume)
        response.success, response.message = reply.accepted, reply.message
        return response


def main(args=None) -> None:
    rclpy.init(args=args)
    node = None
    try:
        node = ButlerNode()
        rclpy.spin(node)
    except ConfigError as e:
        rclpy.logging.get_logger('butler_manager').fatal(f'bad parameters: {e}')
        raise SystemExit(2)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
