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

"""Deterministic discrete-event simulator for the mission core.

``SimWorld`` plays the role the rclpy shell and Nav2 will play in M3, but with a
simulated clock: it executes the core's commands, delivers navigation replies
and timer expiries at simulated times, and plays the kitchen / customers /
operator through simple reactions. After **every** event it checks the design
invariants (§15) and raises immediately if one is violated.

Navigation behaviour per location is scripted with a queue of outcomes:
``'ok'`` (succeeds after ``travel_time``), ``'abort'``, ``'reject'`` or
``'hang'`` (accepted, never finishes; only the watchdog can end it).
"""

from __future__ import annotations

import heapq
from typing import Callable, Iterable

from butler_robot.core import (
    CancelNav, CancelTimer, InvariantMonitor, Log, Mission, MissionConfig,
    MissionStatus, NavOutcome, Navigate, Order, PublishStatus, Reply,
    ReturnPolicy, StartTimer, TimerKind, check_mission)


class InvariantViolation(AssertionError):
    pass


class SimWorld:

    def __init__(self, config: MissionConfig | None = None, *,
                 travel_time: float = 10.0, confirm_delay: float = 2.0,
                 nav_script: dict[str, Iterable[str]] | None = None,
                 confirm_at: Iterable[str] = ()) -> None:
        self.m = Mission(config or MissionConfig())
        self.now = 0.0
        self.travel_time = travel_time
        self.confirm_delay = confirm_delay
        self.nav_script = {k: list(v) for k, v in (nav_script or {}).items()}
        self.confirm_at = set(confirm_at)     # where someone confirms
        self.on_navigate: dict[str, Callable[[], None]] = {}   # one-shot
        # observations
        self.goals: list[str] = []            # every Navigate target
        self.seqs: list[int] = []             # every Navigate seq
        self.arrivals: list[str] = [self.m.cfg.home]
        self.arrival_times: list[float] = [0.0]
        self.preempted: list[str] = []        # targets of CancelNav
        self.statuses: list[MissionStatus] = []
        self.logs: list[Log] = []
        self.commands: list = []
        # fake Nav2 and timer state
        self._goal_loc: dict[int, str] = {}
        self._running: set[int] = set()
        self._timers: dict[TimerKind, int] = {}
        self._q: list = []
        self._n = 0
        self._reacted: set[tuple] = set()
        self._monitor = InvariantMonitor()

    # ----------------------------------------------------- actor requests
    def submit(self, tables, policy=ReturnPolicy.DEFAULT) -> Reply:
        reply, cmds = self.m.submit_orders(tables, policy, self.now)
        self._after(cmds)
        return reply

    def cancel(self, order_id: str) -> Reply:
        reply, cmds = self.m.cancel_order(order_id, self.now)
        self._after(cmds)
        return reply

    def cancel_table(self, table: str) -> Reply:
        order = next(o for o in self.m.book
                     if o.table == table and not o.finished)
        return self.cancel(order.order_id)

    def confirm(self, type_, location: str, order_ids=(),
                batch_id: str | None = None) -> Reply:
        bid = self.m.batch_id if batch_id is None else batch_id
        reply, cmds = self.m.confirm(type_, bid, location, order_ids,
                                     self.now)
        self._after(cmds)
        return reply

    def confirm_current(self, order_ids=()) -> Reply:
        w = self.m.wait
        assert w is not None, 'not waiting'
        return self.confirm(w.type, w.location, order_ids)

    def resume(self) -> Reply:
        reply, cmds = self.m.resume(self.now)
        self._after(cmds)
        return reply

    # ------------------------------------------------------------ running
    def at(self, delay: float, fn: Callable[[], object]) -> None:
        """Schedule an arbitrary action (e.g. a cancel) ``delay`` from now."""
        self._schedule(delay, fn)

    def run(self, until: float = 10_000.0) -> 'SimWorld':
        """Process events until nothing is left (or ``until`` is reached)."""
        while self._q and self._q[0][0] <= until:
            self._step()
        return self

    def run_until(self, cond: Callable[[], bool],
                  limit: float = 10_000.0) -> 'SimWorld':
        """Process events one by one until ``cond()`` holds."""
        while not cond():
            if not self._q or self._q[0][0] > limit:
                raise AssertionError('condition never reached')
            self._step()
        return self

    def waiting_at(self, location: str) -> Callable[[], bool]:
        return lambda: (self.m.wait is not None
                        and self.m.wait.location == location)

    def heading_to(self, location: str) -> Callable[[], bool]:
        return lambda: (self.m.active_seq is not None
                        and self.m.stop.location == location)

    def _step(self) -> None:
        t, _, fn = heapq.heappop(self._q)
        self.now = t
        fn()

    # --------------------------------------------------------- inspection
    def order(self, table: str) -> Order:
        """The most recent order for ``table``."""
        return [o for o in self.m.book if o.table == table][-1]

    def outcome(self, table: str):
        o = self.order(table)
        return o.status, o.food, o.reason

    @property
    def status(self) -> MissionStatus:
        return self.m.status()

    # ----------------------------------------------------------- internals
    def _schedule(self, delay: float, fn: Callable[[], object]) -> None:
        self._n += 1
        heapq.heappush(self._q, (self.now + delay, self._n, fn))

    def _after(self, cmds: list) -> None:
        for c in cmds:
            self._execute(c)
        problems = check_mission(self.m)
        problems += self._monitor.check(self.m.status())
        if problems:
            raise InvariantViolation(f't={self.now}: ' + '; '.join(problems))
        self._react()

    def _execute(self, c) -> None:
        self.commands.append(c)
        if isinstance(c, Navigate):
            self._navigate(c)
        elif isinstance(c, CancelNav):
            self.preempted.append(self._goal_loc.get(c.seq, '?'))
            if c.seq in self._running:
                self._running.discard(c.seq)
                # Nav2 acknowledges the cancel a little later: a stale reply.
                self._schedule(0.2, lambda s=c.seq: self._result(
                    s, NavOutcome.CANCELED, honour_running=False))
        elif isinstance(c, StartTimer):
            self._timers[c.kind] = c.token
            self._schedule(c.delay, lambda c=c: self._fire(c.kind, c.token))
        elif isinstance(c, CancelTimer):
            self._timers.pop(c.kind, None)
        elif isinstance(c, PublishStatus):
            self.statuses.append(c.status)
        elif isinstance(c, Log):
            self.logs.append(c)

    def _navigate(self, c: Navigate) -> None:
        self.goals.append(c.location)
        self.seqs.append(c.seq)
        self._goal_loc[c.seq] = c.location
        script = self.nav_script.get(c.location)
        behaviour = script.pop(0) if script else 'ok'
        accepted = behaviour != 'reject'
        self._schedule(0.1, lambda: self._after(
            self.m.on_nav_goal_response(c.seq, accepted, self.now)))
        if accepted:
            self._running.add(c.seq)
        if behaviour == 'ok':
            self._schedule(self.travel_time, lambda: self._result(
                c.seq, NavOutcome.SUCCEEDED))
        elif behaviour == 'abort':
            self._schedule(self.travel_time / 2, lambda: self._result(
                c.seq, NavOutcome.ABORTED))
        hook = self.on_navigate.pop(c.location, None)
        if hook is not None:
            self._schedule(1.0, hook)          # mid-travel

    def _result(self, seq: int, outcome: NavOutcome,
                honour_running: bool = True) -> None:
        if honour_running:
            if seq not in self._running:
                return                          # was cancelled meanwhile
            self._running.discard(seq)
        if outcome == NavOutcome.SUCCEEDED and seq == self.m.active_seq:
            self.arrivals.append(self._goal_loc[seq])
            self.arrival_times.append(self.now)
        self._after(self.m.on_nav_result(seq, outcome, self.now))

    def _fire(self, kind: TimerKind, token: int) -> None:
        if self._timers.get(kind) != token:
            return                              # cancelled or re-armed
        del self._timers[kind]
        self._after(self.m.on_timer(kind, token, self.now))

    def _react(self) -> None:
        """Kitchen / customer / operator confirm where ``confirm_at`` says."""
        w = self.m.wait
        if w is None or w.location not in self.confirm_at:
            return
        key = (w.batch_id, w.token)
        if key in self._reacted:
            return
        self._reacted.add(key)
        self._schedule(self.confirm_delay, lambda t=w.type, loc=w.location,
                       b=w.batch_id: self.confirm(t, loc, batch_id=b))
