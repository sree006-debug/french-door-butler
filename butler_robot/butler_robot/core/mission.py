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

"""Mission: the event-driven state machine around the order book (§7-§13).

Functional core, imperative shell (§4.1):

* Every public method is one *event* (a service request, a navigation callback
  or a timer expiry). It takes the current time ``now`` as an argument and
  returns a list of *commands* (``commands.py``) for the shell to execute.
* The core never reads a clock, never blocks, and imports nothing from ROS, so
  all behaviour is tested deterministically with plain pytest.

Where to go next is decided in exactly one place, ``decision.next_stop``. This
module only (a) applies events to the order book, (b) drives / waits / stops,
and (c) protects itself against late or stale replies with tokens:

* navigation attempts carry a sequence number ``seq`` that only increases
  (never reset, not even between batches); a reply for any other ``seq`` is
  ignored (§11);
* every timer carries a token and a deadline; a token that is not current, or
  an expiry before the deadline, is ignored;
* a confirmation must match the one open wait window exactly (§5.3).
"""

from __future__ import annotations

from dataclasses import dataclass, field
from typing import Sequence

from .commands import (
    CancelNav, CancelTimer, Command, Log, Navigate, PublishStatus, StartTimer)
from .config import MissionConfig
from .decision import next_stop
from .model import (
    CancelCode, ConfirmCode, ConfirmType, FailReason, MissionStatus,
    NavOutcome, OrderStatus, Purpose, Reply, ReturnPolicy, RobotState, Stop,
    SubmitCode, TimerKind)
from .order_book import OrderBook

_EPS = 1e-9   # float tolerance for "deadline reached"


@dataclass
class WaitWindow:
    """The single open confirmation window (§5.3)."""

    type: ConfirmType
    location: str
    batch_id: str
    expected: list[str]                 # order ids still outstanding
    confirmed: set[str] = field(default_factory=set)
    token: int = 0
    deadline: float | None = None       # None: no timeout (home unload)


class Mission:

    def __init__(self, config: MissionConfig | None = None) -> None:
        self.cfg = config or MissionConfig()
        self.book = OrderBook()
        self._state = RobotState.IDLE
        self._location: str | None = self.cfg.home   # None while moving
        self._batch_id = ''
        self._batch_counter = 0
        self._kitchen_return_failed = False
        self._stop: Stop | None = None
        # navigation attempt bookkeeping (§11)
        self._seq = 0
        self._active_seq: int | None = None
        self._nav_deadline: float | None = None
        self._nav_attempt = 0
        # waits and timers
        self._wait: WaitWindow | None = None
        self._token = 0
        self._batch_timer: tuple[int, float] | None = None
        # output
        self._message = 'idle at home'
        self._out: list[Command] = []
        # The shell publishes status() once at start-up; afterwards a
        # PublishStatus command is emitted only when the status changed.
        self._published: MissionStatus = self.status()

    # ================================================================ queries
    @property
    def state(self) -> RobotState:
        return self._state

    @property
    def location(self) -> str | None:
        """Last location reached; ``None`` while the robot is moving."""
        return self._location

    @property
    def stop(self) -> Stop | None:
        return self._stop

    @property
    def batch_id(self) -> str:
        return self._batch_id

    @property
    def active_seq(self) -> int | None:
        return self._active_seq

    @property
    def nav_attempt(self) -> int:
        return self._nav_attempt

    @property
    def wait(self) -> WaitWindow | None:
        return self._wait

    @property
    def kitchen_return_failed(self) -> bool:
        return self._kitchen_return_failed

    def status(self) -> MissionStatus:
        w = self._wait
        stop = self._stop
        return MissionStatus(
            robot_state=self._state,
            batch_id=self._batch_id,
            stop_location=stop.location if stop else (self._location or ''),
            stop_purpose=stop.purpose.value if stop else '',
            wait_type=w.type if w else ConfirmType.NONE,
            wait_deadline=w.deadline if w else None,
            nav_attempt=(self._nav_attempt
                         if self._active_seq is not None else 0),
            operator_action_required=(
                self._state == RobotState.ERROR
                or (w is not None and w.type == ConfirmType.HOME_UNLOADED)),
            message=self._message,
            orders=self.book.snapshot(),
        )

    # ======================================================= request events
    def submit_orders(self, tables: Sequence[str],
                      policy: int = ReturnPolicy.DEFAULT,
                      now: float = 0.0) -> tuple[Reply, list[Command]]:
        """Host submits one or more orders; accepted atomically (all or none)."""
        self._out = []
        reply = self._submit(list(tables), policy, now)
        return reply, self._flush()

    def cancel_order(self, order_id: str,
                     now: float = 0.0) -> tuple[Reply, list[Command]]:
        self._out = []
        reply = self._cancel(order_id, now)
        return reply, self._flush()

    def confirm(self, confirm_type: int, batch_id: str, location: str,
                order_ids: Sequence[str] = (),
                now: float = 0.0) -> tuple[Reply, list[Command]]:
        """Kitchen loaded / customer received / operator unloaded at home.

        Empty ``order_ids`` means every order still expected at this stop.
        """
        self._out = []
        reply = self._confirm(confirm_type, batch_id, location,
                              list(order_ids), now)
        return reply, self._flush()

    def resume(self, now: float = 0.0) -> tuple[Reply, list[Command]]:
        """Leave ERROR after an operator intervention: try home again."""
        self._out = []
        if self._state != RobotState.ERROR:
            reply = Reply(False, 1, 'not in ERROR')
        else:
            self._log('info', 'resume requested: retrying HOME')
            self._state = RobotState.NAVIGATING
            self._stop = None
            self._replan(now)
            reply = Reply(True, 0, 'resumed')
        return reply, self._flush()

    # ==================================================== navigation events
    def on_nav_goal_response(self, seq: int, accepted: bool,
                             now: float = 0.0) -> list[Command]:
        self._out = []
        if seq != self._active_seq:
            if accepted:
                # Accepted after we abandoned it: an orphan goal (§11.1).
                self._log('warn', f'orphan goal seq={seq} accepted late: '
                                  'cancelling it')
                self._out.append(CancelNav(seq))
            else:
                self._log('debug', f'stale goal response seq={seq} ignored')
        elif not accepted:
            self._nav_failed(now, 'goal rejected', cancel=False)
        return self._flush()

    def on_nav_result(self, seq: int, outcome: NavOutcome,
                      now: float = 0.0) -> list[Command]:
        self._out = []
        if seq != self._active_seq:
            self._log('debug', f'stale nav result seq={seq} '
                               f'({outcome.value}) ignored')
        elif outcome == NavOutcome.SUCCEEDED:
            stop = self._stop
            self._end_attempt(cancel=False)
            self._arrive(stop, now)
        else:
            # ABORTED, or CANCELED by someone else while still current.
            self._nav_failed(now, outcome.value.lower(), cancel=False)
        return self._flush()

    # ========================================================= timer events
    def on_timer(self, kind: TimerKind, token: int,
                 now: float = 0.0) -> list[Command]:
        self._out = []
        if kind == TimerKind.NAV_WATCHDOG:
            if (token == self._active_seq and self._nav_deadline is not None
                    and now + _EPS >= self._nav_deadline):
                self._nav_failed(now, 'watchdog timeout', cancel=True)
            else:
                self._log('debug', f'stale watchdog token={token} ignored')
        elif kind == TimerKind.WAIT:
            w = self._wait
            if (w is not None and token == w.token and w.deadline is not None
                    and now + _EPS >= w.deadline):
                self._wait_timed_out(now)
            else:
                self._log('debug', f'stale wait timer token={token} ignored')
        elif kind == TimerKind.BATCH_WINDOW:
            bt = self._batch_timer
            if bt is not None and token == bt[0] and now + _EPS >= bt[1]:
                self._form_batch(now)
            else:
                self._log('debug', f'stale batch timer token={token} ignored')
        return self._flush()

    # ============================================================ internals
    # --- requests ----------------------------------------------------------
    def _submit(self, tables: list[str], policy: int, now: float) -> Reply:
        if not tables:
            return Reply(False, SubmitCode.EMPTY_REQUEST, 'no tables given')
        unknown = [t for t in tables if t not in self.cfg.tables]
        if unknown:
            return Reply(False, SubmitCode.UNKNOWN_TABLE,
                         f'unknown table(s): {", ".join(unknown)}')
        try:
            policy = ReturnPolicy(policy)
        except ValueError:
            return Reply(False, SubmitCode.INVALID_POLICY,
                         f'invalid return policy {policy}')
        if policy == ReturnPolicy.DEFAULT:
            policy = self.cfg.default_return_policy

        ids = tuple(self.book.add(t, policy).order_id for t in tables)
        self._log('info', f'accepted {", ".join(ids)} for '
                          f'{", ".join(tables)} ({policy.name})')

        if self._state == RobotState.IDLE:
            self._state = RobotState.BATCHING
            if self.cfg.batch_window_sec <= 0 or self._tray_full():
                self._form_batch(now)
            else:
                self._token += 1
                self._batch_timer = (self._token,
                                     now + self.cfg.batch_window_sec)
                self._out.append(StartTimer(TimerKind.BATCH_WINDOW,
                                            self._token,
                                            self.cfg.batch_window_sec))
                self._message = 'collecting orders for the next batch'
        elif self._state == RobotState.BATCHING:
            if self._tray_full():
                self._form_batch(now)
        elif self._stop is not None and self._stop.purpose == Purpose.PICKUP:
            self._join_batch(now)
        # otherwise the orders stay PENDING for the next batch (§13)
        return Reply(True, SubmitCode.ACCEPTED, 'accepted', ids)

    def _cancel(self, order_id: str, now: float) -> Reply:
        order = self.book.get(order_id)
        if order is None:
            return Reply(False, CancelCode.UNKNOWN_ORDER,
                         f'unknown order {order_id}')
        if order.finished:
            return Reply(False, CancelCode.ALREADY_FINISHED,
                         f'{order_id} is already {order.status.name}')
        self.book.cancel(order_id)
        self._log('info', f'cancelled {order_id} ({order.table}, was '
                          f'{order.status.name}, food {order.food.name})')

        w = self._wait
        if self._state == RobotState.BATCHING:
            if not self.book.pending():
                self._clear_batch_timer()
                self._state = RobotState.IDLE
                self._message = 'idle at home'
        elif w is not None and order_id in w.expected:
            w.expected.remove(order_id)
            if not w.expected:
                self._close_wait()
                self._replan(now)
        elif self._active_seq is not None:
            # Rule 4 of §8.2: recompute; pre-empt only if the answer changed.
            self._replan(now)
        return Reply(True, CancelCode.ACCEPTED, 'cancelled', (order_id,))

    def _confirm(self, type_: int, batch_id: str, location: str,
                 order_ids: list[str], now: float) -> Reply:
        try:
            ctype = ConfirmType(type_)
        except ValueError:
            return self._reject(ConfirmCode.WRONG_TYPE,
                                f'unknown confirmation type {type_}')
        if not batch_id or batch_id != self._batch_id:
            return self._reject(ConfirmCode.STALE_BATCH,
                                f'batch {batch_id!r} is not the current '
                                f'batch {self._batch_id!r}')
        w = self._wait
        if w is None:
            return self._reject(ConfirmCode.NOT_WAITING,
                                'not waiting for a confirmation')
        if ctype != w.type:
            return self._reject(ConfirmCode.WRONG_TYPE,
                                f'expected {w.type.name}, got {ctype.name}')
        if location != w.location:
            return self._reject(ConfirmCode.WRONG_LOCATION,
                                f'waiting at {w.location}, not {location}')
        ids = list(dict.fromkeys(order_ids)) or list(w.expected)
        for oid in ids:
            if oid in w.confirmed:
                return self._reject(ConfirmCode.DUPLICATE,
                                    f'{oid} already confirmed')
            if oid not in w.expected:
                return self._reject(ConfirmCode.UNKNOWN_ORDER,
                                    f'{oid} is not expected at {location}')
        self._accept(ids, now)
        return Reply(True, ConfirmCode.ACCEPTED, 'confirmed', tuple(ids))

    def _reject(self, code: ConfirmCode, why: str) -> Reply:
        self._log('warn', f'confirmation rejected ({code.name}): {why}')
        return Reply(False, code, why)

    # --- batches -----------------------------------------------------------
    def _tray_full(self) -> bool:
        cap = self.cfg.tray_capacity
        return cap > 0 and len(self.book.pending()) >= cap

    def _clear_batch_timer(self) -> None:
        if self._batch_timer is not None:
            self._batch_timer = None
            self._out.append(CancelTimer(TimerKind.BATCH_WINDOW))

    def _form_batch(self, now: float) -> None:
        self._clear_batch_timer()
        pending = self.book.pending()
        if not pending:
            self._state = RobotState.IDLE
            self._message = 'idle at home'
            return
        cap = self.cfg.tray_capacity
        take = pending[:cap] if cap else pending
        self._batch_counter += 1
        self._batch_id = f'b{self._batch_counter}'
        self._kitchen_return_failed = False
        for o in take:
            self.book.assign(o.order_id, self._batch_id)
        self._log('info', f'batch {self._batch_id} formed: '
                          + ', '.join(f'{o.order_id}->{o.table}' for o in take))
        self._state = RobotState.NAVIGATING   # transitional; _replan decides
        self._replan(now)

    def _join_batch(self, now: float) -> None:
        """Orders arriving before pickup join the current batch (§13.3)."""
        in_batch = [o for o in self.book.in_batch(self._batch_id)
                    if o.status == OrderStatus.ASSIGNED]
        cap = self.cfg.tray_capacity
        space = cap - len(in_batch) if cap else len(self.book.pending())
        joined = self.book.pending()[:max(space, 0)]
        for o in joined:
            self.book.assign(o.order_id, self._batch_id)
            if self._wait is not None:            # waiting at the kitchen
                self._wait.expected.append(o.order_id)
        if joined:
            self._log('info', 'joined batch before pickup: '
                              + ', '.join(o.order_id for o in joined))
        self._replan(now)   # the answer is still the kitchen: no pre-emption

    def _close_batch(self, now: float) -> None:
        self._log('info', f'batch {self._batch_id} closed at home')
        self._batch_id = ''
        self._stop = None
        self._kitchen_return_failed = False
        self._nav_attempt = 0
        if self.book.pending():
            self._form_batch(now)    # they have already waited (§13.4)
        else:
            self._state = RobotState.IDLE
            self._message = 'idle at home'

    # --- planning and navigation -----------------------------------------
    def _replan(self, now: float) -> None:
        """Ask the decision rule where to go; act only if the answer changed."""
        if self._state == RobotState.ERROR or self._wait is not None:
            return    # never leave an open window early; ERROR needs resume
        target = next_stop(self.book, kitchen=self.cfg.kitchen,
                           home=self.cfg.home,
                           kitchen_return_failed=self._kitchen_return_failed)
        if self._active_seq is not None:
            if target == self._stop:
                return                            # no goal churn
            self._log('info', f'pre-empting {self._stop} for {target}')
            self._end_attempt(cancel=True)
        if self._location == target.location:
            self._arrive(target, now)             # already there
        else:
            self._start_nav(target, now, retry=False)

    def _start_nav(self, stop: Stop, now: float, retry: bool) -> None:
        self._seq += 1
        self._active_seq = self._seq
        self._nav_attempt = self._nav_attempt + 1 if retry else 1
        self._stop = stop
        self._state = RobotState.NAVIGATING
        self._location = None
        self._out.append(Navigate(self._seq, stop.location, stop.purpose))
        timeout = self.cfg.nav_goal_timeout_sec
        if timeout > 0:
            self._nav_deadline = now + timeout
            self._out.append(StartTimer(TimerKind.NAV_WATCHDOG, self._seq,
                                        timeout))
        self._message = (f'navigating to {stop.location} '
                         f'({stop.purpose.value}), attempt {self._nav_attempt}')

    def _end_attempt(self, cancel: bool) -> None:
        """Invalidate the current attempt *first*: replies after this are
        stale by construction (§11.2)."""
        seq = self._active_seq
        self._active_seq = None
        self._nav_deadline = None
        if seq is None:
            return
        if cancel:
            self._out.append(CancelNav(seq))
        if self.cfg.nav_goal_timeout_sec > 0:
            self._out.append(CancelTimer(TimerKind.NAV_WATCHDOG))

    def _nav_failed(self, now: float, why: str, cancel: bool) -> None:
        stop = self._stop
        self._end_attempt(cancel=cancel)
        if self._nav_attempt <= self.cfg.nav_max_retries:
            self._log('warn', f'navigation to {stop} failed ({why}); retry '
                              f'{self._nav_attempt}/{self.cfg.nav_max_retries}')
            self._start_nav(stop, now, retry=True)
            return
        self._log('error', f'navigation to {stop} failed ({why}); '
                           'retries exhausted')
        self._location = None
        if stop.purpose == Purpose.PICKUP:
            for o in self.book.assigned():
                self.book.fail(o.order_id, FailReason.NAV_FAILED)
        elif stop.purpose == Purpose.DELIVER:
            for o in self.book.in_delivery():
                if o.table == stop.location:
                    self.book.fail(o.order_id, FailReason.NAV_FAILED)
        elif stop.purpose == Purpose.RETURN:
            self._kitchen_return_failed = True
        else:   # HOME unreachable: hold position until an operator resumes
            self._state = RobotState.ERROR
            self._message = 'HOME unreachable: operator action required'
            return
        self._replan(now)

    # --- arrival and waiting ---------------------------------------------
    def _arrive(self, stop: Stop, now: float) -> None:
        self._location = stop.location
        self._stop = stop
        self._nav_attempt = 0
        self._log('info', f'arrived {stop}')
        cfg = self.cfg
        if stop.purpose == Purpose.PICKUP:
            expected = [o.order_id for o in self.book.assigned()]
            self._open_wait(ConfirmType.KITCHEN_LOADED, stop.location, expected,
                            cfg.kitchen_timeout_sec, now,
                            synthesise=not cfg.require_kitchen_confirmation)
        elif stop.purpose == Purpose.DELIVER:
            expected = [o.order_id for o in self.book.in_delivery()
                        if o.table == stop.location]
            if not expected:          # defensive: nothing left for this table
                self._replan(now)
                return
            self._open_wait(ConfirmType.TABLE_RECEIVED, stop.location, expected,
                            cfg.table_timeout_sec, now,
                            synthesise=not cfg.require_table_confirmation)
        elif stop.purpose == Purpose.RETURN:
            for o in self.book.cargo():
                if o.return_policy != ReturnPolicy.VIA_KITCHEN:
                    continue        # DIRECT_HOME food stays on board (§9)
                self.book.return_to_kitchen(o.order_id)
                self._log('info', f'{o.order_id} food returned to kitchen')
            self._replan(now)
        else:  # HOME
            cargo = [o.order_id for o in self.book.cargo()]
            if cargo:
                self._open_wait(ConfirmType.HOME_UNLOADED, stop.location, cargo,
                                None, now,
                                synthesise=cfg.auto_unload_at_home)
            else:
                self._close_batch(now)

    def _open_wait(self, ctype: ConfirmType, location: str,
                   expected: list[str], timeout: float | None, now: float,
                   synthesise: bool) -> None:
        self._token += 1
        use_timer = timeout is not None and not synthesise
        self._wait = WaitWindow(
            type=ctype, location=location, batch_id=self._batch_id,
            expected=list(expected), token=self._token,
            deadline=now + timeout if use_timer else None)
        self._state = RobotState.WAITING
        if use_timer:
            self._out.append(StartTimer(TimerKind.WAIT, self._token, timeout))
        if ctype == ConfirmType.HOME_UNLOADED:
            self._message = ('operator: unload undelivered food '
                             f'({", ".join(expected)}) and confirm HOME_UNLOADED')
        else:
            self._message = (f'waiting at {location} for {ctype.name} '
                             f'({", ".join(expected)})')
        if synthesise:
            # Confirmation not required: same code path as a real one (§3.2 A1).
            self._accept(list(expected), now)

    def _accept(self, ids: list[str], now: float) -> None:
        w = self._wait
        if w.type == ConfirmType.KITCHEN_LOADED:
            loaded = set(ids)
            for oid in w.expected:
                if oid in loaded:
                    self.book.load(oid)
                else:
                    self.book.unassign(oid)     # back to PENDING (§3.2 A4)
                    self._log('info', f'{oid} not loaded: re-queued')
            self._close_wait()
            self._replan(now)
            return
        for oid in ids:
            if w.type == ConfirmType.TABLE_RECEIVED:
                self.book.hand_over(oid)
            else:
                self.book.unload_at_home(oid)
            w.expected.remove(oid)
            w.confirmed.add(oid)
        if w.expected:
            return                               # window stays open
        self._close_wait()
        if w.type == ConfirmType.HOME_UNLOADED:
            self._close_batch(now)
        else:
            self._replan(now)

    def _wait_timed_out(self, now: float) -> None:
        w = self._wait
        reason = (FailReason.KITCHEN_TIMEOUT
                  if w.type == ConfirmType.KITCHEN_LOADED
                  else FailReason.TABLE_TIMEOUT)
        for oid in w.expected:
            self.book.fail(oid, reason)
        self._log('warn', f'{w.type.name} timed out at {w.location}: '
                          f'{", ".join(w.expected)} failed ({reason.name})')
        self._wait = None        # timer already fired: nothing to cancel
        self._state = RobotState.NAVIGATING
        self._replan(now)

    def _close_wait(self) -> None:
        if self._wait.deadline is not None:
            self._out.append(CancelTimer(TimerKind.WAIT))
        self._wait = None
        self._state = RobotState.NAVIGATING     # transitional; _replan decides

    # --- output ------------------------------------------------------------
    def _log(self, level: str, text: str) -> None:
        self._out.append(Log(level, text))

    def _flush(self) -> list[Command]:
        status = self.status()
        if status != self._published:
            self._published = status
            self._out.append(PublishStatus(status))
        out, self._out = self._out, []
        return out
