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

"""Commands the core asks the shell to execute (design §4.1).

The core never acts on the world itself. Every handler returns a list of these;
the rclpy shell (M3) or the test harness carries them out.
"""

from __future__ import annotations

from dataclasses import dataclass

from .model import MissionStatus, Purpose, TimerKind


@dataclass(frozen=True)
class Navigate:
    """Send a NavigateToPose goal. Tag every callback of it with ``seq``."""

    seq: int
    location: str
    purpose: Purpose


@dataclass(frozen=True)
class CancelNav:
    """Cancel the goal of attempt ``seq`` (fire and forget)."""

    seq: int


@dataclass(frozen=True)
class StartTimer:
    """(Re-)arm the one-shot timer of ``kind``; on expiry call
    ``Mission.on_timer(kind, token, now)``."""

    kind: TimerKind
    token: int
    delay: float


@dataclass(frozen=True)
class CancelTimer:
    kind: TimerKind


@dataclass(frozen=True)
class PublishStatus:
    status: MissionStatus


@dataclass(frozen=True)
class Log:
    level: str          # 'debug' | 'info' | 'warn' | 'error'
    text: str


Command = Navigate | CancelNav | StartTimer | CancelTimer | PublishStatus | Log
