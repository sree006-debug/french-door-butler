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

"""Mission configuration (design §14), without the ROS-only parts.

Poses, frame id and the action name belong to the shell; the core only needs
location *names* and the behaviour switches.
"""

from __future__ import annotations

from dataclasses import dataclass

from .model import ReturnPolicy


class ConfigError(ValueError):
    pass


@dataclass(frozen=True)
class MissionConfig:
    tables: tuple[str, ...] = ('table1', 'table2', 'table3')
    home: str = 'home'
    kitchen: str = 'kitchen'
    require_kitchen_confirmation: bool = True
    require_table_confirmation: bool = True
    kitchen_timeout_sec: float = 30.0
    table_timeout_sec: float = 30.0
    default_return_policy: ReturnPolicy = ReturnPolicy.VIA_KITCHEN
    auto_unload_at_home: bool = False
    batch_window_sec: float = 3.0
    tray_capacity: int = 3              # 0 = unlimited
    nav_goal_timeout_sec: float = 120.0  # 0 = watchdog disabled
    nav_max_retries: int = 1

    def __post_init__(self) -> None:
        # Accept any iterable for convenience, store an immutable tuple.
        object.__setattr__(self, 'tables', tuple(self.tables))
        self.validate()

    def validate(self) -> None:
        if not self.tables:
            raise ConfigError('at least one table is required')
        names = list(self.tables) + [self.home, self.kitchen]
        if any(not n for n in names):
            raise ConfigError('location names must be non-empty')
        if len(set(names)) != len(names):
            raise ConfigError(f'location names must be unique: {names}')
        if self.kitchen_timeout_sec <= 0 or self.table_timeout_sec <= 0:
            raise ConfigError('confirmation timeouts must be > 0')
        if self.batch_window_sec < 0:
            raise ConfigError('batch_window_sec must be >= 0')
        if self.tray_capacity < 0:
            raise ConfigError('tray_capacity must be >= 0 (0 = unlimited)')
        if self.nav_goal_timeout_sec < 0:
            raise ConfigError('nav_goal_timeout_sec must be >= 0 (0 = off)')
        if self.nav_max_retries < 0:
            raise ConfigError('nav_max_retries must be >= 0')
        if self.default_return_policy not in (ReturnPolicy.VIA_KITCHEN,
                                              ReturnPolicy.DIRECT_HOME):
            raise ConfigError('default_return_policy must be VIA_KITCHEN '
                              'or DIRECT_HOME')
