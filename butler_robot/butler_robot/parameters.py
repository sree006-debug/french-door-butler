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

"""Declare and read the butler parameters (design §14).

Produces the core's ``MissionConfig`` plus what only the shell needs: the frame,
the location poses and the Nav2 action name.
"""

from __future__ import annotations

from dataclasses import dataclass

from rcl_interfaces.msg import ParameterDescriptor, ParameterType
from rclpy.node import Node

from .core import ConfigError, MissionConfig, ReturnPolicy

_POLICIES = {'via_kitchen': ReturnPolicy.VIA_KITCHEN,
             'direct_home': ReturnPolicy.DIRECT_HOME}

# name -> default (types follow the defaults)
_SCALARS = {
    'frame_id': 'map',
    'home': 'home',
    'kitchen': 'kitchen',
    'require_kitchen_confirmation': True,
    'require_table_confirmation': True,
    'kitchen_timeout_sec': 30.0,
    'table_timeout_sec': 30.0,
    'default_return_policy': 'via_kitchen',
    'auto_unload_at_home': False,
    'batch_window_sec': 3.0,
    'tray_capacity': 3,
    'nav_goal_timeout_sec': 120.0,
    'nav_max_retries': 1,
    'nav_action_name': 'navigate_to_pose',
}


@dataclass(frozen=True)
class ShellConfig:
    mission: MissionConfig
    frame_id: str
    poses: dict          # location name -> (x, y, yaw)
    nav_action_name: str


def declare_locations(node: Node, names) -> None:
    desc = ParameterDescriptor(type=ParameterType.PARAMETER_DOUBLE_ARRAY,
                               description='service pose [x, y, yaw] in frame_id')
    for name in names:
        node.declare_parameter(f'locations.{name}', None, desc)


def load(node: Node) -> ShellConfig:
    """Declare all parameters on ``node`` and validate them.

    Raises ``ConfigError`` with a readable message on any problem.
    """
    for name, default in _SCALARS.items():
        node.declare_parameter(name, default)
    node.declare_parameter('tables', ['table1', 'table2', 'table3'])
    p = {n: node.get_parameter(n).value for n in list(_SCALARS) + ['tables']}

    policy = _POLICIES.get(str(p['default_return_policy']).lower())
    if policy is None:
        raise ConfigError(f"default_return_policy must be one of {list(_POLICIES)}, "
                          f"got {p['default_return_policy']!r}")
    mission = MissionConfig(
        tables=tuple(p['tables']), home=p['home'], kitchen=p['kitchen'],
        require_kitchen_confirmation=p['require_kitchen_confirmation'],
        require_table_confirmation=p['require_table_confirmation'],
        kitchen_timeout_sec=float(p['kitchen_timeout_sec']),
        table_timeout_sec=float(p['table_timeout_sec']),
        default_return_policy=policy,
        auto_unload_at_home=p['auto_unload_at_home'],
        batch_window_sec=float(p['batch_window_sec']),
        tray_capacity=int(p['tray_capacity']),
        nav_goal_timeout_sec=float(p['nav_goal_timeout_sec']),
        nav_max_retries=int(p['nav_max_retries']))

    names = (mission.home, mission.kitchen) + mission.tables
    declare_locations(node, names)
    poses = {}
    for name in names:
        value = node.get_parameter(f'locations.{name}').value
        if value is None or len(value) != 3:
            raise ConfigError(f'parameter locations.{name} must be [x, y, yaw] '
                              f'(floats), got {value!r}')
        poses[name] = tuple(float(v) for v in value)
    return ShellConfig(mission=mission, frame_id=p['frame_id'], poses=poses,
                       nav_action_name=p['nav_action_name'])
