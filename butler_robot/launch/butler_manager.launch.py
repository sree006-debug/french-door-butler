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

"""Start butler_manager, optionally with fake_nav2 instead of a real Nav2."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    default_params = os.path.join(get_package_share_directory('butler_robot'),
                                  'config', 'butler.yaml')
    params = LaunchConfiguration('params_file')
    use_sim_time = LaunchConfiguration('use_sim_time')
    return LaunchDescription([
        DeclareLaunchArgument('params_file', default_value=default_params),
        DeclareLaunchArgument('use_fake_nav', default_value='true',
                              description='start fake_nav2 (no simulator)'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        Node(package='butler_robot', executable='butler_manager',
             name='butler_manager', output='screen',
             parameters=[params, {'use_sim_time': use_sim_time}]),
        Node(package='butler_robot', executable='fake_nav2', name='fake_nav2',
             output='screen', condition=IfCondition(LaunchConfiguration('use_fake_nav')),
             parameters=[params, {'use_sim_time': use_sim_time}]),
    ])
