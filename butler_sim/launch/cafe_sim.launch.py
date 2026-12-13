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

"""French Door Cafe simulation: Gazebo Fortress + robot + bridge [+ Nav2] [+ manager].

Arguments
  gui:=true|false      Gazebo GUI (false = headless server with headless rendering)
  nav:=true|false      start Nav2 (map server, AMCL, planner, controller, BT navigator)
  manager:=true|false  start butler_manager connected to Nav2 (requires nav:=true)
  rviz:=true|false     start RViz with the Nav2 default view
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    AppendEnvironmentVariable, DeclareLaunchArgument, IncludeLaunchDescription,
    OpaqueFunction, TimerAction)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _share(pkg, *parts):
    return os.path.join(get_package_share_directory(pkg), *parts)


def _gazebo(context):
    world = _share('butler_sim', 'worlds', 'cafe.sdf')
    headless = LaunchConfiguration('gui').perform(context).lower() != 'true'
    args = f'-r -v 2 {world}' + (' -s --headless-rendering' if headless else '')
    return [IncludeLaunchDescription(
        PythonLaunchDescriptionSource(_share('ros_gz_sim', 'launch',
                                             'gz_sim.launch.py')),
        launch_arguments={'gz_args': args}.items())]


def generate_launch_description():
    with open(_share('butler_sim', 'urdf', 'butler_waffle.urdf')) as f:
        robot_description = f.read()
    sim_time = {'use_sim_time': True}

    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('nav', default_value='true'),
        DeclareLaunchArgument('manager', default_value='true'),
        DeclareLaunchArgument('rviz', default_value='false'),

        # Lets Gazebo resolve package://turtlebot3_description meshes.
        AppendEnvironmentVariable(
            'IGN_GAZEBO_RESOURCE_PATH',
            os.path.dirname(get_package_share_directory('turtlebot3_description'))),

        OpaqueFunction(function=_gazebo),

        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': robot_description}, sim_time],
             output='screen'),

        Node(package='ros_gz_sim', executable='create', output='screen',
             arguments=['-name', 'butler', '-topic', 'robot_description',
                        '-x', '0.0', '-y', '0.0', '-z', '0.02', '-Y', '0.0']),

        Node(package='ros_gz_bridge', executable='parameter_bridge',
             name='cafe_bridge', output='screen',
             parameters=[{'config_file': _share('butler_sim', 'config',
                                                'bridge.yaml')}]),

        # Nav2 starts after the robot exists and /clock flows.
        TimerAction(period=5.0, condition=IfCondition(LaunchConfiguration('nav')),
                    actions=[IncludeLaunchDescription(
                        PythonLaunchDescriptionSource(
                            _share('nav2_bringup', 'launch', 'bringup_launch.py')),
                        launch_arguments={
                            'map': _share('butler_sim', 'maps', 'cafe.yaml'),
                            'params_file': _share('butler_sim', 'config',
                                                  'nav2_params.yaml'),
                            'use_sim_time': 'true',
                            'autostart': 'true',
                        }.items())]),

        TimerAction(period=8.0,
                    condition=IfCondition(LaunchConfiguration('manager')),
                    actions=[Node(
                        package='butler_robot', executable='butler_manager',
                        name='butler_manager', output='screen',
                        parameters=[_share('butler_robot', 'config', 'butler.yaml'),
                                    _share('butler_sim', 'config',
                                           'butler_cafe.yaml'),
                                    sim_time])]),

        Node(package='rviz2', executable='rviz2', output='screen',
             condition=IfCondition(LaunchConfiguration('rviz')),
             arguments=['-d', _share('nav2_bringup', 'rviz',
                                     'nav2_default_view.rviz')],
             parameters=[sim_time]),
    ])
