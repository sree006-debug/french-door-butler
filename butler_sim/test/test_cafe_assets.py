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

"""Static checks of the simulation assets (no Gazebo needed, milliseconds).

* the committed world, map and poses are exactly what the generator produces;
* every service pose has clearance, and is reachable from home for a robot of
  Nav2's radius (breadth-first search on the map);
* the robot model, the bridge and the launch file are consistent.
"""

import collections
import math
import os
import sys
import xml.etree.ElementTree as ET

import pytest

PKG = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.dont_write_bytecode = True     # keep the source tree free of __pycache__
sys.path.insert(0, os.path.join(PKG, 'scripts'))
import generate_cafe as gen  # noqa: E402

ROBOT_RADIUS = 0.22          # nav2_params.yaml robot_radius


def _read(rel, mode='r'):
    with open(os.path.join(PKG, rel), mode) as f:
        return f.read()


@pytest.mark.parametrize('rel', sorted(gen.outputs()))
def test_committed_files_match_generator(rel):
    assert _read(rel, 'rb') == gen.outputs()[rel], \
        f'{rel} is stale: run scripts/generate_cafe.py'


def test_world_is_valid_sdf_with_all_places():
    root = ET.fromstring(_read('worlds/cafe.sdf'))
    world = root.find('world')
    assert world.get('name') == 'cafe'
    names = {m.get('name') for m in world.findall('model')}
    assert {'kitchen_counter', 'table1', 'table2', 'table3', 'floor'} <= names
    assert {f'marker_{n}' for n in gen.POSES} <= names
    plugins = {p.get('name').split('::')[-1] for p in world.findall('plugin')}
    assert {'Physics', 'SceneBroadcaster', 'UserCommands', 'Sensors'} <= plugins


@pytest.mark.parametrize('name', sorted(gen.POSES))
def test_service_pose_has_clearance(name):
    x, y, _ = gen.POSES[name]
    assert gen.clearance(x, y) >= ROBOT_RADIUS + 0.25


def _grid():
    m = gen.MAP
    rows = gen.map_cells()
    return m, [[v for v in row] for row in rows[::-1]]   # row 0 = min y


def _cell(m, x, y):
    return (int((y - m['ymin']) / m['resolution']),
            int((x - m['xmin']) / m['resolution']))


def test_every_place_is_reachable_from_home():
    m, grid = _grid()
    r = int(math.ceil(ROBOT_RADIUS / m['resolution']))
    occ = [(i, j) for i, row in enumerate(grid) for j, v in enumerate(row)
           if v != gen.FREE]
    blocked = set()
    for i, j in occ:                       # inflate by the robot radius
        for di in range(-r, r + 1):
            for dj in range(-r, r + 1):
                if di * di + dj * dj <= r * r:
                    blocked.add((i + di, j + dj))
    start = _cell(m, *gen.POSES['home'][:2])
    seen, queue = {start}, collections.deque([start])
    while queue:
        i, j = queue.popleft()
        for n in ((i + 1, j), (i - 1, j), (i, j + 1), (i, j - 1)):
            if n not in seen and n not in blocked and \
                    0 <= n[0] < m['height'] and 0 <= n[1] < m['width']:
                seen.add(n)
                queue.append(n)
    for name, (x, y, _) in gen.POSES.items():
        assert _cell(m, x, y) in seen, f'{name} unreachable'


def test_map_marks_obstacles_and_free_space():
    m, grid = _grid()
    i, j = _cell(m, 3.5, -1.9)             # table2 centre
    assert grid[i][j] == gen.OCCUPIED
    i, j = _cell(m, 0.0, 0.0)              # home
    assert grid[i][j] == gen.FREE


def test_robot_model():
    root = ET.fromstring(_read('urdf/butler_waffle.urdf'))
    links = {link.get('name') for link in root.findall('link')}
    assert {'base_footprint', 'base_link', 'base_scan', 'wheel_left_link',
            'wheel_right_link'} <= links
    plugins = {p.get('name').split('::')[-1]: p
               for g in root.findall('gazebo') for p in g.findall('plugin')}
    dd = plugins['DiffDrive']
    assert dd.findtext('topic') == '/cmd_vel'
    assert dd.findtext('odom_topic') == '/odom'
    assert (dd.findtext('frame_id'), dd.findtext('child_frame_id')) == (
        'odom', 'base_footprint')
    assert 'JointStatePublisher' in plugins
    sensor = next(s for g in root.findall('gazebo') for s in g.findall('sensor'))
    assert sensor.get('type') == 'gpu_lidar'
    assert sensor.findtext('topic') == '/scan'
    assert sensor.findtext('ignition_frame_id') == 'base_scan'


def test_bridge_matches_model_topics():
    import yaml
    entries = yaml.safe_load(_read('config/bridge.yaml'))
    topics = {e['ros_topic_name']: e for e in entries}
    assert set(topics) == {'/clock', '/cmd_vel', '/odom', '/tf', '/scan',
                           '/joint_states', '/overhead_camera'}
    assert topics['/cmd_vel']['direction'] == 'ROS_TO_GZ'
    assert all(e['direction'] == 'GZ_TO_ROS' for t, e in topics.items()
               if t != '/cmd_vel')
    assert all(e['ros_topic_name'] == e['gz_topic_name'] for e in entries)


def test_manager_params_use_generated_poses():
    import yaml
    p = yaml.safe_load(_read('config/butler_cafe.yaml'))
    locs = p['butler_manager']['ros__parameters']['locations']
    for name, pose in gen.POSES.items():
        assert locs[name] == pytest.approx(list(pose), abs=1e-3)


def test_nav2_params_differ_from_upstream_only_in_initial_pose():
    import yaml
    p = yaml.safe_load(_read('config/nav2_params.yaml'))
    amcl = p['amcl']['ros__parameters']
    assert amcl['set_initial_pose'] is True
    assert amcl['initial_pose'] == {'x': 0.0, 'y': 0.0, 'z': 0.0, 'yaw': 0.0}
    assert p['local_costmap']['local_costmap']['ros__parameters'][
        'robot_radius'] == ROBOT_RADIUS
