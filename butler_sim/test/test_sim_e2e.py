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

"""Opt-in end-to-end test: real Gazebo + Nav2 + butler_manager (minutes).

Skipped unless BUTLER_SIM_E2E=1 and the workspace is built and sourced.
Starts cafe_sim.launch.py headless in its own process group, runs
sim_route_check.py against it and always tears the whole group down.
"""

import os
import signal
import subprocess
import time

import pytest

pytestmark = pytest.mark.skipif(os.environ.get('BUTLER_SIM_E2E') != '1',
                                reason='set BUTLER_SIM_E2E=1 to run the simulation')


def test_full_route_through_cafe():
    launch = subprocess.Popen(
        ['ros2', 'launch', 'butler_sim', 'cafe_sim.launch.py', 'gui:=false'],
        stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, start_new_session=True)
    try:
        time.sleep(20.0)
        assert launch.poll() is None, 'simulation launch exited early'
        check = subprocess.run(
            ['ros2', 'run', 'butler_sim', 'sim_route_check.py', '--timeout', '600'],
            capture_output=True, text=True, timeout=700)
        print(check.stdout, check.stderr)
        assert check.returncode == 0, check.stdout + check.stderr
        assert 'ROUTE home -> kitchen -> table1 -> table2 -> table3 -> home' in check.stdout
        assert "NAV_GOALS 5 ['SUCCEEDED'" in check.stdout
    finally:
        os.killpg(launch.pid, signal.SIGTERM)
        try:
            launch.wait(timeout=30)
        except subprocess.TimeoutExpired:
            os.killpg(launch.pid, signal.SIGKILL)
            launch.wait()
