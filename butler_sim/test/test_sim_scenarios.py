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

"""Opt-in: every scenario of scenarios.yaml in Gazebo + Nav2 (about 25 min).

Skipped unless BUTLER_SIM_E2E=1 and the workspace is built and sourced.
Starts the café simulation without butler_manager in its own process group,
runs scenario_runner.py (which starts one manager per scenario) and always
tears the group down. BUTLER_SIM_SCENARIOS=S1,S4B limits the set.
"""

import os
import signal
import subprocess
import time

import pytest

pytestmark = pytest.mark.skipif(os.environ.get('BUTLER_SIM_E2E') != '1',
                                reason='set BUTLER_SIM_E2E=1 to run the simulation')


def test_all_scenarios_in_gazebo():
    sim = subprocess.Popen(
        ['ros2', 'launch', 'butler_sim', 'cafe_sim.launch.py', 'gui:=false',
         'manager:=false'],
        stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, start_new_session=True)
    try:
        time.sleep(20.0)
        assert sim.poll() is None, 'simulation launch exited early'
        cmd = ['ros2', 'run', 'butler_sim', 'scenario_runner.py']
        for flag, env in (('--only', 'BUTLER_SIM_SCENARIOS'),
                          ('--report', 'BUTLER_SIM_REPORT'),
                          ('--snapshots', 'BUTLER_SIM_SNAPSHOTS'),
                          ('--logs', 'BUTLER_SIM_LOGS')):
            if os.environ.get(env):
                cmd += [flag, os.environ[env]]
        run = subprocess.run(cmd, capture_output=True, text=True, timeout=3300)
        print(run.stdout, run.stderr)
        assert run.returncode == 0, run.stdout[-4000:] + run.stderr[-2000:]
    finally:
        os.killpg(sim.pid, signal.SIGTERM)
        try:
            sim.wait(timeout=30)
        except subprocess.TimeoutExpired:
            os.killpg(sim.pid, signal.SIGKILL)
            sim.wait()
