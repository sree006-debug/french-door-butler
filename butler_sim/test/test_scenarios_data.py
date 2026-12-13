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

"""Checks of scenarios/scenarios.yaml (no simulator needed, milliseconds).

* the file loads and validates with the runner's own loader;
* the seven assessment scenarios and both return policies are covered;
* every scenario that also exists at CORE level (butler_robot/test/
  test_scenarios.py, same id) has the same orders, confirmations,
  cancellations, configuration, route, goals, pre-emptions and final order
  states, so simulation expectations can never drift from the tested core.
"""

import os
import sys

import pytest

pytest.importorskip('rclpy')
PKG = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
REPO = os.path.dirname(PKG)
sys.dont_write_bytecode = True
sys.path.insert(0, os.path.join(PKG, 'scripts'))
import scenario_runner as runner  # noqa: E402

DATA = os.path.join(PKG, 'scenarios', 'scenarios.yaml')
_, SCENARIOS = runner.load_scenarios(DATA)
BY_ID = {s['id']: s for s in SCENARIOS}
SIM_DEFAULT_KEYS = {'kitchen_timeout_sec', 'table_timeout_sec', 'batch_window_sec'}


def _core():
    for p in (os.path.join(REPO, 'butler_robot'), os.path.join(REPO, 'butler_robot', 'test')):
        if p not in sys.path:
            sys.path.insert(0, p)
    mod = pytest.importorskip('test_scenarios')
    return {s.id: s for s in mod.SCENARIOS}


def test_assessment_scenarios_covered():
    required = {'S1', 'S2K', 'S2T', 'S3A', 'S3B', 'S4A', 'S4B', 'S5', 'S6', 'S7'}
    assert required <= set(BY_ID)
    policies = {o['policy'] for s in SCENARIOS for o in s['orders']}
    assert {'via_kitchen', 'direct_home'} <= policies
    assert any(s['expect']['nav_failed'] for s in SCENARIOS)
    stale = {a.get('expect') for s in SCENARIOS for a in s['actions'] if a['do'] == 'confirm'}
    assert {'WRONG_LOCATION', 'STALE_BATCH', 'WRONG_TYPE', 'NOT_WAITING'} <= stale


@pytest.mark.parametrize('sid', [s['id'] for s in SCENARIOS if not s.get('sim_only')])
def test_matches_core_scenario(sid):
    core = _core()
    assert sid in core, f'{sid} has no CORE counterpart; mark it sim_only'
    c, y = core[sid], BY_ID[sid]
    exp = y['expect']
    assert [(o['tables'], runner.POLICY[o['policy']]) for o in y['orders']] == \
        [(list(t), int(p)) for t, p in c.orders]
    assert set(y['confirm_at']) == set(c.confirm_at)
    cancels = {a['when']['location']: a['table'] for a in y['actions']
               if a['do'] == 'cancel' and a['when']['state'] == 'NAVIGATING'}
    assert cancels == c.cancel_when_heading_to
    overrides = {k: v for k, v in y['config'].items() if k not in SIM_DEFAULT_KEYS}
    assert overrides == c.config
    assert exp['route'] == c.arrivals
    assert exp['goals'] == (c.goals if c.goals is not None else c.arrivals[1:])
    assert exp['preempted'] == c.preempted
    assert exp['end_state'] == c.end_state.name
    for table, (status, food, reason) in exp['orders'].items():
        assert c.final[table] == tuple(
            type(v)[n] for v, n in zip(c.final[table], (status, food, reason))), table
    assert set(exp['orders']) == set(c.final)


def test_expected_results_follow_occurrences():
    exp = dict(goals=['kitchen', 'table2', 'table2', 'kitchen'], preempted=['kitchen'],
               nav_failed=['table2'])
    assert runner._expected_results(exp) == ['PREEMPTED', 'ABORTED', 'SUCCEEDED',
                                             'SUCCEEDED']


def test_validation_rejects_bad_data():
    bad = dict(id='X', orders=[{'tables': ['table1'], 'policy': 'nowhere'}],
               actions=[], expect=dict(route=['home'], goals=[], preempted=[],
                                       nav_failed=[], orders={}, end_state='IDLE'))
    with pytest.raises(AssertionError):
        runner.validate(bad)


def test_overrides_are_nested_for_the_params_file():
    assert runner.nest({'locations.table2': [1.0, 2.0, 0.0], 'tray_capacity': 2}) == {
        'locations': {'table2': [1.0, 2.0, 0.0]}, 'tray_capacity': 2}
