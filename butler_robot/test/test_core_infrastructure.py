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

"""Configuration, invariant checkers, status publishing and core purity."""

import ast
import pathlib
from dataclasses import replace

import pytest

from butler_robot.core import (
    ConfigError, FoodState as F, InvariantMonitor, Mission, MissionConfig,
    NavOutcome, OrderStatus as S, PublishStatus, ReturnPolicy, check_status)

CORE_DIR = pathlib.Path(__file__).resolve().parents[1] / 'butler_robot' / 'core'
ALLOWED_IMPORTS = {'__future__', 'dataclasses', 'enum', 'typing'}


# ------------------------------------------------------------------ purity
def _imports(path):
    for node in ast.walk(ast.parse(path.read_text())):
        if isinstance(node, ast.Import):
            for a in node.names:
                yield a.name.split('.')[0]
        elif isinstance(node, ast.ImportFrom) and node.level == 0:
            yield node.module.split('.')[0]


@pytest.mark.parametrize('path', sorted(CORE_DIR.glob('*.py')),
                         ids=lambda p: p.name)
def test_core_imports_no_ros_and_no_clock(path):
    """The core may use only these stdlib modules (no rclpy, no time)."""
    assert set(_imports(path)) <= ALLOWED_IMPORTS


def test_core_never_sleeps_or_reads_a_clock():
    for path in CORE_DIR.glob('*.py'):
        src = path.read_text()
        for banned in ('sleep(', 'time.time', 'datetime', 'monotonic'):
            assert banned not in src, f'{banned} in {path.name}'


# ------------------------------------------------------------------ config
def test_default_config_matches_design_section_14():
    c = MissionConfig()
    assert c.tables == ('table1', 'table2', 'table3')
    assert (c.kitchen_timeout_sec, c.table_timeout_sec) == (30.0, 30.0)
    assert c.default_return_policy == ReturnPolicy.VIA_KITCHEN
    assert (c.batch_window_sec, c.tray_capacity) == (3.0, 3)
    assert (c.nav_goal_timeout_sec, c.nav_max_retries) == (120.0, 1)
    assert c.require_kitchen_confirmation and c.require_table_confirmation
    assert not c.auto_unload_at_home


@pytest.mark.parametrize('bad', [
    dict(tables=()),
    dict(tables=('table1', 'table1')),
    dict(tables=('table1', 'kitchen')),
    dict(tables=('',)),
    dict(kitchen_timeout_sec=0.0),
    dict(table_timeout_sec=-1.0),
    dict(batch_window_sec=-0.1),
    dict(tray_capacity=-1),
    dict(nav_goal_timeout_sec=-5.0),
    dict(nav_max_retries=-1),
    dict(default_return_policy=ReturnPolicy.DEFAULT),
])
def test_invalid_config_is_rejected(bad):
    with pytest.raises(ConfigError):
        MissionConfig(**bad)


def test_tables_list_is_stored_as_tuple():
    assert MissionConfig(tables=['a', 'b']).tables == ('a', 'b')


# ----------------------------------------------------- status publishing
def test_status_is_published_only_on_change():
    m = Mission(MissionConfig(batch_window_sec=0.0))
    _, cmds = m.submit_orders(['table1'])
    assert sum(isinstance(c, PublishStatus) for c in cmds) == 1
    # a stale event changes nothing -> no publish
    assert not any(isinstance(c, PublishStatus)
                   for c in m.on_nav_result(99, NavOutcome.SUCCEEDED))


def test_status_snapshot_is_immutable():
    m = Mission()
    m.submit_orders(['table1'])
    st = m.status()
    with pytest.raises(Exception):
        st.orders[0].status = S.DELIVERED          # frozen dataclass


# ------------------------------------------- invariant checkers are real
def _status_with(order_changes=None, **status_changes):
    m = Mission(MissionConfig(batch_window_sec=0.0))
    m.submit_orders(['table1'])
    st = m.status()
    orders = st.orders
    if order_changes:
        orders = (replace(orders[0], **order_changes),)
    return replace(st, orders=orders, **status_changes)


def test_checker_accepts_a_valid_status():
    assert check_status(_status_with(), 3) == []


@pytest.mark.parametrize('bad', [
    dict(order_changes=dict(food=F.ON_BOARD)),        # ASSIGNED + ON_BOARD
    dict(order_changes=dict(status=S.DELIVERED)),     # DELIVERED + NOT_LOADED
    dict(batch_id=''),                                # active order, no batch
])
def test_checker_detects_violations(bad):
    assert check_status(_status_with(**bad), 3) != []


def test_monitor_detects_backward_food_and_reopened_orders():
    mon = InvariantMonitor()
    delivered = _status_with(order_changes=dict(status=S.DELIVERED,
                                                food=F.HANDED_OVER))
    assert mon.check(delivered) == []
    back = _status_with(order_changes=dict(status=S.IN_DELIVERY,
                                           food=F.ON_BOARD))
    errors = mon.check(back)
    assert any('finished' in e for e in errors)
    assert any('not forward' in e for e in errors)
