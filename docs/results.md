# Results: French Door Café Butler Robot

This document presents the verified results of the project in readable form. All
figures are taken from recorded evidence, not re-measured:

* **Scenario results (M5):** [`docs/evidence/m5_scenarios_report.json`](evidence/m5_scenarios_report.json),
  written by `scenario_runner.py --repeat 2`.
* **Route validation (M4) and test-suite results:** the final verification sections
  of [`docs/DEVELOPMENT_LOG.md`](DEVELOPMENT_LOG.md) (M4 and M5).

All results come from **simulation** (Gazebo Fortress + Nav2 on ROS 2 Humble). The
software has **not** been run on a physical robot.

---

## 1. Summary

| Item | Result |
|---|---|
| Assessment requirements | **7 of 7 pass** in Gazebo |
| Scenario entries for the requirements | 10 (S1, S2K, S2T, S3A, S3B, S4A, S4B, S5, S6, S7) |
| Additional validation entries | 2 (E18, NAV-FAIL) |
| Scenario runs (12 entries × 2 passes) | **24 / 24 passed** |
| Scenario checks | **358 / 358 passed** (179 per pass) |
| Outcome of pass 1 vs pass 2 | Identical (same goals, results, orders, replies, final state) |
| M4 route validation | 4 / 4 routes passed, **20 / 20 Nav2 goals SUCCEEDED** |
| `colcon test` (all 3 packages) | **224 test results, 0 errors, 0 failures**; the 224 include **2 skipped** opt-in simulation tests |
| Separate opt-in run limited to S4B | 40 tests, 0 failures, 0 skipped |

The 358 scenario checks are made by `scenario_runner.py`; they are separate from the
224 `colcon test` results.

## 2. How the results were produced

| Item | Value |
|---|---|
| Environment | Ubuntu 22.04, ROS 2 Humble, Gazebo Fortress, Nav2 (Humble `nav2_bringup` defaults; only the AMCL initial pose changed) |
| Isolation | Clean shell with only Humble sourced, private `ROS_DOMAIN_ID`, localhost only, separate build directory |
| Simulation | `ros2 launch butler_sim cafe_sim.launch.py manager:=false` |
| Runner | `ros2 run butler_sim scenario_runner.py --repeat 2 --report <file> --snapshots <dir> --logs <dir>` |
| Scenario data | `butler_sim/scenarios/scenarios.yaml` (kitchen and table timeouts 15 s sim time; 360 s sim-time limit per scenario) |
| Per scenario | A fresh `butler_manager` is started with the café poses and the scenario's parameter overrides; the runner acts as kitchen, customer and operator, reacting only to `/butler/status` |
| Duration | Scenario time per pass: 16.3 min (pass 1) and 16.1 min (pass 2), excluding simulation start-up |

### What each run checks

Every run is judged by the checks below; a run passes only if all of them pass.

| Check | Meaning |
|---|---|
| submit | The order request was accepted |
| finished in time | The robot finished within the sim-time limit |
| Nav2 goals | The sequence of goals sent to Nav2 equals the expected sequence |
| one Nav2 goal per manager goal | Every goal the manager sent reached Nav2 exactly once |
| Nav2 goal results | Each goal ended as expected (SUCCEEDED, ABORTED, or CANCELED/ABORTED for pre-empted goals) |
| goal pre-emptions | The number of pre-emptions the manager logged equals the expected number |
| route | The locations physically reached (robot pose from TF when each goal succeeded) |
| stop accuracy | Every successful stop within 0.35 m and 0.4 rad of the target pose |
| order *tableN* | Final order status, food state and failure reason, per order |
| confirm / cancel | The reply code of every scripted confirmation or cancellation |
| final robot state | `IDLE`, no open batch |
| all scripted actions fired | Every scripted confirmation and cancellation actually happened |
| status invariants | Consistency rules held on every `/butler/status` message |

## 3. Assessment scenarios

Notation: **H** home, **K** kitchen, **T1–T3** tables; **(K)** / **(T1)** = goal sent
but pre-empted. "Checks" and "sim time" are per run, given as pass 1 / pass 2.
Order results are *status / food state / reason*.

### Overview

| Req. | Entry | Route reached | Result | Checks | Sim time (s) |
|---|---|---|---|---|---|
| 1 | S1 | H→K→T1→H | ✅ 2/2 | 12 / 12 | 47.1 / 47.4 |
| 2 | S2K | H→K→H | ✅ 2/2 | 12 / 12 | 54.7 / 54.6 |
| 2 | S2T | H→K→T1→H | ✅ 2/2 | 14 / 14 | 62.2 / 62.7 |
| 3 | S3A | H→K→H | ✅ 2/2 | 12 / 12 | 55.1 / 55.1 |
| 3 | S3B | H→K→T1→K→H | ✅ 2/2 | 13 / 13 | 85.8 / 84.2 |
| 4 | S4A | H→(K)→H | ✅ 2/2 | 13 / 13 | 20.7 / 19.0 |
| 4 | S4B | H→K→(T1)→K→H | ✅ 2/2 | 14 / 14 | 52.4 / 51.8 |
| 5 | S5 | H→K→T1→T2→T3→H | ✅ 2/2 | 22 / 22 | 85.6 / 85.8 |
| 6 | S6 | H→K→T1→T2→T3→K→H | ✅ 2/2 | 18 / 18 | 114.5 / 108.0 |
| 7 | S7 | H→K→T1→T3→K→H | ✅ 2/2 | 18 / 18 | 92.6 / 87.6 |

In every run the robot ended `IDLE` at home with no open batch, and the status
invariants held on every message.

### Requirement 1: deliver without any confirmation (S1)

* **Setup:** kitchen and table confirmations disabled by parameter; arrival counts as
  confirmation.
* **Nav2 goals:** K, T1, H, all SUCCEEDED.
* **Orders:** table1 `DELIVERED / HANDED_OVER`.

### Requirement 2: wait for confirmation; on timeout return home (S2K, S2T)

* **S2K, nobody loads the food at the kitchen.** Goals K, H, all SUCCEEDED. After the
  15 s kitchen timeout the robot goes home. Table1 `FAILED / NOT_LOADED / KITCHEN_TIMEOUT`.
* **S2T, the table does not confirm (`DIRECT_HOME` policy).** Goals K, T1, H, all
  SUCCEEDED. After the 15 s table timeout the food goes home; the operator's
  `HOME_UNLOADED` confirmation is `ACCEPTED`. Table1 `FAILED / UNLOADED_AT_HOME / TABLE_TIMEOUT`.

### Requirement 3: no kitchen confirmation → home; no table confirmation → kitchen → home (S3A, S3B)

* **S3A, no kitchen confirmation.** Goals K, H, all SUCCEEDED. Table1
  `FAILED / NOT_LOADED / KITCHEN_TIMEOUT`.
* **S3B, the table does not confirm (`VIA_KITCHEN` policy).** Goals K, T1, K, H, all
  SUCCEEDED. The food is returned to the kitchen before the robot goes home. Table1
  `FAILED / RETURNED_TO_KITCHEN / TABLE_TIMEOUT`.

### Requirement 4: cancellation while driving (S4A, S4B)

* **S4A, cancelled on the way to the kitchen** (4 s into the trip). Cancel `ACCEPTED`.
  The kitchen goal is pre-empted (Nav2 result ABORTED, see §6) and the robot returns
  home; 1 pre-emption logged. Goals K (pre-empted), H SUCCEEDED. Table1
  `CANCELLED / NOT_LOADED`.
* **S4B, cancelled on the way to the table** (3 s into the trip). Cancel `ACCEPTED`.
  The table goal is pre-empted and the food goes back to the kitchen; 1 pre-emption
  logged. Goals K SUCCEEDED, T1 (pre-empted), K SUCCEEDED, H SUCCEEDED. Table1
  `CANCELLED / RETURNED_TO_KITCHEN`.

### Requirement 5: several orders → all tables → home (S5)

* **Nav2 goals:** K, T1, T2, T3, H, all SUCCEEDED: one batch, one pick-up, three
  deliveries.
* **Orders:** table1, table2 and table3 `DELIVERED / HANDED_OVER`.
* **Invalid confirmations, all rejected with the expected code:** wrong location
  (`WRONG_LOCATION`), batch `b99` (`STALE_BATCH`), kitchen-type confirmation at a
  table (`WRONG_TYPE`), and a late table confirmation after the robot left
  (`NOT_WAITING`).

### Requirement 6: one table does not confirm → skip it, kitchen → home (S6)

* **Nav2 goals:** K, T1, T2, T3, K, H, all SUCCEEDED.
* **Orders:** table1 `FAILED / RETURNED_TO_KITCHEN / TABLE_TIMEOUT`; table2 and table3
  `DELIVERED / HANDED_OVER`.
* Table1's late confirmation, sent after the robot left, is rejected with
  `NOT_WAITING`.

### Requirement 7: one order cancelled → skip it, kitchen → home (S7)

* **Nav2 goals:** K, T1, T3, K, H, all SUCCEEDED.
* Table2 is cancelled after pick-up while the robot drives to table1. Cancel
  `ACCEPTED`; **no pre-emption**, because the current target (table1) does not change.
* **Orders:** table2 `CANCELLED / RETURNED_TO_KITCHEN`; table1 and table3
  `DELIVERED / HANDED_OVER`.

## 4. Additional validation

| Entry | Route reached | Result | Checks | Sim time (s) |
|---|---|---|---|---|
| E18 | H→K→T1→T2→K→H | ✅ 2/2 | 16 / 16 | 110.1 / 113.5 |
| NAV-FAIL | H→K→T1→K→H | ✅ 2/2 | 15 / 15 | 123.7 / 126.8 |

* **E18, mixed return policies in one batch.** Table1 `VIA_KITCHEN`, table2
  `DIRECT_HOME`, neither table confirms. Goals K, T1, T2, K, H, all SUCCEEDED. At the
  kitchen only table1's food is unloaded; table2's food stays on board and the
  operator's `HOME_UNLOADED` confirmation at home is `ACCEPTED`. Table1
  `FAILED / RETURNED_TO_KITCHEN / TABLE_TIMEOUT`, table2
  `FAILED / UNLOADED_AT_HOME / TABLE_TIMEOUT`.
* **NAV-FAIL, real Nav2 failure.** Table2's pose is configured off the map. Goals K
  SUCCEEDED, T1 SUCCEEDED, **T2 ABORTED, T2 (retry) ABORTED**, K SUCCEEDED, H
  SUCCEEDED. Table1 `DELIVERED`; table2 `FAILED / RETURNED_TO_KITCHEN / NAV_FAILED`.

## 5. Navigation results

### M5: stop accuracy in the scenario runs

Errors are the distance and heading difference between the robot pose (from TF,
when Nav2 reported SUCCEEDED) and the configured target pose. Bounds checked by the
runner: 0.35 m and 0.4 rad.

| Entry | Worst xy error (m), pass 1 / 2 | Worst yaw error (rad), pass 1 / 2 |
|---|---|---|
| S1 | 0.246 / 0.241 | 0.254 / 0.272 |
| S2K | 0.240 / 0.222 | 0.247 / 0.242 |
| S2T | 0.248 / 0.261 | 0.243 / 0.244 |
| S3A | 0.226 / 0.224 | 0.240 / 0.242 |
| S3B | 0.245 / 0.239 | 0.244 / 0.239 |
| S4A | 0.148 / 0.190 | 0.241 / 0.226 |
| S4B | 0.242 / 0.242 | 0.240 / 0.269 |
| S5 | 0.245 / 0.249 | 0.258 / 0.244 |
| S6 | 0.248 / 0.239 | 0.244 / 0.242 |
| S7 | 0.247 / 0.244 | 0.244 / 0.244 |
| E18 | 0.247 / 0.241 | 0.245 / 0.242 |
| NAV-FAIL | 0.243 / 0.241 | 0.241 / 0.242 |

Worst over all 24 runs: **0.261 m** (S2T pass 2, table1) and **0.272 rad** (S1 pass 2,
kitchen). These are recomputed here from the 3-decimal poses in the report; the
runner's own figure from unrounded poses was 0.262 m / 0.272 rad.

### M4: complete route validation

`sim_route_check.py` drove the route H→K→T1→T2→T3→H four times (opt-in
`test_sim_e2e`), about 85–87 s sim time each.

| Run | kitchen | table1 | table2 | table3 | home |
|---|---|---|---|---|---|
| 1 | 0.247 / 0.237 | 0.240 / 0.242 | 0.215 / 0.238 | 0.206 / 0.229 | 0.187 / 0.226 |
| 2 | 0.239 / 0.235 | 0.246 / 0.239 | 0.248 / 0.171 | 0.177 / 0.225 | 0.129 / 0.239 |
| 3 | 0.250 / 0.253 | 0.233 / 0.233 | 0.247 / 0.231 | 0.228 / 0.252 | 0.128 / 0.239 |
| 4 | 0.242 / 0.225 | 0.239 / 0.242 | 0.238 / 0.225 | 0.240 / 0.222 | 0.120 / 0.232 |

Values are xy error (m) / yaw error (rad). Result: **4/4 routes passed, 20/20 Nav2
goals SUCCEEDED**, all orders `DELIVERED / HANDED_OVER`; worst 0.250 m / 0.253 rad.

### Why some errors exceed Nav2's 0.25 tolerance

Nav2's goal checker uses the unchanged Humble defaults (0.25 m, 0.25 rad) and stops
the robot as soon as it is inside them, so most stops land just under 0.25. The
pose is sampled slightly later, after AMCL may have applied a small `map→odom`
correction, which can move the measured pose a little past 0.25. This was
investigated during the M4 review and is recorded in the development log. No
tolerance was changed; the runner's 0.35 m / 0.4 rad bounds are sanity limits, not
the navigation tolerance.

## 6. Observed behaviour worth noting

* **Pre-emption is reported as ABORTED.** On Nav2 Humble, when the manager's new goal
  reaches `bt_navigator` before the cancel of the old one, the old goal ends ABORTED
  rather than CANCELED. The manager ignores that late reply (sequence tokens). The
  runner accepts CANCELED or ABORTED for a pre-empted goal and additionally requires
  the manager's pre-emption log line.
* **Cancellation without pre-emption (S7).** Cancelling an order that is not the
  current target leaves the Nav2 goal untouched; the order is skipped later.
* **Retries (NAV-FAIL).** A failed goal is retried once (`attempt 2`) before the
  order is marked `NAV_FAILED`.

## 7. Test-suite results

| Run | Result |
|---|---|
| `colcon test` (clean build, 3 packages) | 224 test results, 0 errors, 0 failures; the 224 include 2 skipped tests |
| The 2 skipped tests | `test_sim_e2e` (M4 route) and `test_sim_scenarios` (scenario wrapper), skipped unless `BUTLER_SIM_E2E=1` |
| `BUTLER_SIM_E2E=1 BUTLER_SIM_SCENARIOS=S4B colcon test --packages-select butler_sim` | 40 tests, 0 failures, 0 skipped: the M4 route test plus the S4B entry only |
| Lint | `ament_flake8` 0 findings; `ament_copyright` no problems; `ament_xmllint` OK |

## 8. What these results do not cover

* **Physical hardware.** Nothing was run on a real robot.
* **Failure modes tested only without Gazebo** (CORE and INT levels, with
  `fake_nav2`): watchdog expiry, goal rejection, late or orphan goals, home
  unreachable → `ERROR` → `/butler/resume`, tray capacity, and batching edge cases
  (joining and queuing orders). They need deterministic fault injection, which the
  simulation does not provide.
* **Default timeouts.** The simulation used 15 s kitchen and table timeouts instead
  of the 30 s defaults, to keep runs short. The timeout logic is the same.
* **Recordings.** No rosbags or videos were recorded; the evidence is the JSON
  report, manager logs and overhead snapshots.

## 9. Reproducing the results

```bash
# terminal 1 (new terminal, only ROS 2 Humble sourced)
cd ~/goat_butler_ws && source src/french-door-butler/tools/setup_env.sh
ros2 launch butler_sim cafe_sim.launch.py manager:=false gui:=false

# terminal 2
cd ~/goat_butler_ws && source src/french-door-butler/tools/setup_env.sh
ros2 run butler_sim scenario_runner.py --repeat 2 --report /tmp/report.json
```

One pass of all 12 entries takes about 16–17 minutes. To run one entry, use for
example `--only S4B`. The route check runs with the manager started by the launch
file (`ros2 launch butler_sim cafe_sim.launch.py`, then
`ros2 run butler_sim sim_route_check.py`).
