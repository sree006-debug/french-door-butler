# Requirement Traceability Matrix

Maps every requirement of *ROS Assessment Task.pdf* to its design section,
implementation module and tests. **Status** is updated at every milestone. A
requirement is marked *Verified* only after its tests have actually passed, with the
level stated (CORE = pure Python, INT = with `fake_nav2`, SIM = Gazebo + Nav2).

Test IDs are defined in [design.md §16.4](design.md#164-test-list). CORE tests live
in `butler_robot/test/`; scenario IDs appear verbatim as pytest parameter ids
(e.g. `test_scenario[S3B]`), edge-case IDs in the test names (e.g. `test_e14_...`).

## Functional requirements (scenarios)

| ID | Requirement (PDF) | Expected route | Design | Implementation (planned) | Tests | Status |
|---|---|---|---|---|---|---|
| R0 | Home, kitchen, table1–table3 | — | §14, §17 | `config/butler.yaml`, café world | GEN, SIM-* | SIM verified (M4): café world + map, poses in `butler_sim/config/butler_cafe.yaml`, all five reached by Nav2 |
| R1 | S1: deliver without confirmations | H→K→T→H | §3.2 A1, §8 | `mission.py` auto-confirm, rules 1→2→4 | CORE/INT/SIM-S1 | CORE + INT verified (M3); SIM verified (M5, `scenario_runner`) |
| R2 | S2: wait for confirmation, home after timeout | K: H→K→H · T: H→K→T→H (+ operator unload) | §9, §10, §5.3 | wait windows + timers, `DIRECT_HOME` policy | S2K, S2T | CORE + INT verified (M3); SIM verified (M5, `scenario_runner`) |
| R3a | S3a: no kitchen confirmation → home | H→K→H | §8.3 | `KITCHEN_TIMEOUT`, rule 4 | S3A | CORE + INT verified (M3); SIM verified (M5, `scenario_runner`) |
| R3b | S3b: no table confirmation → kitchen → home | H→K→T→K→H | §9 | `TABLE_TIMEOUT`, `VIA_KITCHEN`, rule 3 | S3B | CORE + INT verified (M3); SIM verified (M5, `scenario_runner`) |
| R4a | S4: cancelled on the way to the kitchen → home | …→H | §6.3, §8.2 | `CancelOrder`, re-plan + pre-emption | S4A | CORE + INT verified (M3); SIM verified (M5, `scenario_runner`) |
| R4b | S4: cancelled on the way to the table → kitchen → home | …→K→H | §6.3, §8.2 | food stays `ON_BOARD`, rule 3 | S4B | CORE + INT verified (M3); SIM verified (M5, `scenario_runner`) |
| R5 | S5: several tables, then home | H→K→T1→T2→T3→H | §13, §8 | `SubmitOrders[]`, batch, rule 2 repeated | S5, GEN | CORE + INT verified (M3); SIM verified (M4 route check; M5 `scenario_runner` S5) |
| R6 | S6: unconfirmed table skipped, final → kitchen → home | H→K→T1→T2→T3→K→H | §8.3 | timeout → FAILED, rule 2 continues, rule 3 | S6 | CORE + INT verified (M3); SIM verified (M5, `scenario_runner`) |
| R7 | S7: cancelled table skipped, final → kitchen → home | H→K→T1→T3→K→H | §8.2 | non-target cancel, rule 2 skips, rule 3 | S7, E8 | CORE + INT verified (M3); SIM verified (M5, `scenario_runner`) |

## Robustness requirements (from the approved design)

| ID | Requirement | Design | Tests | Status |
|---|---|---|---|---|
| D1 | Late / duplicate / stale confirmations cannot affect another order or batch | §5.3 | E4–E7 | CORE + INT verified (M3); SIM verified (M5, `scenario_runner`) |
| D2 | Order status separate from physical cargo; undelivered food returned or unloaded, never marked delivered | §6, §10 | S2T, S3B, S4B, S6, S7, E13, E18, E19 | CORE + INT verified (M3); SIM verified (M5, `scenario_runner`) |
| D3 | Return policy configurable per mission, both S2 and S3b routes preserved | §9 | S2T, S3B, E18 | CORE + INT verified (M3); SIM verified (M5, `scenario_runner`) |
| D4 | Navigation watchdog + retries; stale nav results cannot modify a newer mission | §11 | E1–E3, E14–E17 | CORE + INT verified (M3); SIM (M5): retry after a real Nav2 abort (NAV-FAIL); late replies of pre-empted goals ignored (S4A/S4B); watchdog and orphan goals INT only |
| D5 | Configurable batch window and tray capacity; orders during a mission handled | §13 | E10, E12 | CORE + INT verified (M3); SIM: batching of one/two submissions (S5–S7, E18); join/queue and capacity edge cases INT only |
| D6 | Invariants hold after every event | §15 | all CORE / INT tests | CORE + INT verified (M3); SIM (M5): status-level invariants checked on every `/butler/status` message |

## Evaluation criteria (PDF "Assumption and points for evaluation", "Judging")

| ID | Criterion | How it is met | Evidence | Status |
|---|---|---|---|---|
| E-1 | Code runs in a ROS environment | ROS 2 Humble packages, colcon build, launch files | Build logs M1–M5 | In progress: packages build; `butler_manager` + `fake_nav2` run via `ros2 launch` (M3); `cafe_sim.launch.py` runs Gazebo Fortress + Nav2 + manager (M4) |
| E-2 | Code pushed to GitHub | Your repository; you push after review | Git history | Planned |
| E-3 | Use as many ROS concepts as possible | Nodes, custom msg/srv, action client + server, parameters, transient_local QoS, timers, launch, launch_testing, ros_gz bridge, TF, RViz markers | README concept checklist | In progress (M3): node, custom msg/srv, action client + server, parameters + YAML, transient_local QoS, timers, launch file; M4: ros_gz bridge, TF, robot_state_publisher, Nav2 lifecycle stack, sim time |
| E-4 | Generic, not hard-coded | One `next_stop()` rule; locations are parameters; no per-table code | GEN test | CORE verified (GEN, M1) |
| E-5 | Clean and lean code | 3 packages, 1 logic node, core without ROS imports | ament_flake8, ament_pep257 | In progress: core has no ROS imports (tested); flake8 clean at 99 cols |
| E-6 | Technical documentation of progress and approach | design.md, DEVELOPMENT_LOG.md, README | Review | In progress (M0) |
| E-7 | Optimised code | Event-driven, no sleeps or polling, status published on change | Lint check for `time.sleep` | In progress: core never sleeps or reads a clock (tested) |
| E-8 | Git push and documented approach per milestone | One log entry and tag per milestone | Tags `m0`…`m6` | In progress (M0) |
| E-9 | Individual code | Own design decisions recorded with reasons | design.md "Why" boxes | In progress (M0) |
| J-3 | Innovation | Shared scenario data across 3 test levels, cargo model, scriptable fake Nav2, watchdog with sequence tokens | — | Planned |
| J-4 | Presentation | One-command scenario demos, RViz markers, recordings | SIM demos | Planned |
