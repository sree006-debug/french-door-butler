# Development Log

One entry per milestone. Results are recorded only once they have actually been
observed, together with *where* they were observed (Claude's sandbox or the target
machine). Anything not yet run is marked **pending**.

---

## M0: Environment audit, design and repository skeleton

**Date:** 2026-12-12 · **Status:** approved (audit run on the target machine by the reviewer)

### What was required
* Inspect the existing environment (OS, ROS 2, Python, Gazebo, Nav2) and the existing
  workspaces **without modifying them**.
* Check the Gazebo and Nav2 dependencies and choose a simulator.
* Prepare a safe, dedicated workspace and repository skeleton.
* Write the initial design documentation and this log.

### What was designed
* **Architecture:** functional core (pure-Python `OrderBook` + `Mission`) inside an
  imperative rclpy shell; one manager node; three packages.
* **Decision rule:** a single prioritised `next_stop()` function that reads only the
  order book: PICKUP → DELIVER → RETURN → HOME.
* **Data model:** each order has a business `status` and a separate physical `food`
  state; cargo is derived from the orders, never stored separately.
* **Three refinements requested in the design review:**
  1. *Return policy per mission*: `VIA_KITCHEN` (S3b) or `DIRECT_HOME` (S2), chosen per
     `SubmitOrders` request, stored on each order, effective per batch. Both
     assessment routes are preserved.
  2. *Cargo at home*: food brought home stays `ON_BOARD` until an operator confirms
     `HOME_UNLOADED`; it then becomes `UNLOADED_AT_HOME`. It is never marked
     delivered or returned to the kitchen. The batch closes only when no food is on
     board.
  3. *Navigation watchdog*: a per-attempt goal timeout plus retries. Every attempt
     carries a sequence number that only increases, so a late reply from a timed-out
     or cancelled goal can never modify a newer mission. A goal accepted after it was
     abandoned is cancelled immediately.
* **Simulator:** Gazebo Sim Fortress via ros_gz (details below).

### Why this approach
* The assessment rewards a *generic* approach. Deriving every route from one rule
  over the order book means cancellation, skipping and return routes need no special
  cases; S4 is S7 with one order.
* Keeping decisions out of ROS callbacks makes the scenario logic testable in
  milliseconds without ROS, which also allows it to be tested in Claude's sandbox,
  where ROS cannot be installed.
* Separating business status from physical cargo prevents the classic bug of
  software believing food was delivered when it is still on the tray.

### Environment facts (target machine, from the user's terminal output)
| Item | Value |
|---|---|
| OS | Ubuntu 22.04.5 LTS, x86_64, 16 cores, 15 GiB RAM |
| ROS | Humble; Python 3.10.12 |
| Gazebo | Classic 11.10.2 **and** Gazebo Sim 6.17.0 (Fortress), both installed |
| Nav2 | navigation2 / nav2_bringup / nav2_msgs 1.1.20 |
| Other | slam_toolbox 2.6.10, turtlebot3 2.3.6, turtlebot3_gazebo 2.3.8, rviz2 11.2.25 |
| Interface check | `NavigateToPose` result is `std_msgs/Empty` in Humble, so success, abort or cancel must be read from the goal status |
| Workspaces | 13 existing `*_ws` directories, including a pre-existing `~/goat_ws` |

### Simulator decision
| Option | Finding | Decision |
|---|---|---|
| Gazebo Classic 11 | End-of-life since January 2025 | Fallback only |
| Gazebo Sim Fortress | Official Humble pairing; LTS until May 2027; already installed | **Chosen** (subject to the audit) |
| Gazebo Harmonic | Supported longer, but not the default pairing for Humble; installing newer Gazebo removes Gazebo Classic | Rejected: would break existing workspaces |

### What was implemented
| File | Purpose |
|---|---|
| `tools/m0_audit.sh` | Read-only audit: system, GPU/OpenGL, ROS environment and sourced overlays, Python and build tools, Gazebo installs, relevant packages, **apt dry run** of `ros_gz`, read-only inspection of every `*_ws` (git with `--no-optional-locks`), package-name collision check, git identity |
| `tools/setup_env.sh` | Sources only Humble and this workspace; warns about foreign overlays |
| `docs/design.md` | Approved design including the three refinements |
| `docs/traceability.md` | Requirement → design → implementation → test matrix |
| `README.md`, `.gitignore` | Skeleton |

### ROS concepts touched in M0
Overlays and underlays (`AMENT_PREFIX_PATH`), workspace isolation, ROS–Gazebo version
pairing, ros_gz bridge, action interface inspection (`ros2 interface show`).

### Problems encountered and how they were handled
| Problem | Resolution |
|---|---|
| Claude's sandbox is Ubuntu 24.04 without ROS, and `packages.ros.org` is blocked there | ROS-level work runs on the target machine; the sandbox runs only pure-Python tests and script checks. Every result states where it was obtained |
| Sources disagreed on Fortress end-of-life (an old announcement said September 2026) | The current official Gazebo release table lists May 2027, the same month as Humble; that table is used |
| No TurtleBot3 package for Gazebo Fortress on Humble | Plan: a minimal Waffle model in `butler_sim`, following Gazebo's official TB3 migration tutorial |
| `~/goat_ws` already exists | Not used; the project gets a new `~/goat_butler_ws`. The audit lists its contents read-only |
| First draft of `setup_env.sh` advised `bash --norc` to escape overlays sourced by `~/.bashrc`; wrong, because a child shell inherits the exported variables | Message corrected: use a new terminal in which only Humble is sourced |
| The audit itself must not change anything (even `git status` can rewrite an index file) | git is called with `--no-optional-locks`; apt only with `-s` (simulate); no sourcing of other workspaces |

### Testing performed
| Test | Where | Result |
|---|---|---|
| `bash -n` syntax check of both scripts | Claude's sandbox | Pass |
| `shellcheck -S warning` on both scripts | Claude's sandbox | Pass (no warnings) |
| Audit run against a fake home with a planted `butler_robot` package and a `.bashrc` that sources Humble, without ROS or Gazebo installed | Claude's sandbox | Completed (exit 0); missing tools reported instead of crashing; collision detected; `.bashrc` source line reported |
| `setup_env.sh`: clean shell / foreign overlay sourced / executed instead of sourced (stub `/opt/ros/humble`) | Claude's sandbox | Pass: sources only Humble; lists the foreign overlay; refuses to run when executed |
| Mermaid diagrams in `design.md` parsed with mermaid 11 | Claude's sandbox | Pass (2/2) |
| Audit on the target machine | Target machine | **Pending** |
| apt dry run of `ros-humble-ros-gz-sim` / `-bridge` | Target machine | **Pending** |

### Results
Design approved (with three refinements now incorporated). Skeleton and audit tooling
ready. The simulator choice and the dedicated workspace are confirmed only after the
audit report has been reviewed.

### Remaining limitations / open items
* GPU / OpenGL capability for Fortress lidar rendering: unknown until the audit runs.
* Whether `ros_gz` packages are already installed, and the dry-run result.
* Package-name collisions with existing workspaces: unknown until the audit runs.
* Licence for the repository: to be chosen by the repository owner (Apache-2.0 is
  the common choice for ROS packages and is needed in `package.xml` from M1).

---

## M1: Pure-Python mission core and CORE tests

**Date:** 2026-12-12 · **Status:** approved

### Scope change at review
The reviewer re-scoped M1 to the pure-Python core (`OrderBook` + `Mission`) and its
tests. `butler_interfaces` moves to M2. No ROS package metadata (`package.xml`,
`setup.py`) yet: the repository licence is still open and is needed there.

### What was implemented (`butler_robot/butler_robot/core/`, no ROS imports)
| Module | Responsibility |
|---|---|
| `model.py` | Enums (values match the planned msg/srv constants), frozen `Order`, `Stop`, `Reply`, `MissionStatus`; allowed (status, food) table and forward-only food transitions |
| `config.py` | `MissionConfig` with the §14 defaults and validation |
| `order_book.py` | Single source of truth; one guarded method per transition of §6.2; cargo derived |
| `decision.py` | `next_stop()`: PICKUP → DELIVER (FIFO) → RETURN → HOME |
| `mission.py` | Event handlers → commands; batching, wait windows, return policy, cargo at home, navigation seq/watchdog/retries, pre-emption only when the answer changes |
| `commands.py` | `Navigate`, `CancelNav`, `StartTimer`, `CancelTimer`, `PublishStatus`, `Log` |
| `invariants.py` | §15 invariants as checks on a status message (reusable in M3) and on the core |

### Tests (`butler_robot/test/`)
`harness.py` is a deterministic discrete-event simulator (simulated clock, scripted
fake navigation: ok / abort / reject / hang, late cancel acknowledgements, actors
that confirm). Invariants are checked after every event.

| Test file | Count | Covers |
|---|---|---|
| `test_scenarios.py` | 22 | S1, S2K, S2T, S3A, S3B, S4A, S4B, S5, S6, S7; E8, E18, E19, GEN, FIFO; DIRECT_HOME variants |
| `test_navigation.py` | 20 | E1–E3, E13 (both), E14–E17, stale timers |
| `test_order_book.py` | 20 | Guarded transitions, status/food separation |
| `test_batching.py` | 16 | E10, E11, E12, batch window, seq never reset |
| `test_confirmations.py` | 15 | E4–E7, E9, every reject code |
| `test_decision.py` | 12 | Each rule of `next_stop()` |
| `test_cancellation.py` | 8 | Cancel in every state, E11 |
| `test_core_infrastructure.py` | 29 | Config, publish-on-change, invariant checkers, no ROS / no clock in core |

### Testing performed
| Test | Where | Result |
|---|---|---|
| `python3 -m pytest butler_robot/test` (pytest 6.2.5, Python 3.10.12) | Target machine | **142 passed** in 0.13 s |
| Line coverage of `butler_robot.core` | Target machine | 96 % (uncovered lines are defensive branches) |
| `flake8 --max-line-length 99` (ament_flake8 limit) | Target machine | Clean |
| Mutation check: 8 deliberate bugs injected into a scratch copy | Target machine | All 8 detected by the tests |

### Decisions made while implementing
* Handlers are methods (`submit_orders`, `on_nav_result`, …) rather than event
  objects passed to one `handle()`; same idea, simpler to read and to type.
* A wait-window timer token and the watchdog token (= `seq`) are checked together
  with the deadline, so a queued expiry after a re-arm is ignored.
* A confirmation must carry the current `batch_id`; an empty one is `STALE_BATCH`.
* The status is published only on change; the shell publishes `status()` once at
  start-up.
* Scenario definitions are Python data in `test_scenarios.py` for now; they move to
  `scenarios.yaml` in M3, when the integration runner also needs them.

### Review fix: mixed return policies
The kitchen RETURN stop unloaded *all* on-board food, so a `DIRECT_HOME` order in a
mixed batch was wrongly marked `RETURNED_TO_KITCHEN`. Now only `VIA_KITCHEN` food is
unloaded there; `DIRECT_HOME` food stays `ON_BOARD` and is unloaded at home by the
operator. E18 updated, regression test added (143 tests pass).

### Remaining limitations / open items
* Nothing ROS-level exists yet (M2/M3).
* Licence still to be chosen (needed for `package.xml`).

---

## M2: Interfaces, package metadata and licence

**Date:** 2026-12-12 · **Status:** approved

### What was implemented
| File | Purpose |
|---|---|
| `LICENSE` | Apache License 2.0 (verbatim copy of Ubuntu's `/usr/share/common-licenses/Apache-2.0`) |
| `butler_interfaces/{package.xml,CMakeLists.txt}` | ament_cmake + `rosidl_generate_interfaces`; depends only on `builtin_interfaces` |
| `butler_interfaces/msg/Order.msg`, `ButlerStatus.msg` | Status topic payload (design §5.1) |
| `butler_interfaces/srv/SubmitOrders.srv`, `CancelOrder.srv`, `Confirm.srv` | Request services (design §5.1) |
| `butler_robot/{package.xml,setup.py,setup.cfg,resource/butler_robot}` | ament_python package; installs `butler_robot` and `butler_robot.core` |
| `butler_robot/test/test_flake8.py` | Standard ament flake8 test |

### Decisions
* Interfaces follow design §5.1 exactly. Two additions, both constants only:
  `Order.POLICY_VIA_KITCHEN/POLICY_DIRECT_HOME` (the design had them as a comment)
  and string constants `ButlerStatus.STATE_*` / `PURPOSE_*` for the string fields.
* `/butler/resume` uses `std_srvs/Trigger` (design §5), so no custom type.
* Lean dependencies: `butler_robot` declares only test dependencies now; `rclpy`,
  `butler_interfaces`, `nav2_msgs`, `std_srvs` are added in M3 when first used.
* Licensing cleanup (after M2 approval): Apache-2.0 headers added to every
  project-owned source file (Python, `setup.py`, `CMakeLists.txt`, `tools/*.sh`);
  `test/test_copyright.py` (ament_copyright) added to `butler_robot`. Humble's
  ament_copyright does not scan CMake/msg/srv files, so no copyright test was added
  to `butler_interfaces` (it would check 0 files). `colcon test`: 145 tests pass.
* No `ament_pep257` test: it reports 35 docstring-style findings in M1 code.
* Maintainer and copyright holder: Sreekeerthi M <sreekeerthisk2006@gmail.com>,
  set in both `package.xml` files and `setup.py`. `LICENSE` is the unmodified
  Apache-2.0 text; the copyright notice is in `NOTICE`.

### Testing performed (target machine, isolated shell: `env -i`, only Humble sourced)
| Test | Result |
|---|---|
| `colcon build` of both packages (build/install in a scratch directory) | 2 packages finished |
| `ros2 interface package butler_interfaces` | 5 interfaces listed |
| Generated Python constants vs. core enums | 46 / 46 equal |
| `colcon test --packages-select butler_robot` | 144 tests, 0 failures (143 M1 + flake8) |
| `ament_flake8`, `ament_xmllint` | Clean |
| `git diff --check` (tracked and untracked files) | Clean |

### Pending
* Whether to fix the pep257 findings in M1 code (would enable `ament_pep257`).

---

## M3: ROS 2 mission manager and Nav2 action integration

**Date:** 2026-12-12 · **Status:** in review (done autonomously while the reviewer was away)

### Plan
1. Shell modules with no decisions: conversions, parameters, Nav2 client.
2. `butler_manager` node: services, status publisher, timers, command execution.
3. `fake_nav2` action server, config YAML, launch file; build and smoke test.
4. INT tests: all CORE scenarios over ROS + navigation failure cases.
5. Real-process verification with `ros2 launch` and the ros2 CLI; docs.

### Stage results
| Stage | Result |
|---|---|
| 1–3 build | Both packages build. First launch: manager crashed on the first timer, because `self._timers` overwrote rclpy `Node._timers`. Renamed to `_one_shot` |
| 4 INT, first run | `ValueError: Logger severity cannot be changed between calls`: one call site dispatched all log levels. Fixed with one call site per severity |
| 4 INT, no-server test | The rejection callback ran synchronously inside the current event's command execution, so an older status was published last. Fixed twice over: `NavClient` defers the callback to the executor, and `ButlerNode._dispatch` queues re-entrant events |
| 4 INT, flakiness | The no-server test relied on the DDS graph forgetting an earlier test's server. Now a short watchdog guarantees termination on either path. Full suite run 3+ times: stable |
| 5 CLI | Interfaces listed and an S7-style run (cancel after pickup → kitchen return) completed via the CLI |

### What was implemented
| File | Responsibility |
|---|---|
| `butler_robot/butler_node.py` | `butler_manager`: 4 services, latched status topic, one-shot timers, executes core commands; event queue |
| `butler_robot/nav_client.py` | `NavigateToPose` client: `send_goal_async`, `seq`-tagged callbacks via `functools.partial`, cancel by `seq` |
| `butler_robot/parameters.py` | Declares §14 parameters, builds `MissionConfig`, poses, action name |
| `butler_robot/ros_conversions.py` | Field copying: status/order messages, goal status → outcome, poses, times |
| `butler_robot/fake_nav2.py` | Scriptable action server (ok/abort/reject/hang, cancels), records goals, arrivals and cancels |
| `config/butler.yaml`, `launch/butler_manager.launch.py` | Parameters (provisional poses); launch with or without fake Nav2 |
| `test/test_integration.py` | 25 INT tests |
| `test/test_ros_conversions.py` | 14 conversion and constant tests |

Decision logic lives only in the core. No file in `butler_robot/core/` and no M1/M2
test was modified in M3 (the files are untracked, so this was checked by
modification time against the first M3 file).

### Testing performed (target machine, `env -i` shell with only Humble sourced, private domain, scratch build directory)
| Test | Result |
|---|---|
| `colcon build` (clean) | 2 packages finished |
| `colcon test` | **184 tests, 0 errors, 0 failures, 0 skipped** |
| `pytest` without ROS sourced | 143 passed, 4 skipped (ROS-level modules) |
| INT: S1, S2K, S2T, S3A, S3B, S4A, S4B, S5, S6, S7, E8, S4B-direct, S6-direct, E18, E19, S2T-no-operator, FIFO, GEN | All pass with the CORE expectations: arrivals, goals, cancels (pre-emption), final status/food/reason, end state |
| INT: E1 abort, E3 reject → retry, E14 watchdog (hung goal cancelled twice, 2 late CANCELED replies ignored as stale), no server → ERROR → resume, rejection codes, latched status, status fields | All pass |
| `ros2 launch` + CLI: nodes, services, topic and QoS, action client/server, submit/confirm/cancel/stale confirm/resume | As expected |
| `ament_flake8`, `ament_copyright`, `ament_xmllint`, `git diff --check` | Clean |

### Known limitations
* Poses in `config/butler.yaml` are placeholders until the café map exists (M4).
* `scenario_runner` and `scenarios.yaml` are deferred to M5 (design §21).
* Not tested against the real Nav2 stack yet (M4/M5).

---

## M4 — Gazebo Fortress simulation (complete, in review)

Work paused at the user's request. Nothing committed. Approved M1 core, M2
interfaces and M3 shell (`butler_robot`) were **not** modified.

### Stages completed (of the 8 planned)
| # | Stage | Status | Evidence |
|---|---|---|---|
| 1 | Create `butler_sim` package | done | ament_cmake; colcon builds 3 packages |
| 2 | Café world | done | `worlds/cafe.sdf`, map `maps/cafe.{pgm,yaml}`, poses `config/butler_cafe.yaml`, all generated by `scripts/generate_cafe.py` from one layout |
| 3 | Robot model + spawn | done | `urdf/butler_waffle.urdf` (TurtleBot3 Waffle geometry/meshes, DiffDrive, JointStatePublisher, gpu_lidar); spawned by `ros_gz_sim create` at home |
| 4 | Differential drive | verified | 0.2 m/s × 5 s → odom x≈1.16 m; 0.5 rad/s turn → yaw changes |
| 5 | Sensor/odom bridges | verified | `/clock`, `/odom` (30 Hz), `/scan` 360 rays ≈9.7 Hz frame `base_scan`, `/joint_states`, `/cmd_vel` ROS→GZ; one `cafe_bridge` node |
| 6 | TF | verified | `odom→base_footprint` (DiffDrive), `base_footprint→base_link→base_scan/casters/wheels` (robot_state_publisher); AMCL supplies `map→odom` |
| 7 | Nav2 integration | done | `nav2_bringup` with `config/nav2_params.yaml` (upstream Humble copy, only AMCL initial pose changed) and the café map; `butler_manager` launched with `butler.yaml` + `butler_cafe.yaml`, use_sim_time |
| 8 | Complete route | **passed once, headless** | `sim_route_check.py`: home→kitchen→table1→table2→table3→home in 85 s sim, 5/5 Nav2 goals succeeded, all orders DELIVERED/HANDED_OVER, manager IDLE, RC=0 |

### Files added (all under `butler_sim/`)
`package.xml`, `CMakeLists.txt`, `scripts/generate_cafe.py`,
`scripts/sim_route_check.py`, `worlds/cafe.sdf`, `maps/cafe.pgm`,
`maps/cafe.yaml`, `urdf/butler_waffle.urdf`, `config/bridge.yaml`,
`config/nav2_params.yaml`, `config/butler_cafe.yaml`,
`launch/cafe_sim.launch.py`, `test/test_cafe_assets.py` (16 tests, pass).

### Next pending tasks (on resume)
1. `sim_route_check.py`: measure stop poses from TF `map→base_footprint`
   instead of `/amcl_pose` (AMCL publishes only after 0.2 m / 0.2 rad of motion,
   so recorded yaw lags: e.g. table2 −1.17 vs goal −1.57).
2. Optional opt-in E2E pytest (`BUTLER_SIM_E2E=1`) that launches the sim in its
   own process group and runs `sim_route_check.py`.
3. Verify `gui:=true` (Gazebo GUI) and `rviz:=true` on the desktop display.
4. Repeat the route run (≥3×) for stability.
5. Full verification: clean build, `colcon test` all packages, ament_flake8 /
   copyright / xmllint on `butler_sim`, `git diff --check`.
6. Update README (sim section), design §21 and traceability; final M4 report.

### Current issues / notes
* Shutdown: a `ros2 launch` started as a background shell job ignores SIGINT;
  stop it with SIGTERM to the launch PID (processes then exit). All processes
  from this session were stopped; none left running.
* `libEGL warning: failed to create dri2 screen` from headless rendering is
  harmless (lidar and camera still render).
* Nav2 logs a brief "extrapolation into the past" TF warning at start-up before
  AMCL's first pose; it clears on its own.
* README, design.md and traceability.md not yet updated for M4.

### Resumed 2026-12-12: remaining tasks completed
1. `sim_route_check.py` now reads stop poses from TF `map→base_footprint` and also
   checks heading (`--yaw-tolerance`, default 0.4 rad).
2. Opt-in `test/test_sim_e2e.py` (`BUTLER_SIM_E2E=1`): launch in its own process
   group, run the route check, always SIGTERM the group. `test/test_lint.py`
   (ament_flake8 + ament_copyright) added for `butler_sim`.
3. `gui:=true rviz:=true` verified on the desktop display: Gazebo server + GUI,
   RViz, Nav2 and `butler_manager` up; `use_sim_time` true on manager, AMCL,
   controller, robot_state_publisher.
4. Route repeated 3× headless + 1× through `colcon test`: **4/4 pass**, ~85 s sim
   time each; stop error ≤ 0.25 m, heading error ≤ 0.26 rad (Nav2 tolerances
   0.25 m / 0.25 rad).
5. Generator: removed whitespace-only lines from the SDF and two >99-column lines
   (map bytes unchanged); asset test no longer writes `__pycache__` into `src`.
6. README (simulation section), design §22 (as-built differences) and
   traceability (R0, R5, E-1, E-3) updated. Evidence image:
   `docs/images/m4_cafe_overhead.png`.

### Final verification (clean build dir, isolated Humble env)
* `colcon build`: 3 packages OK.
* `colcon test`: 206 tests, 0 errors, 0 failures, 1 skipped (the opt-in E2E).
* `BUTLER_SIM_E2E=1 colcon test --packages-select butler_sim`: 20 tests, 0 failures.
* ament_flake8 clean; ament_copyright: no problems (35 files); ament_xmllint OK
  (package.xml, URDF, SDF); `git diff --check` clean (tracked + untracked).

### Publishers on bridged topics (checked with `ros2 topic info -v`)
* `/cmd_vel`: `velocity_smoother` (controller output) + `behavior_server`
  (recovery behaviours, active only during recovery); single subscriber
  `cafe_bridge`. Standard Nav2 Humble chain, no duplicate nodes.
* `/tf`: `cafe_bridge` (odom→base_footprint), `robot_state_publisher` (wheels),
  `amcl` (map→odom), with no transform published twice.
* `/odom`, `/scan`, `/clock`: `cafe_bridge` only.

### Known issues (M4)
* With `gui:=true`, the Gazebo server/GUI processes may outlive a SIGTERM of
  the launch by several seconds; stop them if they remain.
* RViz logs a GLSL link error for `indexed_8bit_image` shaders on this NVIDIA
  driver; the map and costmaps still display.
* AMCL/costmap print a TF "extrapolation into the past" message for ~1 s at
  start-up, before the first AMCL pose.
* `butler_robot` colcon test stderr: flake8 plugin deprecation warnings
  (pre-existing, harmless).
* Only the S5-style route (H→K→T1→T2→T3→H) runs in simulation; the seven
  scenarios in Gazebo (scenario runner) are M5.

### M4 review follow-up: 0.25 rad Nav2 tolerance vs 0.26 rad reported (2026-12-12)
**Configuration (verified in `butler_sim/config/nav2_params.yaml`, unchanged
upstream values):** `controller_server.general_goal_checker` =
`nav2_controller::SimpleGoalChecker`, `stateful: True`, `xy_goal_tolerance: 0.25`,
`yaw_goal_tolerance: 0.25`. DWB `FollowPath` also has `xy_goal_tolerance: 0.25`
(used by its critics, not for success). AMCL `update_min_a: 0.2`,
`update_min_d: 0.25`.

**How `sim_route_check.py` measured:** TF `map→base_footprint` (AMCL estimate),
sampled when `butler/status` turns WAITING (about 0.1–0.2 s after Nav2 success),
yaw error `|atan2(sin Δ, cos Δ)|`. It printed yaw rounded to 2 decimals, and the
error was computed from those printed values in the report.

**Diagnostic run (scratch recorder, 50 Hz: TF estimate, Gazebo ground truth,
odom, `/cmd_vel`, action status; route passed):**
* Nav2 behaves as configured: DWB's RotateToGoal slows the turn to ~0.16 rad/s
  and the goal checker stops the robot on the first cycle in which its estimated
  error is < 0.25. The robot then coasts ≈0.005 rad further toward the goal.
  Estimated error after stopping: 0.245, 0.240, 0.253, 0.244, 0.205 rad.
* The single value above 0.25 (0.253, table2) comes with a non-monotonic
  estimate just before the stop (error rose 0.298→0.304 while odom turned
  toward the goal), i.e. an AMCL `map→odom` correction blended in. The
  goal checker and the route check read that transform at different moments,
  so they can differ by a few milliradians.
* Ground truth (Gazebo) heading error at the stops: 0.255–0.298 rad. The
  difference to the estimate (0.005–0.055 rad) is AMCL localisation error. Nav2's
  tolerance is defined on the estimate, so this is expected.

**Conclusion:** not a Nav2 tolerance mismatch. 0.26 rad = (a) the robot stops at
the edge of the 0.25 rad band by design, (b) the route check samples later
through a `map→odom` transform that can shift by an AMCL correction
(≤ ~0.01 rad), and (c) 2-decimal rounding of the reported yaw (e.g. −1.83 →
0.259). The same effect appears in position: xy error up to 0.252 m.

**Change made (reporting only):** `sim_route_check.py` now prints pose to 3
decimals and the exact `err_xy` / `err_yaw` per stop, and its docstring explains
why its sanity bounds (0.35 m, 0.4 rad) are wider than Nav2's. **No tolerance
was changed** (Nav2 0.25/0.25 and check 0.35/0.4 as before).

**Repeat: 4 full routes (`BUTLER_SIM_E2E=1` test), 4/4 pass,** route
H→K→T1→T2→T3→H, all orders DELIVERED/HANDED_OVER:

| Run | kitchen | table1 | table2 | table3 | home | max err_yaw / err_xy |
|---|---|---|---|---|---|---|
| 1 | 0.241 | 0.246 | 0.228 | 0.237 | 0.234 | 0.246 rad / 0.247 m |
| 2 | 0.243 | 0.239 | 0.225 | 0.247 | 0.235 | 0.247 rad / 0.248 m |
| 3 | 0.241 | 0.244 | 0.227 | **0.258** | 0.243 | 0.258 rad / 0.244 m |
| 4 | 0.238 | 0.235 | 0.242 | 0.230 | 0.240 | 0.242 rad / 0.239 m |

(err_yaw in rad per stop; a 4-run batch before this one with incomplete
stop logging also passed 4/4, with kitchen err_xy 0.252 m in one run.)
Pending if wanted: making stops land well inside the band (e.g. a stricter
goal checker) would be a tuning change, not a fix, and is left for review.

### M4 final verification (2026-12-12, after the review follow-up)
**Change:** `sim_route_check.py` also records the final status of every
`navigate_to_pose` goal (from `navigate_to_pose/_action/status`) and fails
unless exactly 5 goals were sent and all SUCCEEDED; `test_sim_e2e.py` asserts
this; `action_msgs` added to `butler_sim/package.xml`. Reporting/verification
only, with no tolerance changed.

**Tolerances unchanged:** `config/nav2_params.yaml` differs from the Humble
`nav2_bringup` file only in the AMCL initial pose (diff checked); goal checker
0.25 m / 0.25 rad; route-check bounds 0.35 m / 0.4 rad as before.

**4 full routes (`BUTLER_SIM_E2E=1`), 4/4 pass, 20/20 Nav2 goals SUCCEEDED,**
route H→K→T1→T2→T3→H, all orders DELIVERED/HANDED_OVER, about 85–87 s sim time.
Errors at each stop as `err_xy m / err_yaw rad`:

| Run | kitchen | table1 | table2 | table3 | home |
|---|---|---|---|---|---|
| 1 | 0.247 / 0.237 | 0.240 / 0.242 | 0.215 / 0.238 | 0.206 / 0.229 | 0.187 / 0.226 |
| 2 | 0.239 / 0.235 | 0.246 / 0.239 | 0.248 / 0.171 | 0.177 / 0.225 | 0.129 / 0.239 |
| 3 | 0.250 / 0.253 | 0.233 / 0.233 | 0.247 / 0.231 | 0.228 / 0.252 | 0.128 / 0.239 |
| 4 | 0.242 / 0.225 | 0.239 / 0.242 | 0.238 / 0.225 | 0.240 / 0.222 | 0.120 / 0.232 |

Max 0.250 m / 0.253 rad. Values marginally above 0.25 are the measurement
effect explained in the follow-up above (AMCL `map→odom` step between Nav2's
check and this sample, sampled ~0.1–0.2 s later).

**Final checks (clean build dir, isolated Humble env):** colcon build 3/3;
colcon test 206 tests, 0 errors, 0 failures, 1 skipped (opt-in E2E, run
separately 4/4 above); ament_flake8 0 findings; ament_copyright no problems
(35 files); ament_xmllint OK (3 package.xml, URDF, SDF); `git diff --check`
clean (tracked + untracked). No `butler_robot` / `butler_interfaces` file
changed; no processes left running; nothing committed.

---

## M5 — Seven scenarios in the Gazebo café (complete, in review)

M4 approved 2026-12-12. M5 adds scenario data, a generic runner and tests to
`butler_sim`. **No change** to `butler_interfaces`, `butler_robot` (core, node,
tests) or the M4 simulation assets (world, map, robot, bridge, Nav2 params,
launch). Nothing committed.

### Stages
| # | Stage | Result |
|---|---|---|
| 1 | `scenarios/scenarios.yaml`: 12 scenarios as data (S1, S2K, S2T, S3A, S3B, S4A, S4B, S5, S6, S7, E18, NAV-FAIL) | loads and validates |
| 2 | `test/test_scenarios_data.py`: cross-check with CORE `SCENARIOS` (11 shared ids), coverage, validation | 15 tests pass; a deliberately wrong expectation fails (mutation check) |
| 3 | `scripts/scenario_runner.py`: generic runner (fresh manager per scenario, actor from data, checks goals/results/arrivals/orders/state/reply codes/invariants) | S1 passed first try |
| 4 | First full pass | 11/12. S4A: Nav2 Humble ends a pre-empted goal ABORTED (not CANCELED) when the next goal arrives first; old goals stayed in the status list. NAV-FAIL: dotted override key ignored |
| 5 | Fixes (runner only): pre-empted = CANCELED or ABORTED + the manager's "pre-empting" log line; remember earlier goal ids; nest dotted overrides (`locations.table2` → `locations: {table2: …}`) | NAV-FAIL then hit a start-up race (see 6) |
| 6 | Runner waits until the new manager's `navigate_to_pose` client is visible plus 3 s before ordering (discovery + `/clock`) | NAV-FAIL passes |
| 7 | Two full passes in one simulation session (`--repeat 2`) | **24/24 runs pass, 358 checks, 0 failed** |
| 8 | Opt-in pytest wrapper `test/test_sim_scenarios.py` (`BUTLER_SIM_E2E=1`), docs | see final verification |

### Results (2 × 12 runs, identical outcome in both passes)
| Id | Nav2 goals → results | Route reached | Orders (status, food, reason) | Scripted replies |
|---|---|---|---|---|
| S1 | K T1 H → all SUCCEEDED | H K T1 H | T1 DELIVERED HANDED_OVER | — |
| S2K | K H → SUCCEEDED | H K H | T1 FAILED NOT_LOADED KITCHEN_TIMEOUT | — |
| S2T | K T1 H → SUCCEEDED | H K T1 H | T1 FAILED UNLOADED_AT_HOME TABLE_TIMEOUT | operator HOME_UNLOADED accepted |
| S3A | K H → SUCCEEDED | H K H | T1 FAILED NOT_LOADED KITCHEN_TIMEOUT | — |
| S3B | K T1 K H → SUCCEEDED | H K T1 K H | T1 FAILED RETURNED_TO_KITCHEN TABLE_TIMEOUT | — |
| S4A | K (pre-empted: ABORTED) H | H H | T1 CANCELLED NOT_LOADED | cancel ACCEPTED; 1 pre-emption |
| S4B | K T1 (pre-empted: ABORTED) K H | H K K H | T1 CANCELLED RETURNED_TO_KITCHEN | cancel ACCEPTED; 1 pre-emption |
| S5 | K T1 T2 T3 H → SUCCEEDED | H K T1 T2 T3 H | T1–T3 DELIVERED | WRONG_LOCATION, STALE_BATCH, WRONG_TYPE, late NOT_WAITING (all rejected as expected) |
| S6 | K T1 T2 T3 K H → SUCCEEDED | H K T1 T2 T3 K H | T1 FAILED RETURNED_TO_KITCHEN TABLE_TIMEOUT; T2, T3 DELIVERED | late T1 confirmation NOT_WAITING |
| S7 | K T1 T3 K H → SUCCEEDED (no pre-emption) | H K T1 T3 K H | T2 CANCELLED RETURNED_TO_KITCHEN; T1, T3 DELIVERED | cancel ACCEPTED |
| E18 | K T1 T2 K H → SUCCEEDED | H K T1 T2 K H | T1 FAILED RETURNED_TO_KITCHEN; T2 FAILED UNLOADED_AT_HOME | operator HOME_UNLOADED accepted |
| NAV-FAIL | K T1 T2 T2 K H → S S **ABORTED ABORTED** S S | H K T1 K H | T1 DELIVERED; T2 FAILED RETURNED_TO_KITCHEN NAV_FAILED | — |

Every run: final robot state IDLE with no open batch, status invariants held on
every message, worst stop error 0.262 m / 0.272 rad (bounds 0.35 / 0.4; see the
M4 tolerance note). Wall time per pass ≈ 17 min. Report:
`docs/evidence/m5_scenarios_report.json` (all checks, goals, results, arrival
poses of both passes).

### Known issues / limits (M5)
* Pre-emption on real Nav2 Humble shows as ABORTED for the old goal (the new
  goal pre-empts it before the cancel is processed). The manager treats that
  reply as stale (seq token); the runner accepts CANCELED or ABORTED and also
  requires the manager's pre-emption log line.
* Watchdog expiry, goal rejection, late/orphan goals, HOME unreachable →
  ERROR → resume, tray capacity and join/queue batching are verified at CORE
  and INT level only (they need deterministic fault injection).
* The manager must not get orders before it has discovered Nav2 (it correctly
  reports "navigation server not available" and goes to ERROR); the runner
  waits for discovery. With `ros2 launch … manager:=true` the 8 s start delay
  covers this.
* SIM timeouts are 15 s (sim time) instead of the 30 s default, to keep a full
  pass near 17 min.
* No rosbags recorded (JSON report + manager logs + overhead snapshots instead).

### M5 final verification (clean build dir, isolated Humble env)
* `colcon build`: 3 packages OK.
* `colcon test`: 224 tests, 0 errors, 0 failures, 2 skipped (the two opt-in
  simulation tests).
* `BUTLER_SIM_E2E=1 BUTLER_SIM_SCENARIOS=S4B colcon test --packages-select butler_sim`:
  40 tests, 0 failures, 0 skipped (the pytest wrapper starts the simulation,
  runs the runner and tears it down; M4 route test also re-run).
* ament_flake8 0 findings; ament_copyright no problems (38 files);
  ament_xmllint OK; `git diff --check` clean (tracked + untracked).
* `butler_robot` / `butler_interfaces`: no file changed; no processes left.
