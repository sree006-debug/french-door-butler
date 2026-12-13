# French Door Café Butler Robot

**ROS 2 Humble · Nav2 · Gazebo Fortress · Python**

An autonomous butler robot for the *French Door Café*, built for the GOAT Robotics
ROS Developer assessment. The robot takes food orders, collects the food at the
kitchen, delivers it to the tables and returns to its home position. It handles
confirmations, timeouts, cancellations and several orders at once through **one
generic decision rule** rather than one program per scenario.

Everything described here runs in **simulation** (Gazebo Fortress + Nav2). The
software has **not** been tested on a physical robot.

---

## Contents

This README has 17 numbered sections:

1. [Overview and problem statement](#1-overview-and-problem-statement)
2. [Key features](#2-key-features)
3. [Project status](#3-project-status)
4. [Quick start](#4-quick-start)
5. [Prerequisites and dependencies](#5-prerequisites-and-dependencies)
6. [Installation and build](#6-installation-and-build)
7. [System architecture](#7-system-architecture)
8. [Mission decision logic and state flow](#8-mission-decision-logic-and-state-flow)
9. [ROS interfaces](#9-ros-interfaces)
10. [Running the project](#10-running-the-project)
11. [The seven assessment scenarios](#11-the-seven-assessment-scenarios)
12. [Additional validation: E18 and NAV-FAIL](#12-additional-validation-e18-and-nav-fail)
13. [Testing and validation results](#13-testing-and-validation-results)
14. [Evidence and documentation](#14-evidence-and-documentation)
15. [Known limitations](#15-known-limitations)
16. [Future improvements](#16-future-improvements)
17. [Troubleshooting](#17-troubleshooting)

---

## 1. Overview and problem statement

The café has five places the robot cares about: **home** (where it parks), the
**kitchen** (where food is loaded) and **table1–table3**. A normal delivery is:

```
home → kitchen (wait for the chef to load) → table (wait for the customer) → home
```

The assessment adds realistic complications: nobody confirms in time, an order is
cancelled while the robot is driving, several tables order together, one table
in a batch does not answer, and so on. The robot must always end in a safe,
consistent state, and food that was not delivered must never be "lost": it goes
back to the kitchen or home, according to a configurable return policy.

## 2. Key features

* **One decision rule** (`next_stop()`) drives every scenario: pick up → deliver
  → return leftovers to the kitchen → go home. No scenario-specific code.
* **Business status separate from physical food state.** An order can be
  `FAILED` while its food is still `ON_BOARD`; the robot never goes idle with food
  on the tray.
* **Two return policies per order**: `VIA_KITCHEN` (undelivered food goes back
  to the kitchen) and `DIRECT_HOME` (food goes home, an operator unloads it).
* **Confirmations with staleness protection**: every confirmation must match the
  current batch, stop, location and wait type, or it is rejected with a reason
  code.
* **Robust navigation handling**: sequence-numbered Nav2 goals (late replies are
  ignored), a per-goal watchdog, configurable retries, goal pre-emption on
  cancellation.
* **Batching**: orders arriving within a short window share one trip, up to the
  tray capacity.
* **Pure-Python mission core** with no ROS imports, tested in milliseconds;
  a thin ROS 2 shell around it.
* **Complete simulation**: café world, TurtleBot3-Waffle-based robot, lidar,
  odometry, AMCL localisation and Nav2 in Gazebo Fortress.
* **Data-driven scenario runner** that replays all assessment scenarios against
  the real manager and real Nav2 and checks every outcome.

## 3. Project status

| Milestone | Deliverable | Status |
|---|---|---|
| M0 | Environment audit, design document, repository skeleton | Approved |
| M1 | Pure-Python mission core + CORE tests | Approved |
| M2 | `butler_interfaces` (messages and services), packaging, licence | Approved |
| M3 | ROS 2 mission manager, Nav2 action client, fake Nav2, integration tests | Approved |
| M4 | Gazebo Fortress café simulation + Nav2 | Approved |
| M5 | All assessment scenarios in simulation via the scenario runner | Approved |
| M6 | Final documentation, demonstration and handover | **In progress** |

Headline results (details in [§13](#13-testing-and-validation-results)):

* **7 assessment requirements**, covered by **10 scenario entries** (S1, S2K,
  S2T, S3A, S3B, S4A, S4B, S5, S6, S7), all pass in Gazebo.
* **2 additional validation entries** (E18 and NAV-FAIL) also pass.
* All **12 entries** were run twice by `scenario_runner.py`: **24/24 runs passed,
  358/358 checks passed**.
* `colcon test`: **224 test results, 0 failures, including 2 opt-in simulation
  tests that are skipped by default**. A separate opt-in run limited to S4B
  passed (40 tests, 0 failures, 0 skipped).
* M4 route validation: **20/20 Nav2 goals succeeded** (4 full café routes).

## 4. Quick start

Assumes ROS 2 Humble, Nav2, Gazebo Fortress, `ros_gz` and `turtlebot3_description`
are installed (see [§5](#5-prerequisites-and-dependencies)) and the repository is
at `~/goat_butler_ws/src/french-door-butler`.

> **Every terminal** used below must contain only ROS 2 Humble and this workspace.
> Do not use a terminal in which another ROS workspace was sourced (for example by
> a `source …/install/setup.bash` line in `~/.bashrc`): its packages can shadow
> these ones. `tools/setup_env.sh` sources Humble (and this workspace once built)
> and prints a warning if it finds another workspace; in that case open a new
> terminal without it. The script never edits `~/.bashrc`.

```bash
# 1. open a NEW terminal (no other ROS workspace sourced)
cd ~/goat_butler_ws

# 2. source ROS 2 Humble (+ this workspace once it is built)
source src/french-door-butler/tools/setup_env.sh

# 3. build and source the workspace
colcon build
source install/setup.bash

# 4. launch the café simulation WITHOUT the manager (the scenario runner starts its own)
ros2 launch butler_sim cafe_sim.launch.py manager:=false
```

In a **second terminal** (also new, same rules; after the build, `setup_env.sh`
sources Humble *and* this workspace):

```bash
cd ~/goat_butler_ws
source src/french-door-butler/tools/setup_env.sh
# 5. run one scenario (S5: three tables, all confirmed; about 1.5 minutes)
ros2 run butler_sim scenario_runner.py --only S5
```

The runner prints `PASS S5 …` and `SUMMARY 1/1 scenario runs passed`.

To drive the robot yourself instead, launch the simulation **with** the manager
(`ros2 launch butler_sim cafe_sim.launch.py`) and use the service calls in
[§10.3](#103-manual-orders-confirmations-and-cancellation).

## 5. Prerequisites and dependencies

| Item | Version used |
|---|---|
| OS | Ubuntu 22.04 |
| ROS 2 | Humble |
| Python | 3.10 |
| Simulator | Gazebo **Fortress** (Gazebo Sim 6.x, `ign` command line) |
| ROS packages | `nav2_bringup` and the Nav2 stack, `ros_gz_sim`, `ros_gz_bridge`, `robot_state_publisher`, `turtlebot3_description`, `rviz2`, `tf2_ros`, `rclpy`, `std_srvs`, `nav2_msgs`, `action_msgs`, `geometry_msgs`, `sensor_msgs` |
| Python libraries | `python3-yaml`, `python3-pytest` (tests) |

The project was developed on a machine where all of these were already installed;
no package was installed for it. `tools/m0_audit.sh` is a read-only script that
reports what is present.

## 6. Installation and build

The project uses its **own** workspace, `~/goat_butler_ws`, so no other workspace
is touched.

```bash
mkdir -p ~/goat_butler_ws/src
git clone <repository-url> ~/goat_butler_ws/src/french-door-butler

# NEW terminal, only ROS 2 Humble sourced:
cd ~/goat_butler_ws
source src/french-door-butler/tools/setup_env.sh   # sources Humble (+ workspace if built);
                                                    # warns if other workspaces are sourced
colcon build
source install/setup.bash
```

`tools/setup_env.sh` never edits `~/.bashrc`. If it warns that other workspaces
are sourced, open a new terminal in which only Humble is sourced.

Packages:

| Package | Build type | Contents |
|---|---|---|
| `butler_interfaces` | ament_cmake | `msg/Order.msg`, `msg/ButlerStatus.msg`, `srv/SubmitOrders.srv`, `srv/CancelOrder.srv`, `srv/Confirm.srv` |
| `butler_robot` | ament_python | `butler_robot/core/` (pure-Python mission core), `butler_node.py` (`butler_manager`), `nav_client.py`, `parameters.py`, `ros_conversions.py`, `fake_nav2.py`, `config/butler.yaml`, `launch/butler_manager.launch.py` |
| `butler_sim` | ament_cmake | `worlds/cafe.sdf`, `maps/cafe.{pgm,yaml}`, `urdf/butler_waffle.urdf`, `config/{bridge,nav2_params,butler_cafe}.yaml`, `launch/cafe_sim.launch.py`, `scenarios/scenarios.yaml`, `scripts/{scenario_runner,sim_route_check,generate_cafe}.py` |

## 7. System architecture

```mermaid
flowchart LR
  actor["Staff / customers / operator<br/>(ros2 CLI or scenario_runner.py)"]
  subgraph manager["butler_manager (butler_robot)"]
    shell["ROS 2 shell<br/>butler_node.py · nav_client.py<br/>parameters.py · ros_conversions.py"]
    core["Pure-Python mission core<br/>core/: OrderBook · Mission · next_stop()"]
    shell -- events --> core
    core -- commands --> shell
  end
  actor -- "/butler/submit_orders<br/>/butler/confirm<br/>/butler/cancel_order<br/>/butler/resume" --> shell
  shell -- "/butler/status" --> actor
  shell -- "navigate_to_pose (action)" --> nav2["Nav2<br/>AMCL · planner · controller<br/>BT navigator · map_server"]
  nav2 -- "/cmd_vel" --> bridge["ros_gz_bridge<br/>(cafe_bridge)"]
  bridge -- "/cmd_vel" --> gz["Gazebo Fortress<br/>café world + robot"]
  gz -- "odom · scan · tf · clock<br/>joint_states" --> bridge
  bridge -- "/odom · /scan<br/>/tf (odom→base_footprint)" --> nav2
  bridge -- "/joint_states" --> rsp["robot_state_publisher"]
  rsp -- "/tf (wheels), /tf_static" --> nav2
  bridge -. "/clock (all nodes use sim time)" .-> nav2
  bridge -. "/clock" .-> shell
```

| Layer | Where | Role |
|---|---|---|
| **Mission core** | `butler_robot/butler_robot/core/` | Plain Python, no ROS imports. Takes events (order, arrival, timeout, confirmation) and returns commands (navigate, cancel goal, start timer, publish status). Holds all decisions. |
| **ROS 2 interface layer** | `butler_node.py`, `nav_client.py`, `parameters.py`, `ros_conversions.py` | Turns services, timers and action replies into core events and executes the core's commands. Makes no decisions. |
| **Butler mission manager** | node `butler_manager` | The core + shell as one ROS node: services, status topic, Nav2 action client. |
| **Nav2 navigation** | `nav2_bringup` with `butler_sim/config/nav2_params.yaml` | Localisation (AMCL on the café map), planning, control, recovery behaviours. |
| **Gazebo simulation** | `butler_sim` | Café world, robot with differential drive and 360° lidar, bridge to ROS 2. |

Design details and the reasoning behind each decision: [docs/design.md](docs/design.md).

## 8. Mission decision logic and state flow

After **every** event the core asks one question, `next_stop()`, and answers it
with the first rule that applies:

| Priority | Condition | Next stop |
|---|---|---|
| 1 | an order is waiting to be picked up | **kitchen** (pick-up) |
| 2 | food on board for a table | **first such table** (submission order) |
| 3 | leftover food on board with policy `VIA_KITCHEN` (and the kitchen is reachable) | **kitchen** (return) |
| 4 | otherwise | **home** |

A cancellation or timeout only changes the order book; the rule is evaluated
again and the robot changes course only if the answer changed (pre-empting the
current Nav2 goal when needed).

```mermaid
stateDiagram-v2
  [*] --> IDLE
  IDLE --> BATCHING: order submitted
  BATCHING --> NAVIGATING: batch window ends
  NAVIGATING --> WAITING: arrived at kitchen / table / home (unload)
  NAVIGATING --> NAVIGATING: arrived without waiting, or re-planned
  WAITING --> NAVIGATING: confirmed or timed out
  NAVIGATING --> IDLE: arrived home, nothing left
  WAITING --> IDLE: operator unloaded at home
  NAVIGATING --> ERROR: home unreachable
  ERROR --> NAVIGATING: /butler/resume
```

Order **status**: `PENDING → ASSIGNED → IN_DELIVERY → DELIVERED`, or `CANCELLED`
/ `FAILED` (reason `KITCHEN_TIMEOUT`, `TABLE_TIMEOUT` or `NAV_FAILED`).
**Food** state: `NOT_LOADED → ON_BOARD → HANDED_OVER`, or
`RETURNED_TO_KITCHEN` / `UNLOADED_AT_HOME`.

## 9. ROS interfaces

### Topics

| Topic | Type | Publisher → subscriber |
|---|---|---|
| `/butler/status` | `butler_interfaces/msg/ButlerStatus` | `butler_manager` → anyone. Reliable + transient-local (latched), published on change |
| `/cmd_vel` | `geometry_msgs/msg/Twist` | Nav2 (velocity smoother) → bridge → Gazebo DiffDrive |
| `/odom` | `nav_msgs/msg/Odometry` | Gazebo → bridge → Nav2 |
| `/scan` | `sensor_msgs/msg/LaserScan` | Gazebo lidar (frame `base_scan`) → bridge → AMCL, costmaps |
| `/tf`, `/tf_static` | `tf2_msgs/msg/TFMessage` | bridge (odom→base_footprint), AMCL (map→odom), `robot_state_publisher` (robot links) |
| `/clock` | `rosgraph_msgs/msg/Clock` | Gazebo → bridge → all nodes (simulation time) |
| `/joint_states` | `sensor_msgs/msg/JointState` | Gazebo → bridge → `robot_state_publisher` |
| `/overhead_camera` | `sensor_msgs/msg/Image` | fixed overhead camera in the world (1 Hz), used for evidence images |

### Services (all on `butler_manager`)

| Service | Type | Purpose |
|---|---|---|
| `/butler/submit_orders` | `butler_interfaces/srv/SubmitOrders` | One or more tables + return policy (`0` default, `1` via kitchen, `2` direct home). Returns the order ids |
| `/butler/confirm` | `butler_interfaces/srv/Confirm` | `type` `1` kitchen loaded, `2` table received, `3` home unloaded; with `batch_id`, `location`, optional `order_ids`. Reply codes: `ACCEPTED`, `STALE_BATCH`, `NOT_WAITING`, `WRONG_LOCATION`, `WRONG_TYPE`, `UNKNOWN_ORDER`, `DUPLICATE` |
| `/butler/cancel_order` | `butler_interfaces/srv/CancelOrder` | Cancel one order. Reply codes: `ACCEPTED`, `UNKNOWN_ORDER`, `ALREADY_FINISHED` |
| `/butler/resume` | `std_srvs/srv/Trigger` | Leave the `ERROR` state |

### Navigation action

| Action | Type | Server → client |
|---|---|---|
| `/navigate_to_pose` | `nav2_msgs/action/NavigateToPose` | Nav2 `bt_navigator` (or `fake_nav2`) → `butler_manager` |

Location poses are parameters (`locations.<name>: [x, y, yaw]` in frame `map`).
The simulation uses `butler_sim/config/butler_cafe.yaml`:

| Location | x, y, yaw |
|---|---|
| home | 0.00, 0.00, 0 |
| kitchen | 3.00, 1.55, +π/2 |
| table1 / table2 / table3 | 1.5 / 3.5 / 5.5, −0.85, −π/2 |

### TF chain

```
map ──(AMCL)──> odom ──(Gazebo DiffDrive via bridge)──> base_footprint
    ──(robot_state_publisher)──> base_link ──> base_scan, wheel_left_link,
                                               wheel_right_link, caster links
```

## 10. Running the project

All commands assume a terminal set up as in [§6](#6-installation-and-build)
(`setup_env.sh` sourced after building).

### 10.1 Manager with fake Nav2 (no simulator)

```bash
ros2 launch butler_robot butler_manager.launch.py
```

Starts `butler_manager` and `fake_nav2`, a scriptable stand-in for Nav2 that
"arrives" after `travel_time_sec`. Its `behaviours` parameter can script failures,
e.g. `['table1:abort', 'kitchen:hang', 'table2:reject']`. Launch arguments:
`params_file` (default `butler_robot/config/butler.yaml`), `use_fake_nav`
(default `true`), `use_sim_time` (default `false`). The poses in `butler.yaml` are
placeholders for this mode only.

### 10.2 Full Gazebo simulation

```bash
ros2 launch butler_sim cafe_sim.launch.py
```

Starts Gazebo Fortress with the café, spawns the robot, the bridge,
`robot_state_publisher`, Nav2 (after 5 s) and `butler_manager` with the café poses
and simulation time (after 8 s). Arguments:

| Argument | Default | Effect |
|---|---|---|
| `gui` | `true` | `false` runs Gazebo headless |
| `nav` | `true` | start Nav2 |
| `manager` | `true` | start `butler_manager` (needs `nav:=true`) |
| `rviz` | `false` | start RViz with Nav2's default view |

Automatic route check (needs the manager, i.e. the default launch above):

```bash
ros2 run butler_sim sim_route_check.py   # home→kitchen→table1→table2→table3→home, exit 0 = pass
```

> ⚠️ **Do not combine these launches** (each causes duplicate nodes or wrong poses):
>
> 1. `butler_manager.launch.py use_fake_nav:=false` **to drive the simulation**: it
>    loads the placeholder poses from `butler.yaml`, not the café poses. Use
>    `cafe_sim.launch.py` (it starts the manager with the correct poses).
> 2. `cafe_sim.launch.py` (manager on by default) **plus** `butler_manager.launch.py`:
>    two `butler_manager` nodes, and with the default `use_fake_nav:=true` a second
>    `navigate_to_pose` server (`fake_nav2`) next to Nav2.
> 3. `scenario_runner.py` against `cafe_sim.launch.py` **without** `manager:=false`:
>    the runner starts its own manager for every scenario, so there would be two.

### 10.3 Manual orders, confirmations and cancellation

With the manager running (10.1 or 10.2), in another terminal:

```bash
# watch the robot (latched status)
ros2 topic echo /butler/status --qos-durability transient_local --qos-reliability reliable

# order for two tables (return_policy: 0 default, 1 via kitchen, 2 direct home)
ros2 service call /butler/submit_orders butler_interfaces/srv/SubmitOrders \
  "{tables: [table1, table2], return_policy: 0}"

# kitchen loaded the food (type 1); use the batch_id shown in /butler/status
ros2 service call /butler/confirm butler_interfaces/srv/Confirm \
  "{type: 1, batch_id: b1, location: kitchen}"

# customer at table1 received it (type 2)
ros2 service call /butler/confirm butler_interfaces/srv/Confirm \
  "{type: 2, batch_id: b1, location: table1}"

# cancel an order
ros2 service call /butler/cancel_order butler_interfaces/srv/CancelOrder "{order_id: o2}"

# operator unloaded returned food at home (type 3, DIRECT_HOME policy)
ros2 service call /butler/confirm butler_interfaces/srv/Confirm \
  "{type: 3, batch_id: b1, location: home}"

# leave ERROR (only after "HOME unreachable")
ros2 service call /butler/resume std_srvs/srv/Trigger
```

A confirmation is accepted only while the robot is `WAITING` at that location for
that type in that batch; otherwise the reply carries the rejection code.

### 10.4 Scenario runner

```bash
# terminal 1: simulation WITHOUT the manager
ros2 launch butler_sim cafe_sim.launch.py manager:=false      # add gui:=false for headless

# terminal 2:
ros2 run butler_sim scenario_runner.py                         # all 12 entries
ros2 run butler_sim scenario_runner.py --only S4B,S7           # a selection
ros2 run butler_sim scenario_runner.py --repeat 2 --report /tmp/report.json \
    --snapshots /tmp/snapshots --logs /tmp/manager_logs
```

Scenarios are data in `butler_sim/scenarios/scenarios.yaml`. For each one the
runner starts a fresh `butler_manager` with the scenario's parameter overrides,
plays kitchen staff, customers and operator through the services (reacting only
to `/butler/status`), and checks:

* every Nav2 goal sent and its result (pre-empted goals: CANCELED or ABORTED, plus
  the manager's pre-emption log line);
* the route physically reached (robot pose from TF when each goal succeeded);
* every order's status, food state and reason;
* the final robot state;
* the reply code of each scripted confirmation or cancellation;
* consistency rules on every status message.

Exit code 0 means every selected scenario passed. The runner contains no mission
logic. One pass of all 12 entries took about 16–17 minutes.

## 11. The seven assessment scenarios

The 7 assessment requirements are covered by 10 scenario entries (requirements 2,
3 and 4 each have two entries). All results below are from **simulation**
(Gazebo Fortress + Nav2), two complete passes of `scenario_runner.py`, identical
outcome in both. Routes: H home, K kitchen, T table.

| # | Requirement | Entry | Route | Robot behaviour | Result |
|---|---|---|---|---|---|
| 1 | Deliver without any confirmation | S1 | H→K→T1→H | Confirmations disabled by parameter; arrival counts as confirmation | ✅ 2/2, order `DELIVERED` |
| 2 | Wait for confirmation; on timeout return home | S2K | H→K→H | Kitchen never loads: after the timeout the robot goes home | ✅ 2/2, `FAILED / NOT_LOADED / KITCHEN_TIMEOUT` |
| | | S2T | H→K→T1→H | Table never confirms; `DIRECT_HOME` policy: food goes home, operator confirms unloading | ✅ 2/2, `FAILED / UNLOADED_AT_HOME / TABLE_TIMEOUT` |
| 3 | No kitchen confirmation → home; no table confirmation → kitchen → home | S3A | H→K→H | Kitchen timeout → home | ✅ 2/2, `FAILED / NOT_LOADED / KITCHEN_TIMEOUT` |
| | | S3B | H→K→T1→K→H | Table timeout; `VIA_KITCHEN`: food returned to the kitchen, then home | ✅ 2/2, `FAILED / RETURNED_TO_KITCHEN / TABLE_TIMEOUT` |
| 4 | Cancellation: on the way to the kitchen → home; on the way to the table → kitchen → home | S4A | H→(K)→H | Cancelled 4 s into the kitchen trip: kitchen goal pre-empted, robot returns home | ✅ 2/2, `CANCELLED / NOT_LOADED` |
| | | S4B | H→K→(T1)→K→H | Cancelled 3 s into the table trip: table goal pre-empted, food returned to the kitchen | ✅ 2/2, `CANCELLED / RETURNED_TO_KITCHEN` |
| 5 | Several orders → all tables → home | S5 | H→K→T1→T2→T3→H | One batch, one pick-up, three deliveries. Also sends a wrong-location, a stale-batch, a wrong-type and a late confirmation, all rejected | ✅ 2/2, all `DELIVERED`; rejections as expected |
| 6 | Several orders, one table does not confirm → skip it, kitchen → home | S6 | H→K→T1→T2→T3→K→H | Table1 times out (its late confirmation is rejected), table2 and table3 delivered, table1's food back to the kitchen | ✅ 2/2, T1 `FAILED / RETURNED_TO_KITCHEN`, T2+T3 `DELIVERED` |
| 7 | Several orders, one cancelled → skip it, kitchen → home | S7 | H→K→T1→T3→K→H | Table2 cancelled while driving to table1: no pre-emption (target unchanged), table2 skipped, its food back to the kitchen | ✅ 2/2, T2 `CANCELLED / RETURNED_TO_KITCHEN`, T1+T3 `DELIVERED` |

(K) / (T1) = goal sent but pre-empted. In every run the robot ended `IDLE` at home
with no open batch.

## 12. Additional validation: E18 and NAV-FAIL

Two entries beyond the assessment requirements, run in the same two passes:

| Entry | Purpose | Route | Result |
|---|---|---|---|
| **E18** | Mixed return policies in one batch: table1 `VIA_KITCHEN`, table2 `DIRECT_HOME`, neither table confirms | H→K→T1→T2→K→H | ✅ 2/2. Only table1's food is unloaded at the kitchen; table2's food stays on board and is unloaded by the operator at home |
| **NAV-FAIL** | Real Nav2 failure: table2's pose is configured off the map | H→K→T1→K→H | ✅ 2/2. Nav2 aborts the goal to table2, the manager retries once, Nav2 aborts again; table2's order becomes `FAILED / NAV_FAILED` and its food is returned to the kitchen |

## 13. Testing and validation results

Three test levels, the same scenarios at each level:

| Level | What runs | Command |
|---|---|---|
| **CORE** | Mission core with simulated time and navigator (no ROS) | `cd src/french-door-butler/butler_robot && python3 -m pytest test` |
| **INT** | Real `butler_manager` + `fake_nav2` + test actor over ROS (one process, private domain) | part of `colcon test` |
| **SIM** | Gazebo + Nav2 + `scenario_runner.py` / `sim_route_check.py` | opt-in, see below |

```bash
cd ~/goat_butler_ws && source src/french-door-butler/tools/setup_env.sh
colcon test && colcon test-result --verbose

# opt-in simulation tests (start and stop Gazebo themselves; about 2 min + about 17 min)
BUTLER_SIM_E2E=1 colcon test --packages-select butler_sim
BUTLER_SIM_E2E=1 BUTLER_SIM_SCENARIOS=S4B colcon test --packages-select butler_sim   # selection
```

| Result | Value |
|---|---|
| `colcon test` (all 3 packages, clean build) | **224 test results, 0 errors, 0 failures**; the 224 include **2 skipped** opt-in tests |
| The 2 skipped tests | `test_sim_e2e` (M4 route) and `test_sim_scenarios` (scenario wrapper): skipped unless `BUTLER_SIM_E2E=1` |
| Separate opt-in run, `BUTLER_SIM_E2E=1 BUTLER_SIM_SCENARIOS=S4B` | 40 tests, 0 failures, 0 skipped: the M4 route test plus **only the S4B entry** through the wrapper |
| Full Gazebo validation, run separately with `scenario_runner.py --repeat 2` (12 entries × 2 passes) | **24/24 runs passed, 358/358 checks passed** |
| M4 route validation (4 complete routes) | **20/20 Nav2 goals succeeded**, all orders delivered |
| Stop accuracy (M5, all stops) | worst 0.262 m / 0.272 rad (runner bounds 0.35 m / 0.4 rad) |
| Lint | `ament_flake8` 0 findings; `ament_copyright` no problems; `ament_xmllint` OK |

The 358 scenario checks are made inside `scenario_runner.py` during the separate
two-pass run; they are **not** part of the 224 `colcon test` results, and the
S4B-only pytest run did not execute the other 11 entries. Watchdog expiry, goal rejection, late or orphan
goals, home unreachable → `ERROR` → resume, tray capacity and batching edge cases
are tested at CORE and INT level (with `fake_nav2`), not in Gazebo.

## 14. Evidence and documentation

| File | Content |
|---|---|
| [docs/evidence/m5_scenarios_report.json](docs/evidence/m5_scenarios_report.json) | Full M5 report: 24 runs, every check, Nav2 goals and results, arrival poses |
| [docs/images/m4_cafe_overhead.png](docs/images/m4_cafe_overhead.png) | Overhead view of the café after a complete route |
| [docs/design.md](docs/design.md) | Architecture, interfaces, decision rule, data model, test strategy, with the reasoning ("Why" boxes); §21–§23 record what was built differently from the original plan |
| [docs/DEVELOPMENT_LOG.md](docs/DEVELOPMENT_LOG.md) | Milestone-by-milestone log: plans, problems, fixes, test results |
| [docs/traceability.md](docs/traceability.md) | Assessment requirement → implementation → test → status |
| [LICENSE](LICENSE), [NOTICE](NOTICE) | Apache License 2.0; copyright notice |

## 15. Known limitations

* **Simulation only.** Nothing has been run on a physical robot; real sensors,
  wheel slip, people in the aisles and network latency are untested.
* **Stops land at the edge of Nav2's tolerance.** Nav2's goal checker (0.25 m /
  0.25 rad, unchanged defaults) stops the robot as soon as it is inside the
  tolerance, so typical stop errors are 0.20–0.25. The runner's sanity bounds are
  0.35 m / 0.4 rad.
* **Pre-emption appears as ABORTED** on Nav2 Humble when the new goal reaches
  `bt_navigator` before the cancel; the manager ignores that late reply.
* **Some failure modes are tested only without Gazebo** (CORE/INT with
  `fake_nav2`): watchdog expiry, goal rejection, late/orphan goals, home
  unreachable → `ERROR` → resume, tray capacity, joining/queuing orders.
* **Start-up order matters**: orders sent before the manager has discovered Nav2
  put it in `ERROR` ("navigation server not available"). `cafe_sim.launch.py`
  delays the manager by 8 s; the scenario runner waits for discovery.
* Simulation timeouts in `scenarios.yaml` are 15 s (simulation time) instead of the
  30 s default, to keep runs short.
* No IMU on the simulated robot (nothing in the stack uses it); no rosbags
  recorded; no RViz visualisation of orders.
* Gazebo with `gui:=true` can take a few seconds to exit after the launch is
  stopped; RViz may log a harmless shader warning on some NVIDIA drivers.

## 16. Future improvements

* Test on a physical robot (e.g. a real TurtleBot3 Waffle) with a mapped café.
* RViz markers showing orders, the current stop and the tray contents.
* Record rosbags of scenario runs as replayable evidence.
* Fault injection in simulation (e.g. blocked aisle) for the watchdog and
  home-unreachable cases.
* Tighter final positioning (a stricter goal checker or slower final approach),
  after measuring the trade-off with run time.
* A small operator UI for kitchen and table confirmations.

## 17. Troubleshooting

| Symptom | Cause and fix |
|---|---|
| `setup_env.sh` warns "other workspaces are already sourced" | Your `~/.bashrc` sources another workspace. Open a new terminal in which only `/opt/ros/humble/setup.bash` is sourced |
| `Package 'butler_sim' not found` | Workspace not built or not sourced: `colcon build && source install/setup.bash` |
| Manager status `ERROR`, log "navigation server not available" | Orders were sent before Nav2 was up; they end `FAILED / NAV_FAILED`. Wait until Nav2 is active, call `ros2 service call /butler/resume std_srvs/srv/Trigger` (the robot retries home), then submit the orders again |
| Robot does not move in Gazebo | Check that Nav2 started (`ros2 node list` shows `/bt_navigator`) and that `/clock` is published (`ros2 topic hz /clock`) |
| Two `butler_manager` nodes / unexpected behaviour | A conflicting launch combination, see the warning in [§10.2](#102-full-gazebo-simulation) |
| Confirmation rejected | Read the reply code: the robot must be `WAITING` at that location, for that type, in the current `batch_id` (see `/butler/status`) |
| `ros2 topic echo /butler/status` shows nothing | Use `--qos-durability transient_local --qos-reliability reliable` |
| Gazebo processes still running after Ctrl-C | Wait a few seconds; if they remain, stop the remaining `ign gazebo` processes |
| `libEGL warning: failed to create dri2 screen` in headless mode | Harmless; the lidar and camera still render |

---

Licensed under the [Apache License 2.0](LICENSE). Copyright 2026 Sreekeerthi M.
