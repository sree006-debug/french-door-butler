# Development Log

One entry per milestone. Results are recorded only once they have actually been
observed, together with *where* they were observed (Claude's sandbox or the target
machine). Anything not yet run is marked **pending**.

---

## M0: Environment audit, design and repository skeleton

**Date:** 2026-12-12 · **Status:** in review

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
