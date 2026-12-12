# French Door Café Butler Robot

ROS 2 Humble · Nav2 · Gazebo Sim Fortress · Python

An autonomous restaurant butler for the GOAT Robotics ROS Developer assessment. The
robot takes orders, collects food at the kitchen, delivers it to tables, and returns
home. It handles confirmations, timeouts, cancellations and multi-order batches
through **one generic decision rule** instead of seven scenario-specific programs.

> **Status: M0 (environment audit and design).** No application code yet.
> See the milestone table below.

## Milestones

| M | Deliverable | Status |
|---|---|---|
| M0 | Environment audit, design document, repository skeleton | In review |
| M1 | `butler_interfaces` (messages and services) | — |
| M2 | Mission core + CORE tests (all scenarios) | — |
| M3 | ROS node, Nav2 client, fake Nav2, integration tests | — |
| M4 | Café simulation (Gazebo Fortress + Nav2) | — |
| M5 | All seven scenarios in simulation | — |
| M6 | Visualisation, final documentation, results | — |

## Documentation

* [Design document](docs/design.md): architecture, interfaces, decision rule,
  data model, test strategy, with the reasoning behind each decision
* [Development log](docs/DEVELOPMENT_LOG.md): what happened in each milestone,
  problems and results
* [Traceability matrix](docs/traceability.md): every assessment requirement →
  implementation → test

## Workspace setup (M0)

The project uses its **own** workspace so that no existing workspace is touched.

```bash
# 1. Make sure the dedicated workspace does not exist yet
ls -d ~/goat_butler_ws 2>/dev/null && echo "exists: stop and review" || echo "ok"

# 2. Create it and get the repository into src/
mkdir -p ~/goat_butler_ws/src
git clone <repository-or-bundle> ~/goat_butler_ws/src/french-door-butler

# 3. Run the read-only environment audit (writes only a report file in ~)
source /opt/ros/humble/setup.bash
bash ~/goat_butler_ws/src/french-door-butler/tools/m0_audit.sh
```

Build, launch, order, confirmation, cancellation and test instructions will be added
from M1 onwards.

<!--
Final README structure (completed in M6):
 1 Title  2 Problem statement  3 Objectives  4 Features  5 Software architecture
 6 ROS communication architecture  7 State machine  8 Dependencies  9 Installation
 10 Build  11 Launch  12 Submitting orders  13 Confirmations  14 Cancellation
 15 Testing  16 Results for all seven scenarios  17 Limitations  18 Future work
-->
