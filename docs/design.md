# French Door Café Butler Robot: Design Document

| | |
|---|---|
| Status | **Approved design (Phase 2), M0** |
| Platform | Ubuntu 22.04 · ROS 2 Humble · Nav2 1.1.x · Gazebo Sim Fortress (pending M0 audit) |
| Language | Python 3.10 (rclpy) |
| Last updated | 2026-12-12 (M1: milestones M1/M2 swapped at review; M3 implementation notes in §21) |

This document is the single source of truth for *what* is built and *why*.
`DEVELOPMENT_LOG.md` records *how* each milestone went; `traceability.md` maps every
assessment requirement to code and tests.

> **Reading guide for the interview.** Boxes marked **Why** give the argument to make
> when someone asks why a decision was taken. Each one names the alternative
> that was rejected.

---

## 1. Problem and scope

A single mobile robot serves French Door Café: one **home** position, one **kitchen**,
and tables **table1–table3**. Orders arrive with a table number. The robot collects
food at the kitchen, delivers it, and returns home. Seven scenarios (§3) add
confirmations, timeouts, cancellations and multi-order batches.

**What this project really tests** is task-level orchestration. Nav2 already solves
"drive from A to B". Our code decides, after every event, *where the robot should go
next* and *what the state of every order and every piece of food is*.

Out of scope: fleets (one robot only), real kitchen/table hardware (confirmations are
simulated through ROS services and documented as such), manipulation of food.

---

## 2. Design principles

1. **One generic decision rule** instead of seven scenario programs (§8).
2. **Functional core, imperative shell**: all decisions live in plain Python with no
   ROS imports; a thin rclpy layer translates ROS callbacks into events and executes
   the core's commands (§4).
3. **Business status ≠ physical cargo**: what the café thinks happened to an order is
   tracked separately from where the food physically is (§6).
4. **Event-driven, non-blocking**: no `sleep`, no polling loops, no blocking calls in
   callbacks (§12).
5. **Every asynchronous reply is validated** against a token before it may change
   state (§11, §5.3).
6. **Configuration over code**: locations, timeouts and policies are ROS parameters
   loaded from YAML (§14).

---

## 3. Requirements and interpretations

### 3.1 The seven scenarios (from *ROS Assessment Task.pdf*)

| # | Situation | Required route |
|---|---|---|
| 1 | Order, no confirmations required | H → K → T → H |
| 2 | Waits for confirmation at kitchen or table; returns home after timeout | K timeout: H → K → H · T timeout: H → K → T → **H** |
| 3a | No confirmation at kitchen | H → K → (timeout) → H |
| 3b | Kitchen confirms, table does not | H → K → T → (timeout) → **K → H** |
| 4a | Cancelled while going to kitchen | … → H |
| 4b | Cancelled while going to table | … → K → H |
| 5 | Orders for several tables, all confirmed | H → K → T1 → T2 → T3 → H |
| 6 | T1 does not confirm | H → K → T1 → T2 → T3 → K → H |
| 7 | T2 cancelled | H → K → T1 → T3 → K → H |

### 3.2 Ambiguities and the chosen interpretation

| ID | Ambiguity | Decision |
|---|---|---|
| A1 | S1 needs no confirmation; S2–S7 do | Parameters `require_kitchen_confirmation`, `require_table_confirmation`. When `false`, arrival **synthesises** the confirmation event, so S1 uses the same code path |
| A2 | After a table timeout S2 says "home", S3b says "kitchen, then home" | **Return policy per request, effective per batch** (§9): `DIRECT_HOME` reproduces S2, `VIA_KITCHEN` reproduces S3b. Both routes are preserved and tested |
| A3 | S7: order cancelled *before* pickup | Its food is never loaded, so there is nothing to return: after T3 the robot goes straight home. S7 as written (cancel after pickup) matches the spec exactly. The variant is tested separately (E8) |
| A4 | Kitchen confirmation per batch or per order | `Confirm` carries `order_ids`; empty = all orders of the stop. Orders the kitchen does not load go back to `PENDING` for the next batch (beyond spec, optional) |
| A5 | Orders arriving during a mission | Join the current batch until pickup is confirmed; afterwards they queue for the next batch (§13) |
| A6 | Orders sent one by one | Configurable `batch_window_sec`; one request may also carry several tables |
| A7 | Visiting order for several tables | FIFO by first order (matches the spec's T1, T2, T3) |
| A8 | Late / duplicate / stale confirmations | Rejected with a reason code; never change state (§5.3) |
| A9 | Navigation failure (spec silent) | Watchdog + retries (§11); then the stop's orders fail and the decision rule continues |
| A10 | Undelivered food brought home | Food stays `ON_BOARD` until an operator confirms unloading at home (§10) |
| A11 | Food returned to the kitchen | Unloaded on arrival, no confirmation needed (assumption, documented) |

---

## 4. Architecture

```mermaid
flowchart LR
  actors["Host / kitchen / customers<br/>(ros2 CLI or scenario_runner)"]
  subgraph mgr["butler_manager node"]
    shell["ButlerNode<br/>rclpy shell: services, timers,<br/>parameters, status publisher"]
    core["Mission + OrderBook<br/>pure Python, no ROS imports"]
    nav["NavClient<br/>NavigateToPose action client"]
    shell -- "events" --> core
    core -- "commands" --> shell
    shell --> nav
  end
  actors -- "SubmitOrders / CancelOrder / Confirm" --> shell
  nav -- "navigate_to_pose (action)" --> nav2["Nav2 stack"]
  nav2 <--> sim["Gazebo Sim Fortress<br/>via ros_gz_bridge"]
  shell -- "/butler/status" --> viz["butler_viz"] --> rviz["RViz2"]
  shell -- "/butler/status" --> actors
```

### 4.1 Functional core, imperative shell

* **Core** (`OrderBook`, `Mission`): receives events (`OrderSubmitted`, `Confirmed`,
  `NavResult(seq, outcome)`, `Timeout(token)`, …) and returns commands
  (`Navigate(stop, seq)`, `CancelNav(seq)`, `StartTimer(token, sec)`, `Publish`).
  It takes the current time as an argument and never reads a clock itself, so tests
  are deterministic and run without ROS.
* **Shell** (`ButlerNode`, `NavClient`): owns everything ROS-specific (services,
  action client, timers, parameters, QoS) and nothing else. It never decides.

> **Why.** The logic that GOAT will judge (scenarios, cancellation, staleness) is
> tested in milliseconds with plain `pytest`, with no ROS or Gazebo needed. The
> rejected alternative, logic inside ROS callbacks, can only be tested by launching
> nodes, which is slow and timing-dependent.

### 4.2 Nodes

| Node | Responsibility | Runs in |
|---|---|---|
| `butler_manager` | Order management, mission logic, confirmations, navigation client | Always |
| `butler_viz` | `/butler/status` → `MarkerArray` for RViz (pure observer) | Demo |
| `fake_nav2` | Scriptable `NavigateToPose` action server | Tests |
| `scenario_runner` | Plays kitchen and customers from `scenarios.yaml` (as built in `butler_sim`, §23) | Tests and demo |

> **Why one manager node and not four** (order / mission / navigation / confirmation)?
> Those responsibilities share tightly coupled state: the current stop, the cargo and
> the order statuses. Splitting them into processes would mean copying that state
> over topics and would create race conditions (a cancel reaching one node while
> another acts on stale data). Responsibilities are separated as **modules**, not
> processes.

### 4.3 Packages and repository layout

```
french-door-butler/                 (git repository → cloned into ~/goat_butler_ws/src/)
├── butler_interfaces/              ament_cmake  · msg/srv definitions          (M1)
├── butler_robot/                   ament_python · core, node, nav client,      (M2–M3)
│   ├── butler_robot/                              fake_nav2, scenario_runner, viz
│   ├── config/butler.yaml
│   ├── scenarios/scenarios.yaml
│   └── test/
├── butler_sim/                     ament_cmake  · world, robot model, map,     (M4)
│                                                  bridge, Nav2 params, launch, RViz
├── docs/   design.md · DEVELOPMENT_LOG.md · traceability.md
└── tools/  m0_audit.sh · setup_env.sh
```

> **Why three packages.** Message generation (`rosidl`) requires an ament_cmake
> package. Simulation assets are kept apart from logic so that the same
> `butler_robot` package would run unchanged on a real robot.

---

## 5. ROS communication interfaces

| Interface | Kind | Purpose |
|---|---|---|
| `/butler/submit_orders` | service `SubmitOrders` | Host submits one or more orders |
| `/butler/cancel_order` | service `CancelOrder` | Cancel one order |
| `/butler/confirm` | service `Confirm` | Kitchen loaded / customer received / operator unloaded at home |
| `/butler/resume` | service `std_srvs/Trigger` | Leave `ERROR` after an operator intervention |
| `/butler/status` | topic `ButlerStatus` | Full observable state, published **on change** |
| `navigate_to_pose` | action client `nav2_msgs/NavigateToPose` | Drive to a stop |

### 5.1 Planned definitions (created in M1)

```
# Order.msg
uint8 PENDING=0
uint8 ASSIGNED=1
uint8 IN_DELIVERY=2
uint8 DELIVERED=3
uint8 CANCELLED=4
uint8 FAILED=5
uint8 FOOD_NOT_LOADED=0
uint8 FOOD_ON_BOARD=1
uint8 FOOD_HANDED_OVER=2
uint8 FOOD_RETURNED_TO_KITCHEN=3
uint8 FOOD_UNLOADED_AT_HOME=4
uint8 REASON_NONE=0
uint8 REASON_KITCHEN_TIMEOUT=1
uint8 REASON_TABLE_TIMEOUT=2
uint8 REASON_NAV_FAILED=3
string order_id
string table
string batch_id
uint8  status
uint8  food
uint8  reason
uint8  return_policy           # VIA_KITCHEN=1, DIRECT_HOME=2 (resolved, never DEFAULT)

# SubmitOrders.srv
uint8 POLICY_DEFAULT=0
uint8 POLICY_VIA_KITCHEN=1
uint8 POLICY_DIRECT_HOME=2
string[] tables
uint8    return_policy         # applies to every order in this request
---
uint8 ACCEPTED=0
uint8 EMPTY_REQUEST=1
uint8 UNKNOWN_TABLE=2
uint8 INVALID_POLICY=3
bool     accepted
uint8    code
string   message
string[] order_ids

# CancelOrder.srv
string order_id
---
uint8 ACCEPTED=0
uint8 UNKNOWN_ORDER=1
uint8 ALREADY_FINISHED=2
bool   accepted
uint8  code
string message

# Confirm.srv
uint8 KITCHEN_LOADED=1
uint8 TABLE_RECEIVED=2
uint8 HOME_UNLOADED=3
uint8    type
string   batch_id
string   location              # "kitchen" | "home" | table name
string[] order_ids             # empty = every order expected at this stop
---
uint8 ACCEPTED=0
uint8 STALE_BATCH=1
uint8 NOT_WAITING=2
uint8 WRONG_LOCATION=3
uint8 WRONG_TYPE=4
uint8 UNKNOWN_ORDER=5
uint8 DUPLICATE=6
bool   accepted
uint8  code
string message

# ButlerStatus.msg
builtin_interfaces/Time stamp
string  robot_state            # IDLE | BATCHING | NAVIGATING | WAITING | ERROR
string  batch_id
string  stop_location          # current target or waiting location
string  stop_purpose           # PICKUP | DELIVER | RETURN | HOME
uint8   wait_type              # Confirm type expected now, 0 if not waiting
builtin_interfaces/Time wait_deadline      # zero if no deadline (home unload)
uint32  nav_attempt
bool    operator_action_required
string  message
Order[] orders
```

### 5.2 Why each mechanism

| Choice | Reason | Rejected alternative |
|---|---|---|
| **Services** for submit / cancel / confirm | Each is a short command that needs an immediate *accepted / rejected + reason* reply | Action per order: only the goal's owner can easily cancel it, but in a café the canceller (host) is not the submitter's process; topics give no rejection feedback |
| **Topic** for status, QoS *reliable + transient_local, depth 1* | Many readers (viz, kitchen display, runner); a late subscriber immediately gets the latest state; published only on change, so no periodic traffic; the wait deadline is a timestamp, so a countdown needs no extra messages | Periodic publishing: wasteful and still loses the last state for late joiners |
| **Action client** for Nav2 | Long-running, cancellable, with feedback; this is exactly what actions are for | `nav2_simple_commander.BasicNavigator`: its API polls (`isTaskComplete()` in a loop), which blocks the executor |
| **Parameters** from YAML | Introspectable (`ros2 param get`), launch-file friendly; a new table is a YAML edit | Hard-coded dicts |

### 5.3 Confirmation correlation (stale-event protection)

At any time there is **at most one open wait window**: `(batch_id, type, location,
expected order_ids)`. A confirmation is accepted only if **every** field matches;
otherwise it is rejected with a code, logged, and **changes nothing**.

| Situation | Reply |
|---|---|
| Kitchen confirms after the kitchen timeout (robot already driving home) | `NOT_WAITING` |
| A late T1 confirmation while the robot waits at T2 | `WRONG_LOCATION` |
| Confirmation carrying a previous batch's id | `STALE_BATCH` |
| An order confirmed twice (partial confirmation at a table) | `DUPLICATE` |
| `TABLE_RECEIVED` while the robot waits at the kitchen | `WRONG_TYPE` |
| Order id not expected at this stop | `UNKNOWN_ORDER` |

A table window stays open until **all** its expected orders are confirmed or the
timeout fires; unconfirmed ones then fail with `TABLE_TIMEOUT`.

---

## 6. Order and cargo model

### 6.1 Two fields, two meanings

| Field | Meaning | Values |
|---|---|---|
| `status` | Business lifecycle, as the café sees it | `PENDING → ASSIGNED → IN_DELIVERY → DELIVERED`, or `CANCELLED` / `FAILED(reason)` |
| `food` | Physical location of that order's food | `NOT_LOADED`, `ON_BOARD`, `HANDED_OVER`, `RETURNED_TO_KITCHEN`, `UNLOADED_AT_HOME` |

**Cargo is derived, never stored:** `cargo = [o for o in orders if o.food == ON_BOARD]`.
With one source of truth there is nothing to get out of sync.

> **Why.** "Cancelled" is a decision; it cannot make food disappear from the tray.
> Mixing the two in one enum is how robots end up driving home with food that the
> software believes was delivered.

### 6.2 Who may change what

| Event | Kind | `status` change | `food` change |
|---|---|---|---|
| Batch formed / order joins | business | PENDING → ASSIGNED | — |
| `KITCHEN_LOADED` (listed orders) | **physical** | ASSIGNED → IN_DELIVERY | NOT_LOADED → ON_BOARD |
| `KITCHEN_LOADED` (unlisted orders) | business | ASSIGNED → PENDING | — |
| `TABLE_RECEIVED` | **physical** | IN_DELIVERY → DELIVERED | ON_BOARD → HANDED_OVER |
| Arrival at kitchen on a RETURN stop | **physical** | — | ON_BOARD → RETURNED_TO_KITCHEN (all on-board food) |
| `HOME_UNLOADED` (or arrival with `auto_unload_at_home`) | **physical** | — | ON_BOARD → UNLOADED_AT_HOME |
| Kitchen timeout / kitchen nav failure | business | ASSIGNED → FAILED | **none** |
| Table timeout / table nav failure | business | IN_DELIVERY → FAILED | **none** |
| Cancel | business | PENDING / ASSIGNED / IN_DELIVERY → CANCELLED | **none** |

### 6.3 Cancellation before vs after pickup

| When | Result | Consequence |
|---|---|---|
| Before pickup (`PENDING` / `ASSIGNED`) | `CANCELLED`, food `NOT_LOADED` | The kitchen sees it on `/butler/status` and does not load it; nothing to bring back. If it was the batch's last active order, the robot goes home (S4a) |
| After pickup (`IN_DELIVERY`) | `CANCELLED`, food stays `ON_BOARD` | The table is no longer a destination; the food is returned according to the batch's return policy (S4b, S7) |
| Already `DELIVERED` / `CANCELLED` / `FAILED` | Rejected `ALREADY_FINISHED` | Finished statuses never change |

### 6.4 Allowed (status, food) combinations

| status | allowed food |
|---|---|
| PENDING, ASSIGNED | NOT_LOADED |
| IN_DELIVERY | ON_BOARD |
| DELIVERED | HANDED_OVER |
| CANCELLED, FAILED | NOT_LOADED, ON_BOARD, RETURNED_TO_KITCHEN, UNLOADED_AT_HOME |

### 6.5 Why the two fields answer different questions

| | Business status | Physical food state |
|---|---|---|
| Question it answers | *Did the café fulfil this order?* | *Where is the food right now?* |
| Final values | `DELIVERED`, `CANCELLED`, `FAILED` | `HANDED_OVER`, `RETURNED_TO_KITCHEN`, `UNLOADED_AT_HOME` |
| Changed by | Decisions and outcomes: confirmations, cancel requests, timeouts, navigation failures | Only physical events: loading at the kitchen, hand-over at a table, unloading at the kitchen or at home (§6.2) |
| Who relies on it | Host, customer, reporting | Kitchen, operator, the robot's own routing (cargo = `ON_BOARD`) |

The two fields finish at **different moments**. The status becomes final when the
outcome is known, for example when the table's confirmation window times out. The
food is still on the tray at that point, so its state is `ON_BOARD`. It reaches its
own final value later, when the food is physically taken off the robot.

**Example (S3b, `VIA_KITCHEN`):**

| Moment | status | food |
|---|---|---|
| Kitchen confirms loading | `IN_DELIVERY` | `ON_BOARD` |
| Table confirmation times out | `FAILED (TABLE_TIMEOUT)` | `ON_BOARD` |
| Robot arrives at the kitchen | `FAILED (TABLE_TIMEOUT)` | `RETURNED_TO_KITCHEN` |

With `DIRECT_HOME` (S2), the last row instead happens at home after the operator's
`HOME_UNLOADED` confirmation, and the food becomes `UNLOADED_AT_HOME`.

**Why `FAILED` does not change to something else when the food is returned.**
Returning or unloading food does not deliver the order: the customer still did not
get their meal. The status records that business outcome, together with its reason
(`KITCHEN_TIMEOUT`, `TABLE_TIMEOUT`, `NAV_FAILED`), and finished statuses never change
(invariant 3). The food state records something else: that the tray no longer holds
that food. `CANCELLED` works the same way. Cancelling is a decision and cannot remove
food from the tray, so a cancellation after pickup leaves the food `ON_BOARD` until
it is returned or unloaded.

**What would go wrong with a single field.** Food that was cancelled or failed but
is still on board would have nowhere to be recorded. The robot could then start a
new batch, or report itself idle, with food still on its tray. Invariant 6 prevents
this: a batch closes only when no order is `ON_BOARD`. The kitchen and the operator
would also lose the information they need: the order failed, *and* its food is now
at the kitchen or at home.

Only some combinations are valid (§6.4). `DELIVERED` always means `HANDED_OVER`, and
`HANDED_OVER` never appears with `FAILED` or `CANCELLED`. The `OrderBook` guards
enforce this, and the tests check it after every event.

---

## 7. Robot state machine

Five states. A **stop** is a pair `(location, purpose)` with purpose ∈
{`PICKUP`, `DELIVER`, `RETURN`, `HOME`}, so no state is specific to the kitchen or
to any table.

```mermaid
stateDiagram-v2
    [*] --> IDLE
    IDLE --> BATCHING: order accepted
    BATCHING --> NAVIGATING: window elapsed or tray full (batch formed)
    BATCHING --> IDLE: all orders cancelled
    NAVIGATING --> WAITING: arrived, confirmation required
    NAVIGATING --> NAVIGATING: arrived without wait / re-plan / retry
    WAITING --> NAVIGATING: confirmed or timed out, re-plan
    NAVIGATING --> WAITING: arrived HOME with food on board (operator unload)
    NAVIGATING --> IDLE: arrived HOME, batch closed, nothing pending
    WAITING --> IDLE: unloaded at HOME, batch closed, nothing pending
    NAVIGATING --> NAVIGATING: batch closed at HOME, pending orders form next batch
    NAVIGATING --> ERROR: HOME unreachable after retries
    ERROR --> NAVIGATING: /butler/resume
```

| State | Meaning | Leaves on |
|---|---|---|
| IDLE | At home, no batch | Order accepted |
| BATCHING | Batch window open, collecting orders | Window timer, tray full, all cancelled |
| NAVIGATING(stop) | Exactly one Nav2 goal active | Result, watchdog, re-plan |
| WAITING(stop) | One wait window open | Confirmation, timeout, cancel |
| ERROR | Home unreachable; robot holds position | `/butler/resume` |

> **Why a flat 5-state machine** and not a hierarchical machine or a behaviour tree?
> The variety lives in the *data* (the order book), not in the control flow. Once
> `next_stop()` (§8) decides where to go, the machine only has to drive, wait, or
> stop. Nav2 already uses a behaviour tree at the navigation level; adding py_trees,
> SMACH or YASMIN for a 5-state machine would add a dependency without adding clarity.

---

## 8. The decision rule

### 8.1 Definition and priority

```
next_stop(order_book):
  1. PICKUP   kitchen  if any order is ASSIGNED
  2. DELIVER  <table>  if any order is IN_DELIVERY     -> first such table in FIFO order
  3. RETURN   kitchen  if any ON_BOARD order has policy VIA_KITCHEN
                       and the kitchen return has not failed in this batch
  4. HOME
```

| Order | Reason |
|---|---|
| 1 before 2 | Food cannot be delivered before it is loaded |
| 2 before 3 | Deliver everything possible before bringing leftovers back (S6, S7) |
| 3 before 4 | Food whose policy is `VIA_KITCHEN` never goes home (S3b, S4b, S6, S7) |

`next_stop` reads **only the order book**. It needs no "visited tables" list and no
"pickup done" flag:
* a table stops being a destination as soon as its orders are finished (whatever the
  outcome);
* `ASSIGNED` orders can only exist before pickup, because orders arriving later
  queue as `PENDING`.

### 8.2 When it is called

1. Arrival at a stop that needs no wait (RETURN, HOME without cargo, or a stop whose
   confirmation is not required).
2. A wait window closes (all confirmed, or timeout).
3. A navigation attempt fails for good (after retries, §11).
4. **Any** cancel or newly joined order: the rule is recomputed, and the current goal
   is pre-empted **only if the answer changed**.

Rule 4 is what makes cancellation generic: cancelling the current target changes
the answer (pre-empt; S4a, S4b), while cancelling another table's order does not (no
goal churn; S7 cancelled while driving to T1).

### 8.3 Edge cases, all handled without a scenario branch

| Case | Effect on the book | Next stop |
|---|---|---|
| All orders cancelled before pickup | CANCELLED, NOT_LOADED | HOME |
| Kitchen timeout | FAILED(KITCHEN_TIMEOUT), NOT_LOADED | HOME |
| Partial kitchen load | Loaded → IN_DELIVERY; others → PENDING | Tables, then HOME, then next batch |
| Cancel for a non-target table | CANCELLED (food per pickup) | Unchanged, no pre-emption |
| Final table times out | FAILED(TABLE_TIMEOUT), ON_BOARD | RETURN (VIA_KITCHEN) or HOME (DIRECT_HOME) |
| Nav failure at a table | FAILED(NAV_FAILED), ON_BOARD | Next table, then as above |
| Nav failure towards kitchen pickup | FAILED(NAV_FAILED), NOT_LOADED | HOME |
| Order joins before pickup | ASSIGNED | Still kitchen, no pre-emption |
| Two orders at a table, one confirmed | Other → FAILED(TABLE_TIMEOUT), ON_BOARD | As "final table times out" |
| Confirmation not required | Arrival synthesises the event | Same path as with confirmation |

**The only explicit guards are failure handling, not scenarios:**
* the kitchen RETURN stop is unreachable → set `kitchen_return_failed` for the batch →
  rule 3 is skipped → the robot goes home and the operator unloads (§10);
* HOME is unreachable after retries → `ERROR` until `/butler/resume`.

---

## 9. Return policy (S2 vs S3b)

The assessment specifies **two different routes after a table timeout**. Both are
preserved by making the return route a **policy of the mission**, chosen when the
orders are submitted:

| Policy | Undelivered food on board | Reproduces |
|---|---|---|
| `VIA_KITCHEN` | table → **kitchen** (food returned) → home | S3b, and S4b / S6 / S7 |
| `DIRECT_HOME` | table → **home** (food unloaded by operator, §10) | S2 |

* `SubmitOrders.return_policy` selects it per request; `POLICY_DEFAULT` takes the
  parameter `default_return_policy` (default `via_kitchen`).
* The resolved policy is **stored on each order**, so it can never change during a
  mission (a parameter change affects only later requests).
* **Per order:** rule 3 fires if *any* on-board order is `VIA_KITCHEN`, but at the
  kitchen **only `VIA_KITCHEN` food** is unloaded. `DIRECT_HOME` food stays
  `ON_BOARD`, the robot then goes home and the operator unloads it (§10). A batch
  made only of `DIRECT_HOME` orders goes straight home. (Corrected at M1 review.)
* The policy governs *all* undelivered food (timeouts, cancellations, navigation
  failures), so there is one concept rather than one switch per failure type. Each
  scenario's test states the policy it runs with.
* **Kitchen timeout is unaffected:** no food was loaded, so the route is K → H under
  either policy.

> **Why per request rather than a global parameter.** A global switch would force one
> of S2 or S3b to be wrong for the whole run. Per request, both coexist in one running
> system and both are verified by tests.

---

## 10. Undelivered food at home

When the robot reaches home with food on board (`DIRECT_HOME` policy, or the kitchen
return failed), that food is **neither delivered nor returned to the kitchen**:

1. On arrival, food stays `ON_BOARD`. The robot enters `WAITING(home, UNLOAD)` and
   publishes `operator_action_required = true` with a message listing the orders.
2. An operator removes the food and calls `/butler/confirm` with
   `type = HOME_UNLOADED`, `location = "home"`. The food becomes `UNLOADED_AT_HOME`.
3. Only then does the batch close. There is **no timeout**: food must never be left on
   a robot that starts a new batch. New orders are still accepted as `PENDING`
   meanwhile.
4. Parameter `auto_unload_at_home` (default `false`) marks the food unloaded on
   arrival, for unattended demos. This is a documented assumption that home has staff.

**Assumption, documented:** home is a staffed station where an operator (host or
cleaner) disposes of or re-routes food that could not be delivered.

---

## 11. Navigation interface and watchdog

### 11.1 Goal lifecycle

Every navigation attempt gets a **sequence number** `seq` from a counter that only
increases and is never reset, not even between batches.

```
send(stop):   seq += 1; active_seq = seq; deadline = now + nav_goal_timeout_sec
              send_goal_async(goal)  → on goal response:  handle(seq, accepted?)
                                     → on result:         handle(seq, status)
              re-arm the watchdog timer
```

| Callback | Check | If stale |
|---|---|---|
| Goal response | `seq == active_seq` | Goal accepted late for an abandoned attempt → **cancel that orphan goal immediately** |
| Feedback | `seq == active_seq` | Ignore |
| Result | `seq == active_seq` | Ignore (debug log) |
| Watchdog | `seq == active_seq` **and** `now ≥ deadline` | Ignore |

The comparison is done in the **core**, which receives `NavResult(seq, outcome)` and
`NavTimeout(seq)` as events. Stale-result behaviour is therefore covered by plain
pytest. The shell only tags callbacks with their `seq` (via `functools.partial`) and
cancels orphan goal handles.

> **Why a sequence number and not the goal UUID?** The UUID is known only after Nav2
> accepts the goal, but a result can be in flight before our bookkeeping is updated.
> `seq` exists before the goal is even sent, and because it only increases, a reply
> from an older mission can **never** match a newer one.

### 11.2 Watchdog and retries

| Parameter | Default | Meaning |
|---|---|---|
| `nav_goal_timeout_sec` | 120.0 | Maximum time per attempt; `0` disables the watchdog |
| `nav_max_retries` | 1 | Extra attempts per stop after the first one fails |

On **watchdog expiry**:
1. invalidate the attempt first (`active_seq = None`), so any reply arriving
   afterwards is stale by construction;
2. request cancellation of that goal handle (fire and forget);
3. count a failure → retry the same stop with a **new** `seq`, or, when retries are
   exhausted, apply the stop's failure effect (§8.3) and re-plan.

Failures that count: `ABORTED`, goal `REJECTED`, watchdog timeout, and `CANCELED`
**while the attempt is still current** (someone else cancelled our goal, e.g. from
RViz). A `CANCELED` for an attempt *we* abandoned is stale and ignored.

**Pre-emption** (a re-plan picked a different stop): same as steps 1–2, then send the
new goal immediately. We do not wait for the cancel acknowledgement; Nav2's
`bt_navigator` pre-empts the old goal anyway, and waiting would add latency and a
state for no benefit.

**Timer reuse:** the watchdog is one timer object created once and re-armed per
attempt (re-created only if the timeout parameter changes). The deadline check
protects against a timer callback that was already queued when it was re-armed.
The same *token + deadline* pattern is used for confirmation timeouts and the batch
window.

Nav2 has its own recovery behaviours (spin, back-up, clear costmaps). The watchdog
is a **backstop** for goals that never finish, not a replacement for those recoveries.

---

## 12. Concurrency model

* `rclpy` **SingleThreadedExecutor**: callbacks run one at a time, so the core never
  sees two events at once and needs no locks.
* This is safe because **no callback blocks**: action calls use `send_goal_async` with
  done-callbacks, waits are timers, there is no `time.sleep()` and no
  `spin_until_future_complete` inside callbacks.
* Callback groups / `MultiThreadedExecutor` are unnecessary: they solve the problem of
  blocking callbacks, which this design does not have.
* All timers use the node clock; with `use_sim_time:=true` timeouts follow simulation
  time, so behaviour stays the same if Gazebo runs slower than real time.

> **Interview line:** "I serialise events on purpose. Correctness comes from
> processing one event at a time; responsiveness comes from never blocking."

---

## 13. Batch processing

| Parameter | Default | Meaning |
|---|---|---|
| `batch_window_sec` | 3.0 | Time after the first order to collect more; `0` = leave immediately |
| `tray_capacity` | 3 | Maximum orders per batch; `0` = unlimited |

1. In `IDLE`, the first accepted order opens the window (`BATCHING`). The batch forms
   when the window ends **or** the tray is full, taking `PENDING` orders FIFO.
2. One `SubmitOrders` call with several tables is accepted atomically (all or none),
   so those orders land in the same batch (capacity permitting).
3. Orders arriving while a batch is active:
   * **before pickup** (driving to or waiting at the kitchen) with tray space → join
     the batch as `ASSIGNED`;
   * **after pickup** → remain `PENDING` for the next batch.
4. When the batch closes at home: if `PENDING` orders exist, the next batch forms at
   once (they have already waited); otherwise `IDLE`.
5. Two orders for the same table form one stop; one `TABLE_RECEIVED` with empty
   `order_ids` confirms both.

Future improvement (not built, because the spec says "return home"): start the next
batch directly from the kitchen when the robot is already there.

---

## 14. Configuration (planned `butler_robot/config/butler.yaml`)

| Parameter | Type | Default |
|---|---|---|
| `frame_id` | string | `map` |
| `tables` | string[] | `[table1, table2, table3]` |
| `locations.home`, `locations.kitchen`, `locations.<table>` | double[3] (x, y, yaw) | from the café map (M4) |
| `require_kitchen_confirmation` | bool | `true` |
| `require_table_confirmation` | bool | `true` |
| `kitchen_timeout_sec` | double | 30.0 |
| `table_timeout_sec` | double | 30.0 |
| `default_return_policy` | string | `via_kitchen` |
| `auto_unload_at_home` | bool | `false` |
| `batch_window_sec` | double | 3.0 |
| `tray_capacity` | int | 3 |
| `nav_goal_timeout_sec` | double | 120.0 |
| `nav_max_retries` | int | 1 |
| `nav_action_name` | string | `navigate_to_pose` |

Location poses are **service poses**: free-space spots beside each table, facing it,
not the table centre. Nav2 succeeds within its goal tolerance (about 0.25 m), so a
goal inside furniture would never succeed.

Adding `table4` = add it to `tables` and give `locations.table4`. No code changes
(verified by test `GEN`).

---

## 15. Invariants

Asserted after **every** event in core tests and on **every** status message in
integration tests.

1. `(status, food)` is one of the combinations allowed in §6.4.
2. `food` only moves forward, and only through the physical events of §6.2.
3. `DELIVERED`, `CANCELLED`, `FAILED` never change.
4. `ASSIGNED` and `IN_DELIVERY` never exist at the same time.
5. At most one navigation goal and one wait window are current; replies with a
   non-current token are ignored.
6. A batch closes only at home, with all its orders finished and **no food on board**.
7. Every accepted order finishes in finite time: every wait has a timeout (except home
   unload, which needs an operator by design) and every navigation attempt ends by
   result or watchdog.
8. The robot never targets a table without an `IN_DELIVERY` order; on-board food never
   exceeds `tray_capacity`.

---

## 16. Test strategy

### 16.1 Three levels, one scenario file

The seven scenarios and the edge cases live once, as data, in `scenarios.yaml`. Each
entry gives the configuration, the submitted orders (with policy), *reactions* ("when
waiting at table2 → confirm", "when navigating to table2 → cancel its order") and the
expected route plus the final status and food of every order. All three levels run
the same entries.

| Level | What runs | Where | Speed |
|---|---|---|---|
| **CORE** | `Mission` with simulated time and a simulated navigator | Claude's sandbox and your machine | Milliseconds |
| **INT** | Real `butler_manager` + `fake_nav2` + `scenario_runner` (launch_testing) | Your machine | About 1 minute total |
| **SIM** | Gazebo Fortress + Nav2 + `scenario_runner` | Your machine | Minutes; rosbags and recordings as evidence |

### 16.2 `fake_nav2` capabilities

* succeeds after a travel time of distance / speed and publishes feedback;
* **aborts** or **rejects** goals to chosen locations, N times (exercises retries);
* **hangs** (never finishes), which exercises the watchdog;
* **holds** a goal until the test releases it, so a cancel lands mid-navigation
  deterministically (S4);
* **delays** goal acceptance or the result after cancellation (stale-reply tests);
* honours cancel requests; logs every goal (pose mapped to a location name) and
  every cancel.

### 16.3 Assertions in every INT test

1. The visited route equals the expected route.
2. A goal cancel was actually sent where the scenario requires pre-emption.
3. The final `status` and `food` of every order.
4. The robot ends `IDLE` at home.
5. Invariants (§15) hold on every status message.

### 16.4 Test list

| ID | Covers |
|---|---|
| S1 | No confirmations, auto-confirm path |
| S2K / S2T | Kitchen timeout → H; table timeout with `DIRECT_HOME` → H + operator unload |
| S3A / S3B | Kitchen timeout → H; table timeout with `VIA_KITCHEN` → K → H |
| S4A / S4B | Cancel during kitchen / table navigation (with goal pre-emption) |
| S5 / S6 / S7 | Multi-order: all confirmed / T1 timeout / T2 cancelled |
| E1 / E2 | Nav abort at a table / towards kitchen pickup |
| E3 | Goal rejected → retry |
| E4–E7 | Late, wrong-location, stale-batch, duplicate confirmations |
| E8 | S7 variant: cancelled before pickup → no kitchen return |
| E9 | Partial kitchen load → re-queue |
| E10 | Orders join before pickup / queue after pickup |
| E11 | Invalid / empty requests; cancelling a finished order |
| E12 | Tray capacity |
| E13 | Kitchen return unreachable → home + operator unload; home unreachable → ERROR → resume |
| E14 | Watchdog expiry → cancel + retry with new `seq` |
| E15 | Result of a timed-out / pre-empted goal arrives late → ignored |
| E16 | Goal accepted after it was abandoned → orphan goal cancelled |
| E17 | Goal cancelled externally → treated as failure |
| E18 | Mixed policies in one batch → kitchen, all food returned |
| E19 | `auto_unload_at_home` |
| GEN | Add `table4` in YAML only, re-run S5 |

---

## 17. Simulation

### 17.1 Gazebo decision (verified 2026-12-12)

| Option | Status | Impact on the existing machine | Verdict |
|---|---|---|---|
| Gazebo Classic 11 + `turtlebot3_gazebo` | End-of-life since January 2025 | None (installed) | Fallback only |
| **Gazebo Sim Fortress + ros_gz** | Officially paired with Humble; LTS, EOL May 2027 | Fortress 6.17 already installed; at most `ros-humble-ros-gz-sim` + `ros-humble-ros-gz-bridge`, only after a dry run shows zero removals | **Chosen** |
| Gazebo Harmonic on Humble | LTS to May 2029, but a non-default pairing (binaries from the Gazebo repository) | Newer Gazebo versions uninstall Gazebo Classic, which would break existing Classic-based workspaces | Rejected |
| TurtleBot4 simulator (Fortress) | Supported | Large install, heavy simulation | Fallback B |

### 17.2 Robot and world

* On Humble the TurtleBot3 Gazebo package targets Gazebo Classic; the new-Gazebo TB3
  packages exist only for Jazzy and newer. `butler_sim` therefore contains a minimal
  **TurtleBot3 Waffle model for Fortress**, following Gazebo's official TB3 migration
  tutorial: meshes from the installed `turtlebot3_description`, Fortress systems
  (DiffDrive, lidar sensor, IMU, JointStatePublisher), and one `ros_gz_bridge` YAML
  for `/clock`, `/cmd_vel`, `/odom`, `/tf`, `/scan`, `/imu`, `/joint_states`.
* Café world in SDF from primitive shapes (no model downloads): walls, kitchen
  counter, three tables with chairs, home dock, coloured floor markers per location,
  aisles of at least 0.8 m.
* Map built once with slam_toolbox and committed; AMCL `set_initial_pose: true` for
  reproducible start-up; Nav2 parameters adapted from the TB3 Waffle defaults.
* Fortress still uses `ign` commands and `ignition.msgs` types; moving to
  Harmonic/Jazzy later is mostly renaming.

### 17.3 Workspace safety rules

1. A **new, dedicated** workspace `~/goat_butler_ws`. `~/goat_ws` and every other
   workspace are read but never modified.
2. No package is installed or removed until the M0 audit and the apt dry run have been
   reviewed; any install must show **zero `Remv` lines**.
3. No edits to `~/.bashrc`. `tools/setup_env.sh` sources only Humble and this workspace
   and warns if other overlays are already sourced.
4. `colcon build` runs only inside `~/goat_butler_ws`.
5. Nothing is pushed to GitHub by Claude: changes are delivered locally for review.

---

## 18. Milestones

| M | Deliverable | Verified where |
|---|---|---|
| **M0** | Read-only audit, apt dry run, repository skeleton, this document, development log, traceability matrix | Sandbox (scripts); your machine (audit) |
| M1 | `OrderBook` + `Mission` (pure core) + CORE tests for S1–S7 and edge cases | Your machine (pytest, no ROS) |
| M2 | `butler_interfaces` (msg/srv) + `butler_robot` package metadata + Apache-2.0 licence | Your machine |
| M3 | `butler_manager` + `NavClient` + `fake_nav2` + INT tests | Your machine |
| M4 | Café world, Waffle model, bridge, map, Nav2 bring-up; manual goal to each location | Your machine |
| M5 | SIM runs of S1–S7 via `scenario_runner`; rosbags and recordings | Your machine |
| M6 | `butler_viz`, README, final traceability matrix, interview notes | Both |

Every milestone ends with: build → tests → DEVELOPMENT_LOG entry → local commit →
your review → you push and tag (`m0` … `m6`).

---

## 19. Risks

| Risk | Mitigation |
|---|---|
| Fortress lidar rendering on a hybrid / unusual GPU | GPU checked in the M0 audit; fall back to the `ogre` render engine, then to Classic (mission code unaffected) |
| Fortress TB3 model mistakes (frames, plugins) | Follow the official migration tutorial; check TF tree and `/scan` before Nav2 (M4) |
| Café aisles too tight for costmap inflation | ≥ 0.8 m aisles; tune inflation radius; service poses in free space |
| Timing-dependent tests | Simulated time in CORE; `hold` / `hang` controls in `fake_nav2` |
| Claude's sandbox has no ROS | Only CORE tests run there; every ROS-level result is reported as verified on your machine or not verified |

---

## 20. References

* Gazebo release list and EOL dates: <https://gazebosim.org/docs/all/releases>
* ros_gz ROS–Gazebo version pairing table: <https://github.com/gazebosim/ros_gz>
* Migrating ROS 2 packages from Gazebo Classic (TurtleBot3 example, Fortress + Humble):
  <https://gazebosim.org/docs/all/migrating_gazebo_classic_ros2_packages/>
* Gazebo Classic 11 end-of-life announcement:
  <https://discourse.openrobotics.org/t/gazebo-classic-11-has-reached-end-of-life/48458>
* Nav2 getting started (TB3 packages per distribution): <https://docs.nav2.org/getting_started/>
* `nav2_msgs/action/NavigateToPose` (Humble): verified on the target machine with
  `ros2 interface show`; the result is `std_msgs/Empty`, so outcome comes from the
  goal status.

---

## 21. M3 implementation notes (as built)

Recorded so that every difference from the plan above is visible; none changes the
architecture or the interfaces.

| Topic | As built | Reason |
|---|---|---|
| INT test harness | One process, `SingleThreadedExecutor`, real `ButlerNode` + `FakeNav2` + an actor node, private `ROS_DOMAIN_ID`; talks only through the services, the topic and the action. Not `launch_testing` | Deterministic, ~45 s for all INT tests, and the manager's core can be invariant-checked after every executor step. Real processes were verified separately with `ros2 launch` and the ros2 CLI |
| Scenario data | INT tests reuse the CORE `SCENARIOS` objects (same routes and outcomes). `scenarios.yaml` and `scenario_runner` are deferred to M5, where the Gazebo runs need a standalone actor | One source of truth already exists; no duplicate YAML before it has a second consumer |
| `fake_nav2` | Fixed `travel_time_sec`; scripted `ok` / `abort` / `reject` / `hang`; honours cancels. "Hold" and "delayed acceptance" (§16.2) not built | Hold is replaced by cancelling on the status update; delayed acceptance / late results are covered by CORE tests E15/E16 and by the late CANCELED replies in INT E14 |
| No navigation server | `NavClient` reports a rejection (deferred to the executor) instead of sending a goal that can never complete; if the graph is stale and a goal is lost, the watchdog ends it | Bounded failure either way; the core decides retries |
| Event serialisation | `ButlerNode._dispatch` queues an event that arrives while another event's commands are executing | A synchronous callback once re-entered the core and a stale status was published last (found by INT tests); the queue makes this impossible by construction |
| Timers | One-shot rclpy timers per kind, destroyed and re-created on re-arm | Delays differ per wait type; stale expiries are rejected by the core's token + deadline check |

---

## 22. M4 implementation notes (as built)

Differences from §17.2, recorded so none is silent. The M1 core, M2 interfaces and
M3 shell are unchanged; M4 only adds the `butler_sim` package.

| Topic | As built | Reason |
|---|---|---|
| World, map, poses | One Python layout (`butler_sim/scripts/generate_cafe.py`, stdlib only) generates `worlds/cafe.sdf`, `maps/cafe.{pgm,yaml}` and `config/butler_cafe.yaml`. A test fails if the committed files differ from the generator output | The map is the exact obstacle footprint (5 cm cells), so it cannot drift from the world; no slam_toolbox run is needed and the result is reproducible |
| Robot | `urdf/butler_waffle.urdf`: TurtleBot3 Waffle links, joints and meshes from the installed `turtlebot3_description`; primitive collisions; frictionless sphere casters; Fortress DiffDrive, JointStatePublisher and a 360-ray `gpu_lidar` | Reuses existing assets; minimal Fortress port |
| IMU | Not included | Nothing consumes it: AMCL uses odometry and the scan, DWB uses odometry. Can be added without other changes |
| Nav2 parameters | Copy of Humble `nav2_bringup/params/nav2_params.yaml`; the only change is AMCL `set_initial_pose: true` at home (0, 0, 0) | Upstream defaults already use `base_footprint`, `/scan`, sim time and a 0.22 m robot radius that fits the Waffle; fewer edits = fewer surprises |
| butler_manager in sim | Same node and code; launched with `butler_robot/config/butler.yaml` then `butler_sim/config/butler_cafe.yaml` (real poses, `frame_id: map`, `nav_goal_timeout_sec: 180`) and `use_sim_time: true` | Parameters only, no code change; `fake_nav2` is not started, so exactly one `navigate_to_pose` server exists (Nav2's) |
| Bridge | One `parameter_bridge` node (`cafe_bridge`) configured by `config/bridge.yaml` | One publisher per ROS topic; no duplicate bridges |
| Start-up order | Gazebo, robot_state_publisher, spawn and bridge at t=0; Nav2 at 5 s; manager at 8 s (launch `TimerAction`) | Nav2 needs `/clock` and the robot's TF; the manager tolerates a late server anyway (M3 rejection path) |
| Route verification | `scripts/sim_route_check.py` plays kitchen and customers through the public services and checks route, pose at every stop (TF `map→base_footprint`) and final order states. Opt-in pytest `test_sim_e2e.py` (`BUTLER_SIM_E2E=1`) wraps it | No mission logic outside the manager; normal `colcon test` stays fast and display-free |
| Evidence images | Static overhead camera in the world (1 Hz), bridged to `/overhead_camera` | Screenshots from a headless run |

---

## 23. M5 implementation notes (as built)

The M1 core, M2 interfaces, M3 shell and M4 simulation are unchanged; M5 adds
scenario data, a runner and tests to `butler_sim`.

| Topic | As built | Reason |
|---|---|---|
| Location | `butler_sim/scenarios/scenarios.yaml` and `butler_sim/scripts/scenario_runner.py` (planned: `butler_robot/scenarios`, `butler_robot` module) | The runner needs the simulation (TF, Nav2 goal statuses, café poses) and is a test actor, not robot code; keeping it in `butler_sim` leaves the approved `butler_robot` package untouched |
| Single source of truth | CORE keeps its `SCENARIOS` objects (approved M1 tests untouched). `test_scenarios_data.py` cross-checks every YAML entry with a CORE counterpart (orders, confirmations, cancellations, config, route, goals, pre-emptions, final states). Sim-only entries are marked `sim_only` | Expectations cannot drift, without rewriting approved tests |
| Runner model | Simulation up once (`cafe_sim.launch.py manager:=false`); one fresh `butler_manager` process per scenario with the scenario's parameter overrides (temporary params file over `butler.yaml` + `butler_cafe.yaml`, sim time) | Configuration (S1 auto-confirm, unreachable pose) is read at start-up; a fresh manager gives each scenario a clean order book |
| Actor | Generic: `confirm_at` (confirm when waiting there) and one-shot `actions` triggered by `(robot_state, stop_location)` with an optional sim-time delay: cancel, or confirm with overridden location / batch / type and an expected reply code | No per-scenario code; reacts only to `/butler/status` like a real kitchen, customer or operator |
| Observation | Goals: `(stop_location, nav_attempt)` transitions in `/butler/status`; results: `navigate_to_pose/_action/status`; arrivals: TF `map→base_footprint` when a goal SUCCEEDED, matched to the nearest configured pose within 0.35 m / 0.4 rad | Arrivals are measured physically, independently of the manager's own belief |
| Pre-emption | A pre-empted goal may end CANCELED or ABORTED; the runner also requires the manager's "pre-empting" log line | Nav2 Humble's `bt_navigator` aborts the running goal when the next goal reaches it before the cancel ("goal preemption"); the manager ignores that reply as stale (seq token) |
| Navigation failure | `NAV-FAIL`: table2 configured off the map; Nav2's planner fails, BT recoveries run, goal ABORTED, manager retries once, then fails the order (`NAV_FAILED`) and returns its food to the kitchen | Exercises real Nav2 failure + the manager's retry and recovery (design §11) without fault injection |
| Not in SIM | Watchdog expiry (E14), late/orphan goals (E15–E17), goal rejection (E3), HOME unreachable → ERROR → resume (E13): covered by CORE and INT (`fake_nav2` can script them deterministically; real Nav2 cannot) | Deterministic tests where determinism is needed |
| Timeouts in SIM | `kitchen_timeout_sec` / `table_timeout_sec` 15 s sim time (defaults in YAML) | Keeps a full run near 20 min; behaviour identical to 30 s |
| Evidence | Per-scenario JSON report (checks, goals, results, arrival poses), manager logs, overhead PNG at each scenario end | Reviewable artefacts; rosbags not recorded (not needed for pass/fail) |
