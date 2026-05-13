# SEM-ROBOT — Full Session Summary

**Assignment:** EE650 Cognitive and Autonomous Robotics — Smart Energy Management Robot  
**Platform:** TurtleBot3 (burger) · ROS 2 Humble · Gazebo · Nav2 · PlanSys2 · py_trees

---

## Table of Contents

1. [System Architecture](#1-system-architecture)
2. [File Overview](#2-file-overview)
3. [How to Run — Single Command](#3-how-to-run--single-command)
4. [Detailed File Explanations](#4-detailed-file-explanations)
   - [run.sh](#41-runsh)
   - [launch/simulation.launch.py](#42-launchsimulationlaunchpy)
   - [pddl/domain.pddl](#43-pddldomainpddl)
   - [src/prb.py](#44-srcprbpy)
   - [src/energy_manager.py](#45-srcenergy_managerpy)
   - [src/bt_navigate.py](#46-srcbt_navigatepy)
   - [src/bt_inspect.py](#47-srcbt_inspectpy)
   - [src/bt_act.py](#48-srcbt_actpy)
   - [src/occupancy_simulator.py](#49-srcoccupancy_simulatorpy)
   - [config/waypoints.yaml](#410-configwaypointsyaml)
   - [config/nav2_params.yaml](#411-confignav2_paramsyaml)
   - [config/sem_robot.rviz](#412-configsem_robotrviz)
5. [Data Flow — End to End](#5-data-flow--end-to-end)
6. [Terminal Output Explained](#6-terminal-output-explained)
7. [PDDL Planning — How Priority Ordering Works](#7-pddl-planning--how-priority-ordering-works)
8. [Behaviour Tree — How Each Visit Works](#8-behaviour-tree--how-each-visit-works)
9. [Bugs Fixed in Existing Code](#9-bugs-fixed-in-existing-code)
10. [What Is Still Needed Before Submission](#10-what-is-still-needed-before-submission)

---

## 1. System Architecture

```
┌─────────────────────────────────────────────────────────────────┐
│  run.sh  (bash entry-point: sources ROS, builds, launches)      │
└───────────────────────────┬─────────────────────────────────────┘
                            │  ros2 launch SEM_ROBOT simulation.launch.py
                            ▼
        ┌───────────────────────────────────────────┐
        │         simulation.launch.py              │
        │  t=0   Gazebo (TurtleBot3 house world)    │
        │  t=0   Nav2   (AMCL + DWB + costmaps)    │
        │  t=0   RViz2  (map, laser, path, robot)   │
        │  t=5   PlanSys2 (PDDL domain loaded)      │
        │  t=5   occupancy_simulator                │
        │  t=15  energy_manager                     │
        └───────────────────────────────────────────┘

Runtime data flow:
                                ┌──────────────────────┐
  occupancy_simulator ──────────► /occupancy/<wp> (Bool)│
        │                       │ /energy_cost (Float32)│
        │                       └──────────┬───────────┘
        │                                  │
  ┌─────▼─────────────────────────────────▼────────────┐
  │              energy_manager                        │
  │  1. problem.setup() → PlanSys2 problem expert      │
  │  2. /planner/get_plan → ordered action list        │
  │  3. for each waypoint:                             │
  │       set blackboard → tick BT until done          │
  │       mirror PDDL effects back                     │
  │  4. print coloured sweep dashboard                 │
  └────────────────────────┬───────────────────────────┘
                           │  tick BT
          ┌────────────────▼─────────────────────────┐
          │     BehaviourTree  (py_trees)             │
          │  Sequence(memory=True)                    │
          │  ├── Navigate  → Nav2 NavigateToPose      │
          │  ├── Inspect   → read occupancy + lights  │
          │  └── Act       → Selector (4 light cases) │
          └──────────────────────────────────────────┘
                           │
          ┌────────────────▼──────────┐
          │   Nav2 action server      │
          │   /navigate_to_pose       │
          │   AMCL + DWB + costmap    │
          └───────────────────────────┘
```

**Key design decision:** PlanSys2's Python `ActionExecutorClient` has a broken lifecycle in ROS 2 Humble (missing `on_activate` callback support). The professor explicitly noted that full marks can be achieved by having PlanSys2 generate a valid plan *without* executor binding. Therefore `energy_manager.py` calls the planner service directly and drives the BT itself, bypassing `ActionExecutorClient` entirely.

---

## 2. File Overview

| File | Role |
|---|---|
| `run.sh` | Single bash entry-point. Sources ROS, builds, launches. |
| `launch/simulation.launch.py` | ROS 2 launch: Gazebo + Nav2 + RViz2 + PlanSys2 + our nodes |
| `pddl/domain.pddl` | PDDL domain: types, predicates, 3 priority-enforcing actions |
| `src/prb.py` | Builds the PlanSys2 problem (instances, predicates, goal) randomly |
| `src/energy_manager.py` | Top-level controller: plans, drives BT, prints dashboard |
| `src/bt_navigate.py` | BT Navigate leg: async Nav2 `NavigateToPose` action client |
| `src/bt_inspect.py` | BT Inspect leg: reads occupancy cache + light state |
| `src/bt_act.py` | BT Act leg: Selector deciding light ON/OFF per room |
| `src/occupancy_simulator.py` | Simulates room occupancy changes + energy cost tracking |
| `config/waypoints.yaml` | 6 waypoint coordinates + doorway connections |
| `config/nav2_params.yaml` | Full Nav2 stack params (AMCL, DWB, costmaps, planner) |
| `config/sem_robot.rviz` | RViz2 config: map, costmaps, laser, robot, path, AMCL particles |
| `Maps/house_explored.yaml` | Pre-built AMCL occupancy map of the house |
| `Maps/house_explored.pgm` | Pixel-map image used by Nav2 map_server |

---

## 3. How to Run — Single Command

```bash
bash run.sh
```

That is the only command needed. It:
1. Sources `/opt/ros/humble/setup.bash`
2. Sets `TURTLEBOT3_MODEL=burger`, Gazebo GPU flags, logging thresholds
3. Runs `colcon build --symlink-install --packages-select SEM_ROBOT`
4. Sources `install/setup.bash`
5. Checks all required ROS 2 packages exist
6. Executes `ros2 launch SEM_ROBOT simulation.launch.py`

To skip the build step on subsequent runs:
```bash
bash run.sh --no-build
```

---

## 4. Detailed File Explanations

### 4.1 `run.sh`

The bash script is the single entry-point. It handles everything a user would otherwise need to remember.

**Shell safety flags:** uses `set -u` (fail on undefined variable) and `set -o pipefail`, but deliberately **not** `set -e`. ROS `setup.bash` scripts and `colcon` both return non-zero from harmless internal probes; `set -e` would abort the script before any real work. Each critical step's exit code is checked explicitly instead.

**Step-by-step logic:**

1. **ROS sourcing:** checks `/opt/ros/humble/setup.bash` exists, sources it with `|| true` (tolerant of non-zero), then immediately verifies with `command -v ros2` — fails fast with a clear message if the command isn't on `PATH` after sourcing.

2. **Environment vars:**
   - `TURTLEBOT3_MODEL=burger` — tells `turtlebot3_gazebo` which URDF to load.
   - `GAZEBO_MODEL_PATH` — appended safely: checks if already set to avoid a leading colon (which would make Gazebo search `cwd` for models).
   - `LIBGL_ALWAYS_SOFTWARE` / `SVGA_VGPU10=0` — GPU flags that improve stability inside WSL2; no-op on native Linux.
   - `RCUTILS_LOGGING_SEVERITY_THRESHOLD=WARN` — suppresses Nav2/Gazebo INFO spam so our coloured dashboard stays readable.
   - `RMW_IMPLEMENTATION=rmw_fastrtps_cpp` — pins the DDS middleware for stability.

3. **Workspace layout auto-detection:** `colcon build` requires `<ws>/src/<pkg>/package.xml` but this repo has `package.xml` at the root. The script detects three layouts and adapts:
   - **Option A** — script is at workspace root, `src/SEM_ROBOT/` exists → use as-is.
   - **Option B** — script is inside the package, parent directory has a `src/` → symlinks `src/SEM_ROBOT → <repo>` into the parent workspace.
   - **Option C** — fallback: synthesises a `.ros2_ws/` directory next to the repo, symlinks the package into it, and builds from there.

4. **colcon build:** runs directly inside `if ! colcon build ...; then die ...; fi` — no pipe to `grep`, so colcon's real exit code is captured and build failures abort immediately.

5. **Source install overlay:** `${WS_ROOT}/install/setup.bash` — sourced with `|| true` for the same reason as the ROS setup.

6. **Pre-flight checks:** warns (does not abort) if `SEM_ROBOT`, `turtlebot3_gazebo`, `nav2_bringup`, `plansys2_bringup` are missing from `ros2 pkg list`, and checks both possible map file locations.

7. **Launch:** ends with `exec ros2 launch SEM_ROBOT simulation.launch.py use_sim_time:=true` — `exec` replaces the shell process, so `Ctrl+C` kills the launch directly with no orphaned processes.

---

### 4.2 `launch/simulation.launch.py`

Brings up the complete system via `ros2 launch`. Uses `TimerAction` for staged startup:

| Time | What starts | Why delayed |
|---|---|---|
| t=0 s | Gazebo, Nav2, RViz2 | All need to start together; Nav2 waits for Gazebo topics |
| t=5 s | PlanSys2, occupancy_simulator | PlanSys2 needs ROS clock; occ_sim needs the clock too |
| t=15 s | energy_manager | Must wait for `/problem_expert/*` and `/planner/get_plan` services |

**RViz2** is launched with `output='log'` so its stdout goes to a log file rather than polluting the main terminal. The RViz config (`config/sem_robot.rviz`) pre-loads: static map, global/local costmaps, laser scan, robot model, global plan path, local plan path, AMCL pose estimate, AMCL particle cloud.

If the `.rviz` config file is missing at runtime, the launch file falls back silently to Nav2's default RViz config — the system still runs.

---

### 4.3 `pddl/domain.pddl`

Defines the SEM PDDL planning domain.

**Types:**
- `robot` — the TurtleBot3 instance (`turtlebot`)
- `waypoint` — the 6 named room locations

**Predicates:**
```
(robot_at ?bot ?loc)          — current robot position
(visited ?loc)                — whether a room has been visited this sweep
(connected ?from ?to)         — doorway adjacency (bidirectional, asserted both ways)
(critical_energy_active)      — flag: critical priority not yet handled
(critical_energy_at ?loc)     — which room has critical priority
(high_energy_active)          — flag: high priority not yet handled
(high_energy_at ?loc)         — which room has high priority
(occupied ?loc)               — room occupancy (not used by planner, used by BT)
(light_stat ?loc)             — light on/off (not used by planner, used by BT)
```

**Actions — priority enforcement:**

The three actions are structurally identical (navigate from→to, mark visited) but differ in their preconditions:

```
visit_critical:  requires (critical_energy_active) AND (critical_energy_at ?to)
                 effect:  removes (critical_energy_active) and (critical_energy_at)
                 → Only fires for the critical waypoint, and only once.

visit_high:      requires (NOT critical_energy_active) AND (high_energy_active)
                 → Can only fire after visit_critical has cleared the critical flag.

visit_waypoint:  requires (NOT critical_energy_active) AND (NOT high_energy_active)
                 → Can only fire after both priorities are cleared.
                 Also requires (NOT visited ?to) so each room is visited once.
```

This structure means the PDDL planner is *forced* to order the plan as:
`visit_critical(critical_wp)` → `visit_high(high_wp)` → `visit_waypoint(...)` × 4

The robot cannot visit normal rooms before priority rooms — the preconditions make any other ordering an invalid plan.

---

### 4.4 `src/prb.py`

Builds a fresh PlanSys2 problem at the start of each patrol sweep.

**Randomisation:**
```python
start_wp    = random.choice(wp_names)          # robot's initial position
critical_wp, high_wp = random.sample(wp_names, 2)  # two distinct priority rooms
```

**Service calls to PlanSys2 problem expert:**
- `ClearProblem` — wipes previous sweep state
- `AddProblemInstance` — adds `turtlebot (robot)` and each `wp (waypoint)`
- `AddProblemPredicate` — asserts `robot_at`, all `connected` pairs (both directions), `critical_energy_active`, `critical_energy_at`, `high_energy_active`, `high_energy_at`
- `AddProblemGoal` — `(and (visited wp1) (visited wp2) ... (visited wp6))`

**Why the goal only mentions `visited`:** the `visit_critical` and `visit_high` actions are the *only* actions that can visit the critical and high waypoints (their preconditions require the corresponding `_active` flags which are only true for those specific waypoints). So the goal `(and (visited all_wps))` implicitly requires both priorities to be handled, enforcing the ordering.

**PlanSys2 message structure:** `AddProblemPredicate` takes a `plansys2_msgs/Node` message with `node_type=3` (PREDICATE) and a list of parameter nodes (`node_type=5`). The code builds these structurally, falling back gracefully if field names differ between PlanSys2 point releases.

---

### 4.5 `src/energy_manager.py`

The top-level controller. Owns the main patrol loop and the py_trees BehaviourTree.

**Patrol loop:**
```
while rclpy.ok():
    1. problem.setup()          → randomise + load problem into PlanSys2
    2. _get_plan()              → call /planner/get_plan service
    3. _extract_waypoint_order() → parse "(visit_critical bot from wp)" → ["wp", ...]
    4. for wp in order:
           _visit(wp)           → set blackboard + tick BT to SUCCESS/FAILURE
           _mark_visited(wp)    → mirror PDDL effects back into problem expert
    5. _reset_sweep()           → remove (visited wp) for all rooms
    6. sleep(1) and repeat
```

**`_get_plan()`:** calls `/planner/get_plan` (PlanSys2 synchronous service). Returns a list of `PlanItem` objects. Each has an `.action` field like `"(visit_critical turtlebot bottom_left_room top_left_room)"`.

**`_extract_waypoint_order()`:** splits each action string and picks `tokens[3]` (the destination waypoint) for any `visit_*` verb. Returns the ordered visit list, e.g. `['top_left_room', 'center_room', 'bottom_right_room', ...]`.

**`_tick_until_done()`:** ticks the BT at 5 Hz. Between ticks it calls `rclpy.spin_once()` to process ROS callbacks (subscription messages, action results). Returns True on SUCCESS, False on FAILURE or timeout (180 s per waypoint).

**`_mark_visited()`:** after a successful visit, calls `AddProblemPredicate` to add `(visited wp)` and calls `RemoveProblemPredicate` to remove `(critical_energy_active)` / `(high_energy_active)` as appropriate. This keeps the problem expert in sync with reality so the planner's internal state remains consistent.

**Terminal dashboard:** prints a per-row coloured result table as each waypoint is finished, and a full sweep summary at the end showing total waypoints, failures, and cumulative wasted energy (Wh) pulled from the `/energy_cost` topic.

---

### 4.6 `src/bt_navigate.py`

Implements `NavigateToPoseBT`, a single py_trees `Behaviour` leaf.

**Blackboard reads:** `current_waypoint` (string), `current_coords` (tuple `(x, y)`)

**Async state machine inside `update()`:**
```
State 1: _sent=False
  → Wait for navigate_to_pose action server (1 s timeout per tick)
  → Call send_goal_async() with a PoseStamped in the 'map' frame
  → Set _sent=True, return RUNNING

State 2: _goal_handle is None
  → Check if _goal_future.done()
  → Retrieve goal handle; if rejected → FAILURE
  → Call get_result_async(), return RUNNING

State 3: waiting for result
  → Check if _result_future.done()
  → If status == 4 (SUCCEEDED) → SUCCESS
  → Otherwise → FAILURE
```

This non-blocking design means the BT never blocks the ROS event loop. `rclpy.spin_once()` is called by `energy_manager._tick_until_done()` between each tick, which processes the action callbacks.

**`terminate()`:** if the tree is reset mid-navigation (e.g. after a timeout), the in-flight Nav2 goal is cancelled via `cancel_goal_async()` to prevent the robot from continuing to an old target.

---

### 4.7 `src/bt_inspect.py`

Two behaviours run as a `Sequence(memory=True)`.

**`OccupancyCache`** (not a py_trees behaviour — a plain ROS 2 helper class):
- Created once in `energy_manager.__init__()` and passed to the BT.
- Holds one `rclpy.Subscription` per waypoint on `/occupancy/<wp>`.
- Each callback updates `_state[wp]`. Reads via `.get(wp)` are instantaneous — no service call on arrival.
- Why this approach: occupancy changes while the robot is in transit. By the time the robot arrives, the cached value reflects the *current* room state, not stale state from when the robot left the previous room.

**`ReadOccupancy`**: reads `cache.get(current_waypoint)`, writes `occupied` to blackboard.

**`ReadLightState`**: reads `light_states[current_waypoint]` from the blackboard dict (updated by the Act leg on prior visits), writes `light_on`. This lets the Act leg know the light's current state before deciding whether action is needed.

---

### 4.8 `src/bt_act.py`

Implements the `LightManagement` `Selector(memory=False)` with four child `Sequence` nodes.

**Why `Selector(memory=False)`:** each tick must re-evaluate the condition nodes from scratch (they read from the blackboard which may have changed), so memory must be off to prevent a Sequence from skipping its condition check on re-entry.

**Four branches (evaluated in order):**

```
1. Sequence[IsOccupied, IsLightOn]      → NOOP if occupied and light already on
2. Sequence[IsNotOccupied, IsLightOff]  → NOOP if empty and light already off
3. Sequence[IsOccupied, TurnLightOn]    → room is occupied but light is off → turn ON
4. Sequence[IsNotOccupied, TurnLightOff] → room is empty but light is on → turn OFF
```

The `Selector` stops at the first child that returns SUCCESS. Branches 1 and 2 succeed silently (correct state, no action). Branches 3 and 4 perform the corrective action and return SUCCESS. The selector can never FAIL — one of the four cases always applies.

**`_SetLight`** (base class for TurnLightOn/TurnLightOff):
- Mutates `light_states[wp]` on the blackboard (copy → modify → reassign, because py_trees tracks writes by reference replacement, not in-place mutation).
- Publishes to `/light/<wp>` (std_msgs/Bool) so `occupancy_simulator` and any external subscriber know the robot's action.
- Logs `[room_name] turning light ON/OFF` to the terminal.

---

### 4.9 `src/occupancy_simulator.py`

Simulates a house where room occupancy changes randomly over time (independent of the robot).

**Occupancy state machine per room:**
- Initial state: random True/False (50% each).
- Flip interval: random uniform [30, 60] seconds per room, independently.
- After each flip, a new random interval is drawn → Poisson-like process.

**Publishing:**
- `/occupancy/<wp>` (`std_msgs/Bool`) at 2 Hz — effectively latched so late subscribers (e.g. if the robot node restarts) always receive the current state.
- `/energy_cost` (`std_msgs/Float32`) at 2 Hz — cumulative wasted energy in Wh. Increments by `60W × 0.5s / 3600` every tick for each room where `light_on=True` and `occupied=False`.

**Subscribes to `/light/<wp>`** to track what the robot has done so it can correctly compute waste (a room's light is only wasteful if the robot left it on and it is now empty).

**Terminal output (coloured table):**
- Prints whenever a room flips occupancy state.
- Also prints every ~10 s to show energy cost drifting upward.
- Colour coding:
  - `GREEN` — occupied + light on (correct)
  - `BLUE`  — empty + light off (correct)
  - `YELLOW`— occupied + light OFF (robot needs to turn it on — not yet visited)
  - `RED`   — empty + light ON (wasting energy)
- A `◄` marker on the row that just flipped.

---

### 4.10 `config/waypoints.yaml`

Six waypoint coordinates in the `map` frame, recorded from the TurtleBot3 house simulation:

| Name | x | y | Room |
|---|---|---|---|
| `top_left_room` | 5.028 | 1.546 | Top-left bedroom |
| `top_right_room` | 5.586 | -2.869 | Top-right bathroom |
| `center_room` | -2.587 | 3.259 | Central living area |
| `center_storage_room` | 1.221 | 2.937 | Central storage |
| `bottom_left_room` | -6.281 | 3.329 | Bottom-left room |
| `bottom_right_room` | -6.214 | -1.379 | Bottom-right room |

Doorway connections (bidirectional, matching house layout):
- bottom_left ↔ bottom_right, center
- center ↔ top_left, center_storage
- top_left ↔ top_right, center_storage

These same values are hard-coded in `src/prb.py` (`WAYPOINTS` and `CONNECTIONS` dicts) — both must be kept in sync. The YAML is used for human reference and for any launch argument that reads waypoints from config.

---

### 4.11 `config/nav2_params.yaml`

Full Nav2 Humble parameter file for TurtleBot3 burger.

Key values chosen for the house environment:

| Parameter | Value | Reason |
|---|---|---|
| `xy_goal_tolerance` | 0.25 m | Relaxed from default 0.1 m for tight doorways |
| `yaw_goal_tolerance` | 0.5 rad | Robot doesn't need to face a precise direction at waypoints |
| `inflation_radius` | 0.55 m | Burger footprint 0.22 m + clearance for wall brushing |
| `max_vel_x` | 0.22 m/s | Burger hardware limit |
| `max_vel_theta` | 1.0 rad/s | Burger hardware limit |
| `robot_model_type` | DifferentialMotionModel | Non-holonomic differential drive |
| `laser_model_type` | likelihood_field | Appropriate for 2D LiDAR in indoor environment |
| Global planner | NavFn/Dijkstra | Reliable for known static map; A* optionally available |
| Local planner | DWB | Standard TurtleBot3 Humble choice |

---

### 4.12 `config/sem_robot.rviz`

Pre-configured RViz2 layout with panels:

- **Map** — static occupancy map from `house_explored.yaml`
- **Global Costmap** — inflation around static obstacles
- **Local Costmap** — real-time obstacle inflation around robot
- **LaserScan** — live `/scan` data (red points)
- **RobotModel** — URDF model from `/robot_description`
- **Path (global)** — green line from Nav2 global planner `/plan`
- **Path (local)** — blue line from DWB local planner `/local_plan`
- **AMCL Pose** — red arrow at best-estimate pose
- **AMCL Particles** — particle cloud showing localisation uncertainty
- **View** — TopDownOrtho at scale 50 (shows whole house)

---

## 5. Data Flow — End to End

```
1. run.sh
   └─ sources ROS, builds, launches

2. Gazebo starts
   └─ publishes /clock, /scan, /odom, /tf, /robot_description

3. Nav2 starts
   ├─ map_server loads house_explored.yaml → /map
   ├─ AMCL subscribes /scan, /map → publishes /amcl_pose, /particle_cloud
   ├─ global_costmap + local_costmap built from /map + /scan
   └─ navigate_to_pose action server ready

4. PlanSys2 starts (t+5s)
   ├─ domain.pddl loaded into planner
   └─ /problem_expert/* services advertised

5. occupancy_simulator starts (t+5s)
   ├─ randomises initial per-room state
   ├─ publishes /occupancy/<wp> at 2 Hz
   └─ subscribes /light/<wp> to track robot actions

6. energy_manager starts (t+15s)
   ├─ ProblemSetup calls ClearProblem + AddInstance + AddPredicate + AddGoal
   ├─ calls /planner/get_plan → receives ordered plan
   ├─ parses plan → waypoint visit order
   │
   └─ for each waypoint:
       a. sets blackboard: current_waypoint, current_coords
       b. ticks BT:
          ├─ Navigate: send NavigateToPose goal → robot moves
          ├─ Inspect:  read /occupancy/<wp> cache → write 'occupied' to BB
          │            read light_states from BB → write 'light_on' to BB
          └─ Act:      Selector evaluates 4 branches:
                       → publishes /light/<wp> if change needed
                       → updates light_states on BB
       c. logs result row to terminal
       d. calls AddPredicate(visited wp) + RemovePredicate(energy flags)

7. After all 6 waypoints visited:
   └─ energy_manager prints sweep summary
   └─ resets visited predicates
   └─ loops back to step 6
```

---

## 6. Terminal Output Explained

Two streams appear in the terminal (occupancy_simulator and energy_manager both use `output='screen'`):

**occupancy_simulator** output (fires on room flip or every ~10 s):
```
────────────────────────────────────────────────────────────────────────
top_left_room              YES        ON       OK  (light ON,  occupied)
top_right_room             NO         OFF      OK  (light OFF, empty)
center_room                YES        OFF      WARN (light OFF, occupied!)  ◄
center_storage_room        NO         ON       WASTE (light ON,  empty!)
bottom_left_room           NO         OFF      OK  (light OFF, empty)
bottom_right_room          YES        ON       OK  (light ON,  occupied)
────────────────────────────────────────────────────────────────────────
Cumulative wasted energy:   0.0333 Wh  (0.000033 kWh)  ← FLIPPED
```

**energy_manager** output (one row per waypoint visit, summary after each sweep):
```
════════════════════════════════════════════════════════════════════════════
  SWEEP #1   start=bottom_right_room   critical=top_left_room   high=center_room
════════════════════════════════════════════════════════════════════════════
Waypoint                     Priority     Occ   Light  Action                 Time
──────────────────────────────────────────────────────────────────────────
top_left_room                critical      YES   OFF   turned light ON          23.4s  [OK]
center_room                  high          NO    ON    turned light OFF          18.1s  [OK]
bottom_left_room             normal        NO    OFF   light kept OFF           15.6s  [OK]
...
──────────────────────────────────────────────────────────────────────────
  Sweep complete.  Waypoints visited: 6   Failures: 0   Lights corrected: 3
  Cumulative wasted energy:   0.1200 Wh  (0.000120 kWh)
════════════════════════════════════════════════════════════════════════════
```

---

## 7. PDDL Planning — How Priority Ordering Works

The key insight is that priority is enforced through **predicate gating**, not through action costs or explicit ordering constraints.

```
Initial state includes:
  (critical_energy_active)          ← global flag
  (critical_energy_at top_left_room)  ← which room

visit_critical preconditions:
  (critical_energy_active)  AND  (critical_energy_at ?to)
  → This action can ONLY fire when:
    a) the global flag is set, AND
    b) the destination is the specific critical room

visit_high preconditions:
  (NOT critical_energy_active)  AND  (high_energy_active)
  → Can ONLY fire after visit_critical clears (critical_energy_active)

visit_waypoint preconditions:
  (NOT critical_energy_active)  AND  (NOT high_energy_active)
  → Can ONLY fire after BOTH priorities are cleared
```

The planner (POPF — Partial Order Planning Forward) sees that the only way to achieve `(visited wp1) ∧ (visited wp2) ∧ ... ∧ (visited wp6)` is to start with `visit_critical`, then `visit_high`, then the remaining four in any order. Any other ordering is simply not a valid plan.

---

## 8. Behaviour Tree — How Each Visit Works

For each waypoint in the plan order, the following sequence executes:

```
Sequence(VisitWaypoint, memory=True)
├── Navigate
│   └── NavigateToPoseBT
│       ├── tick 1: send NavigateToPose goal to Nav2  → RUNNING
│       ├── tick 2-N: wait for goal acceptance        → RUNNING
│       ├── tick N+1: wait for navigation result      → RUNNING
│       └── tick final: status==4 (SUCCEEDED)         → SUCCESS
│
├── Inspect  (only reached after Navigate → SUCCESS)
│   ├── ReadOccupancy
│   │   └── reads OccupancyCache[wp] → writes bb.occupied  → SUCCESS
│   └── ReadLightState
│       └── reads bb.light_states[wp] → writes bb.light_on  → SUCCESS
│
└── Act  (only reached after Inspect → SUCCESS)
    └── Selector(LightManagement, memory=False)
        ├── Sequence[IsOccupied?, IsLightOn?]
        │   → SUCCESS if occupied+on    (noop)
        ├── Sequence[IsNotOccupied?, IsLightOff?]
        │   → SUCCESS if empty+off      (noop)
        ├── Sequence[IsOccupied?, TurnLightOn]
        │   → SUCCESS if occupied+off   (turns on)
        └── Sequence[IsNotOccupied?, TurnLightOff]
            → SUCCESS if empty+on       (turns off, saves energy)
```

`memory=True` on the root Sequence means: once Navigate succeeds, subsequent ticks don't re-run Navigate — they continue from Inspect. This is correct behaviour for a sequential mission.

`memory=False` on the LightManagement Selector means: every tick re-evaluates the condition nodes from scratch. This is correct because the blackboard `occupied` state was just written and must be re-read, not cached.

---

## 9. Bugs Fixed in Existing Code

### `src/prb.py` — 7 bugs fixed

| Bug | Effect | Fix |
|---|---|---|
| Helper methods `_add_instance`, `_add_predicate`, `_add_goal` had same names as service-client attributes | Service clients were silently overwritten by method definitions; all service calls raised `AttributeError` | Renamed clients to `_cli_add_instance`, etc. |
| `self.wait_for_services()` called but defined as `self._wait_for_services()` | `AttributeError` on startup — node crashed before any service call | Fixed name to `_wait_for_services` |
| Predicate strings prefixed with `>>>` e.g. `f">>> robot_at turtlebot - {start_wp}"` | PlanSys2 could not parse these as valid predicates; all assertions silently failed | Replaced with proper PDDL: `(robot_at turtlebot wp)` |
| Instance string `f">>> {name} {type_}"` | PlanSys2 rejected the instance format | Fixed to set `instance.name` and `instance.type` as struct fields |
| Goal string `f">>> (and (visited {critical_wp}) (visited {high_wp}) (and {visited_goals}))"` | Malformed nested `(and (and ...))`, duplicated priority waypoints in goal | Simplified to `(and (visited wp1) ... (visited wp6))` |
| `top_left_room↔top_right _room` typo (extra space) | PDDL predicate referred to `top_right _room` (with space) which doesn't match any instance; connection silently ignored | Fixed to `top_right_room` |
| Missing `center_room ↔ center_storage_room` connection | No path existed between center and storage; planner had disconnected graph | Added the connection |

### `CMakeLists.txt` — 2 fixes

| Issue | Fix |
|---|---|
| Installed `src/bt_controller.py` (does not exist) | Removed; caused `colcon build` to fail with file-not-found |
| New scripts not installed | Added `bt_navigate.py`, `bt_inspect.py`, `bt_act.py`, `occupancy_simulator.py` to `install(PROGRAMS ...)` |

### `run.sh` — 8 bugs fixed (second pass)

| # | Bug | Effect | Fix |
|---|---|---|---|
| 1 | `set -e` with `source /opt/ros/humble/setup.bash` | ROS setup returns non-zero from internal probes on success; `set -e` aborted the script before colcon ran | Replaced with `set -u` + `set -o pipefail`; source with `\|\| true`; verify via `command -v ros2` |
| 2 | `colcon build ... 2>&1 \| grep -v "..." \|\| true` | Pipe swallowed colcon's exit code; `\|\| true` then masked it; broken builds silently proceeded | Run colcon directly in `if ! colcon build ...; then die; fi` — no pipe |
| 3 | `grep -v "^Starting\|^Finished\|^---"` used BRE alternation | Plain `grep` doesn't honour `\|` — pattern matched the literal string, filter did nothing | Dropped the filter entirely |
| 4 | `GAZEBO_MODEL_PATH="${GAZEBO_MODEL_PATH}:/opt/..."` when var unset | Produced `:/opt/...` — leading colon made Gazebo search `cwd` for models; also tripped `set -u` | Conditional: only prepend `:` separator when var is non-empty |
| 5 | No workspace layout detection | `colcon build` at repo root failed ("no packages found") because `package.xml` must be under `src/<pkg>/` | Auto-detect three layouts (A/B/C) and symlink package into a valid colcon workspace |
| 6 | No `ros2` command check after sourcing | Silent sourcing failure left `ros2: command not found` 50 lines later | `command -v ros2 >/dev/null 2>&1 \|\| die` immediately after sourcing |
| 7 | `grep -q "^${1}$"` in `check_pkg` | Not idiomatic; also returned 0 always due to `\|\|` in function body | Changed to `grep -qx`; function now returns real exit code |
| 8 | Map path assumed `${WS_DIR}/Maps/...` | After workspace-layout fix, map may be at repo root or inside `ws/src/SEM_ROBOT/` | Check both candidate paths |

---

## 10. What Is Still Needed Before Submission

| Item | Status | Notes |
|---|---|---|
| Build + run on Linux | **Not done** | All code was written from spec; must be validated on ROS 2 Humble |
| Verify PlanSys2 service interfaces | **Not done** | Run `ros2 interface show plansys2_msgs/srv/AddProblemGoal` — if it expects a `Tree` not a string, `prb.py` goal call needs updating |
| Re-record waypoint coordinates | **Not done** | Use `ros2 topic echo /amcl_pose` while teleoperating to get real values |
| `README.md` | **Not done** | Needs: declaration text, file list, GenAI disclosure + prompts |
| `Images/` directory | **Not done** | Assignment requires screenshots of BT, PDDL planner output, Nav2 in RViz |
| Demo video | **Not done** | ≤2 min `.mp4` of simulation running start-to-finish |
| `behaviour_trees_xml/` content | Placeholder only | Note in README that BT is built programmatically via py_trees |
