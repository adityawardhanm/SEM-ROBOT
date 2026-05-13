# SEM-ROBOT Design Summary

## Important Note from Professor

> "There is a tricky lifecycle element missing in joining PlanSys2 with Python-based executors. That element is provided out of the box in C++ but not in Python. On that basis, it will be possible to get full marks for the planning aspect by demonstrating the planner calculating a plan **without any connection to real executors**. You can implement the top-level control for your system directly in your reactive behaviour if you have not already connected it to the planner."

**Impact on architecture:**
- We do NOT use ActionExecutorClient (broken in Python)
- PlanSys2 is used to **generate and retrieve the plan only**
- `energy_manager.py` reads the plan, parses the waypoint order, and drives the BT directly
- Full marks for planning = PlanSys2 produces a valid ordered plan
- Bonus = actual executor connection (not needed)

---

## Architecture Overview

Hybrid hierarchical planning and acting architecture:

```
PlanSys2 (PDDL) → energy_manager → BT → Nav2 → robot
   (what/when)      (reads plan,    (how)  (move)
                    drives BT)
```

---

## PDDL Domain

### Types
- `robot` — the TurtleBot (`?bot`)
- `waypoint` — named locations (`?loc`)

### Predicates
- `(robot_at ?bot ?loc)` — robot's current position
- `(visited ?loc)` — whether a waypoint has been visited
- `(connected ?from ?to)` — bidirectional adjacency between waypoints
- `(critical_energy_active)` — whether critical priority is still active
- `(critical_energy_at ?loc)` — which waypoint has critical priority
- `(high_energy_active)` — whether high priority is still active
- `(high_energy_at ?loc)` — which waypoint has high priority
- `(occupied ?loc)` — whether a room is occupied
- `(light_stat ?loc)` — whether a room's light is on

### Actions
Three separate actions enforce priority ordering:
- `visit_critical` — can only run if `critical_energy_active`
- `visit_high` — can only run if `not critical_energy_active` and `high_energy_active`
- `visit_waypoint` — can only run if both priorities cleared

All three actions run the **identical BT internally** — priority only affects visit order, not behaviour.

---

## Problem Setup (`prb.py`)

At the start of each run:
- Randomly select one waypoint as `critical_energy` waypoint
- Randomly select a different waypoint as `high_energy` waypoint
- Randomly select a starting position for the robot
- Assert all instances, predicates, connections, and goals via PlanSys2 API

Goal: all waypoints visited, both energy priorities cleared.

---

## Waypoints (Real Coordinates from Simulation)

| Name | x | y |
|---|---|---|
| `wp_center_room` | -2.587 | 3.259 |
| `wp_center_storage` | 1.221 | 2.937 |
| `wp_bottom_left` | -6.281 | 3.329 |
| `wp_bottom_right` | -6.214 | -1.379 |
| `wp_top_left` | 5.028 | 1.546 |
| `wp_top_right` | 5.586 | -2.869 |

### Connections (Bidirectional)
Based on actual house doorways — to be finalised after simulation testing.

---

## Behaviour Tree

Each PDDL action maps to one ActionExecutorClient which runs this BT:

```
Sequence (root)
├── Navigate BT
│   └── NavigateToPose — send goal to Nav2, wait for arrival
├── Inspect BT
│   ├── ReadOccupancy  — read latest value from occupancy simulator topic
│   └── ReadLightState — read current light state from blackboard
└── Act BT
    └── Selector (LightManagement)
        ├── Sequence: IsOccupied + IsLightOn      → no action needed
        ├── Sequence: IsNotOccupied + IsLightOff  → no action needed
        ├── Sequence: IsOccupied + TurnLightOn    → turn light on
        └── Sequence: IsNotOccupied + TurnLightOff → turn light off
```

### Blackboard Keys
- `current_waypoint` — name of waypoint being visited
- `current_coords` — (x, y) coordinates
- `occupied` — current occupancy state
- `light_on` — current light state

### Top-level control in energy_manager
- `energy_manager.py` calls PlanSys2 to get the generated plan
- Parses the plan to extract ordered list of waypoints
- For each waypoint, sets blackboard state and ticks the BT until success
- Logs result after each waypoint
- No ActionExecutorClient needed

---

## Occupancy Simulation

- Timer-based: a separate ROS 2 node randomly changes room occupancy every 30-60 seconds
- Publishes one `Bool` topic per room
- Robot reads the latest value on arrival — **not in transit**
- Robot-local state: robot only knows room state when physically present (partial observability)
- Stale state between visits is corrected on the next sweep

---

## Patrol Strategy

- Single sweep order: `critical → high → normal (random order)`
- After sweep completes: reset all `visited` predicates, re-plan, repeat
- Continuous patrolling — eventual consistency for occupancy changes
- Robot does **not** act on rooms observed in transit — strict PDDL ordering maintained
- Visiting a lower-priority room before a higher-priority one is explicitly forbidden

---

## Files to Write

| File | Status |
|---|---|
| `package.xml` | Done |
| `CMakeLists.txt` | Done |
| `pddl/domain.pddl` | Done |
| `src/prb.py` | Done |
| `src/bt_navigate.py` | Todo |
| `src/bt_inspect.py` | Todo |
| `src/bt_act.py` | Todo |
| `src/energy_manager.py` | Todo — reads plan from PlanSys2, drives BT |
| `src/occupancy_simulator.py` | Todo |
| `config/waypoints.yaml` | Todo |
| `config/nav2_params.yaml` | Todo |
| `launch/simulation.launch.py` | Todo |

### Removed
| `src/action_executor.py` | Removed — Python lifecycle support missing in PlanSys2 |

source /opt/ros/humble/setup.bash

source /opt/ros/humble/setup.fish

