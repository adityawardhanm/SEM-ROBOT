# **Smart Energy Management Robot** 
#### EE650 Assignment Submission

![ROS2](https://img.shields.io/badge/ROS2-Humble-22314E.svg?style=for-the-badge&logo=ros&logoColor=white)&nbsp;![Python](https://img.shields.io/badge/python-3.10-3776AB.svg?style=for-the-badge&logo=python&logoColor=white)&nbsp;![Ubuntu](https://img.shields.io/badge/ubuntu-22.04-E95420.svg?style=for-the-badge&logo=ubuntu&logoColor=white)&nbsp;![Gazebo](https://img.shields.io/badge/gazebo-classic-grey.svg?style=for-the-badge&logo=gazebo&logoColor=white)


## Project Overview

In this project, I demonstrate acting and planning paradigms using Turtlebot3(burger) simulation in ROS 2 Humble + Gazebo that patrols a house environment, inspects room occupancy, and manages lighting to minimise energy waste.

The robot:
1. Uses PlanSys2 + POPF to generate a PDDL-based patrol plan that respects energy priorities **(critical -> high -> normal waypoints)**.
2. Executes the plan via a py_trees **(Navigate -> Inspect -> Act)** at each waypoint.
3. Checks room occupancy and turns lights **ON or OFF** accordingly.
4. Tracks and reports cumulative wasted energy after every sweep, then re-plans and executes in loop.

## Screenshots


![screenshot1](images/screenshot1.png)![screenshot2](images/screenshot2.png) ![screenshot3](images/screenshot3.png)

*Left pane: Gazebo house environment with TurtleBot3. Right pane: RViz2 costmap and navigation path.*

---

## File Descriptions

#### `pddl/domain.pddl`

PDDL domain for the SEM planning problem. 
- Defines types (`robot`, `waypoint`)
- Defines predicates (`robot_at`, `visited`, `connected`, `phase_critical`, `phase_high`,
`phase_normal`, `critical_energy_at`, `high_energy_at`)
- Defines four actions:
   - `move` — traverse a connected edge
   - `visit_critical` — visit the critical-priority waypoint (requires `phase_critical`)
   - `visit_high` — visit the high-priority waypoint (requires `phase_high`)
   - `visit_waypoint` — visit any remaining waypoint (requires `phase_normal`)

Phase predicates are positive flags (never negative) so POPF's relaxed planning graph can reach all phases.

#### `src/prb.py`

- Builds the PlanSys2 planning problem each sweep via the PlanSys2 Humble API (`AffectParam`, `AffectNode`, `AddProblemGoal`, `ClearProblemKnowledge`). 
- Randomly selects distinct initial startpoint, critical-energy, and high-energy waypoints. 
- Asserts bidirectional room connections and sets the goal (all waypoints visited).

#### `src/energy_manager.py`

- Top-level controller node. Calls `prb.ProblemSetup.setup()`, fetches domain and problem strings from PlanSys2 experts, calls `/planner/get_plan` -> parses the returned action sequence -> drives the BT waypoint-by-waypoint. 
- After each visit it mirrors effects (visited, phase transitions) back into the problem expert. 
- After a full sweep, it prints a summary table and re-plans. - Includes a 20 s planner timeout with a deterministic fallback order so sweeps execute even when POPF hangs.

#### `src/bt_navigate.py`

- py_trees `Behaviour` that sends a `NavigateToPose` action goal to Nav2 and polls the result asynchronously each BT tick. 
- Reads target coords from the blackboard.
- Cancels in-flight goals on tree reset.

#### `src/bt_inspect.py`

- Two py_trees behaviours composed into a Sequence:
   - `ReadOccupancy` — reads the latest `/occupancy/<wp>` Bool from a latched cache and writes to the blackboard.
   - `ReadLightState` — reads the robot's tracked light state for the current waypoint from a shared dict on the blackboard.

#### `src/bt_act.py`

py_trees selector implementing the four light-management cases:

| Occupied | Light | Action                     |
|:--------:|:-----:|----------------------------|
| Yes      | ON    | no-operation               |
| No       | OFF   | no-operation               |
| Yes      | OFF   | turn ON                    |
| No       | ON    | turn OFF (energy saving)   |

Publishes the new state to `/light/<wp>` and updates the blackboard.

The full per-waypoint behaviour tree:

```
VisitWaypoint [Sequence]
├── Navigate      → drive to waypoint via Nav2 navigate_to_pose
├── Inspect       → read occupancy + light state onto blackboard
│   ├── ReadOccupancy   (/occupancy/<room> → `occupied`)
│   └── ReadLightState  (light_states map  → `light_on`)
└── Act [Selector]  ← first branch that succeeds wins
    ├── Occupied + Light ON  → no-op
    ├── Empty    + Light OFF → no-op
    ├── Occupied + Light OFF → publish True  to /light/<room>
    └── Empty    + Light ON  → publish False to /light/<room>
```

#### `src/occupancy_simulator.py`

- ROS 2 node that simulates per-room occupancy state **(flips between either 30 or 60 seconds)**,
- It then publishes `/occupancy/<wp>` Bool topics and a cumulative `/energy_cost` Float32.
- It then subscribes to `/light/<wp>` from the robot and accumulates wasted energy (60 W for normal room, 120 W for a high room, and 240 W for critical room) when light is on in an unoccupied room. 
- Prints a live status table to the terminal.

#### `config/nav2_params.yaml`
- Nav2 stack parameters: AMCL initial pose (matched to Gazebo spawn), Regulated Pure Pursuit controller (straight-line paths, no DWB curve drift), costmap inflation tuned so all waypoint cells are navigable, and relaxed goal tolerances for tight doorways.
- While it is based on standard TurtleBot3 Humble parameters, it was modified to aid in better movement(by reducing the size of the burger robot). 

#### `launch/simulation.launch.py`
Single ROS 2 launch file that starts Gazebo (TurtleBot3 house), Nav2, RViz2, PlanSys2,`occupancy_simulator`, and `energy_manager` with timed delays to avoid race conditions.

### `CMakeLists.txt` + `package.xml`
- ROS 2 ament_cmake package configuration which was modified to register Python scripts as executables and install PDDL, config and map files.

---

## Execute the program
- Make launch.sh executable
```
bash chmod +x /path/to/Mishra_25252112_EE650_Project/launch.sh
```
- Run the program
```bash
export TURTLEBOT3_MODEL=burger
bash launch.sh
```

## License 

This project is licensed under the [MIT License](LICENSE).

## Support

[![Buy Me A Coffee](https://img.shields.io/badge/Buy%20Me%20a%20Coffee-%23FF813F?style=for-the-badge&logo=buy-me-a-coffee&logoColor=white)](https://www.buymeacoffee.com/adityawardhanm)
