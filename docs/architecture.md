# Architecture: three layers

> Updated 2026-12-10 (Phase 13): Layer 2 talks to Layer 3 only through
> `robot_interface.py`. Ontology terms per layer: [ontology_usage.md](ontology_usage.md).

```
 LAYER 1  Situation recognition      startover/situation_node.py
            |  /active_situations (JSON list), /active_situation
            v
 LAYER 2  Ontology usage             startover/ontology_node.py + sparql_reasoner.py
            |  + world_model.py (SPARQL views: geometry, norms, derogations, dilemmas)
            |  + norm_lifecycle.py (generic nep:state rule) + explanation.py
            |  + ontology/*.owl      (situations, actions, plans, norms, derogations)
            |  via startover/robot_interface.py (the only Nav2-aware module):
            |  NavigateToPose goals, /speed_limit (nav2_msgs/SpeedLimit),
            |  /ontology_veto, keepout_filter/toggle_filter, /ontology/requests
            v
 LAYER 3  Robot control              Nav2 + startover/cmd_vel_filter_node.py + base driver
            |  /cmd_vel
            v
          Gazebo DiffDrive (sim)  or  turtlebot3_node / OpenCR (real Burger)
```

## Where the agent actions live

Two places, deliberately split:

| What | Where |
|---|---|
| **Definition** (what actions exist, when they apply, what they establish, which plan and norm authorise them) | `ontology/ERAS-EWHR-M0-instance-model.owl`: `AgentAction` individuals (`has_precondition`, `establishes`, `is_one_shot`), `PlanAction` (`is_implemented_by`), `AgentPlan` (`contains`, `satisfies` Norm) |
| **Implementation** (what Python runs when the ontology authorises an action) | `startover/ontology_node.py`: `dispatch_table` maps the action name (e.g. `Drive_To_Shelf_Coordinates`) to a `dispatch_*` method |

The ontology decides *whether* an action may run (situation, chain, norm state).
The dispatch method decides *how* it runs.

## Where speed, wheel turning and motion are controlled

Not in the ontology node. `ontology_node` never publishes wheel velocities.

| Concern | Code |
|---|---|
| Path planning, obstacle avoidance, the actual `Twist` | Nav2 (`config/nav2_params.yaml`): global planner, controller, costmaps, collision monitor. Output `/cmd_vel_nav` |
| Speed cap, hard-stop veto, LiDAR e-stop | `startover/cmd_vel_filter_node.py`: reads `/cmd_vel_nav`, `/cmd_vel_teleop`, `/speed_limit`, `/ontology_veto`, `/scan`; writes `/cmd_vel` |
| Wheel speeds | Sim: `ros_gz_bridge` to the Gazebo DiffDrive plugin. Real robot: `turtlebot3_node` (OpenCR motor controller) |
| What the ontology *can* influence | `NavigateToPose` goals (where to go), `/speed_limit` (how fast), `/ontology_veto` (stop), goal cancel |

Gripper and wheel-brake actions are no-ops on a Burger (no arm, no brakes);
`Engage_Wheel_Brakes` is modelled as "cancel the goal and hold".

## Why this split matters for the real robot

Layer 1 and Layer 3 are the only parts that change between sim and the real
Burger (sensors in, drivers out). Layer 2, the ontology usage, is identical.
See ROADMAP Phases 12 to 14.
