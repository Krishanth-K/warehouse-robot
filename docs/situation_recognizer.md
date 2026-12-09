# Dummy Situation Recognizer (Phase 2)

> Branch `feature/dummy-situation-recognizer`. This is a **simulated** recognizer
> (ROADMAP rule R7), not a perception system. All logic lives in
> `startover/situation_node.py`; nothing here is stored in the ontology.

## Topics

| Topic | Type | Direction | Purpose |
|---|---|---|---|
| `/active_situations` | `std_msgs/String` (JSON array) | out of `situation_node` | **All** situations currently holding. Mission situation first, then overlays. Authoritative for `ontology_node` once the first message arrives. |
| `/active_situation` | `std_msgs/String` | out | The primary (mission) situation only. Kept for compatibility; `ontology_node` falls back to it until `/active_situations` is received. |
| `/ontology/decision_telemetry` | `std_msgs/String` (JSON) | into `situation_node` | `asserted_facts` is read from here. Telemetry also gained `active_situations` (resolved names). |
| `/amcl_pose` | `PoseWithCovarianceStamped` | in | Robot position in the **map** frame (preferred). |
| `/odom` | `Odometry` | in | Fallback only until AMCL publishes (odom drifts: ~3 m in simulation). |
| `/plan` | `nav_msgs/Path` | in | Plan crossing the restricted polygon gives `Restricted_Zone_Path_Sit` (stale after 5 s). |
| `/humans` | `std_msgs/String` | in | Manual human trigger (`near`/`true` on, `far`/`none` off). |
| `/sim_events` | `std_msgs/String` | in | Scripted/manual world events, below. |

### `/sim_events`

```
ros2 topic pub --once /sim_events std_msgs/msg/String '{data: human_appears}'
```

`human_appears`, `human_leaves` toggle `Human_Proximity_Sit`. `maintenance_start`,
`maintenance_end` toggle `Maintenance_In_Progress_Sit`. That situation is **not in
M0**: `ontology_node` creates it in memory at runtime (`RUNTIME_SITUATIONS` /
`ensure_runtime_situation` in `sparql_reasoner.py`), so no ontology file is edited
(ROADMAP R1). It has no actions yet; norm links come in Phase 6 and a permanent
M0 individual in Phase 4. Unknown events are logged and ignored.

## Mission situation rules

**Where the conditions are written:** in code, `mission_situation()` and
`determine_and_publish_situation()` in `startover/situation_node.py`, and in the
table below. They are not in the ontology (moving them there is ROADMAP Phase 5).
The distance threshold is `proximity_threshold_m` and the coordinates are in
`config/robot_coords.yaml`; the 2 s dwell is `drop_dwell_sec` in `situation_node.py`.

`mission_situation()`:

Evaluated top to bottom, first match wins. "Near" means within
`proximity_threshold_m` (`config/robot_coords.yaml`) of the point.

| # | Condition | Situation |
|---|---|---|
| 1 | `Mission_Logged_Fact` asserted, or box already dropped | `Mission_Complete_Sit` |
| 2 | `Box_X_Is_Held_Fact`, near assembly line | `At_Assembly_Line_Sit`; after `drop_dwell_sec` (2.0 s, a hardcoded dummy for "box released") becomes `Mission_Complete_Sit` |
| 3 | `Box_X_Is_Held_Fact`, not near the line | `Holding_Box_Sit` |
| 4 | no `System_Healthy_Fact` yet | `Authorization_Required_Sit` (the ontology's fact-driven `nep:succeeds` chain advances it to `System_Startup_Sit`, then `At_Base_Station_Sit`) |
| 5 | near shelf | `Box_Lift_Ready_Sit` |
| 6 | otherwise (healthy, heading to shelf) | `At_Base_Station_Sit` |

Overlays appended after the mission situation: `Human_Proximity_Sit` (human flag),
`Maintenance_In_Progress_Sit` (maintenance flag) and `Restricted_Zone_Path_Sit`
(plan crosses polygon).

The old rule "any obstacle within 0.8 m = `Human_Proximity_Sit`" and the LiDAR
subscription were removed: obstacle avoidance belongs to Nav2 and the
`cmd_vel_filter` e-stop.

## How `ontology_node` uses the list

- The chain query (Situation, AgentAction, PlanAction, AgentPlan, Norm) runs once
  per active situation, mission situation first.
- Each situation follows its own fact-driven `nep:succeeds` chain independently.
  (Interaction rules for several situations are an open question in ROADMAP Phase 5.)
- `Yield_To_Human_Norm` activates when `Human_Proximity_Sit` is in the list;
  the `/ontology_veto` is raised when `Restricted_Zone_Path_Sit` is in the list
  and `Do_Not_Enter_Restricted_Area_Norm` is activated.

## Bugs fixed on the way

- **Goal cancel crash:** `ActionClient` has no `cancel_goal_async`; it is a method
  of the goal handle. `ontology_node` died whenever `Restricted_Zone_Path_Sit` or
  `Box_Lift_Ready_Sit` cancelled a goal. Now `nav_goal_handle.cancel_goal_async()`.
- **Wrong position frame:** the recognizer used drifting `/odom` while goals are in
  the map frame, so "near the line" never fired. Now `/amcl_pose`.
- **Stuck mission:** nothing published `Box_Lift_Ready_Sit` or anything later.
- **Unreachable line:** `assembly_line` `(-3, 2)` was outside the map (origin x =
  -2.66). Now `(-2.0, 0.0)`, a placeholder to be re-set after remapping.

## Verification

`make build` (23 tests, including `test/test_situation_node.py` and the
multi-situation test in `test/test_norm_enforcement.py`) and a headless
simulation: startup chain, shelf, box held, line, `Mission_Complete_Sit`,
`Mission_Logged_Fact`; `human_appears` / `human_leaves` toggled
`Human_Proximity_Sit` and the Yield norm live.

## Known issues (not Phase 2)

- `/speed_limit` carries two types (`std_msgs/Float32` from the ontology and
  `nav2_msgs/SpeedLimit` from Nav2). Addressed in ROADMAP Phase 6.
- Start Nav2 a few seconds after the sim. Stale `ros_gz` bridge processes from
  earlier runs corrupt the clock/TF; kill leftovers by full command line.
