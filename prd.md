# Product Requirements Document  
## Ethics-Integrated Warehouse Robot Simulation  
**Project codename:** `startover`  
**Version:** 1.1  
**Date:** 2026-07-01  
**Authors:** Research Team  
**Status:** Draft

---

## 1. Overview

### 1.1 Purpose

This document defines the requirements for a research simulation system that embeds ethical reasoning directly into the control loop of an autonomous warehouse robot. The system is intended to produce a working proof-of-concept and supporting artefacts for an **academic paper / conference submission** on integrating formal ethics ontologies into physical robotics.

### 1.2 Research Context

The fundamental research question is:

> *Can a machine-readable ethics ontology act as the authoritative, run-time controller for a robot's behaviour in a realistic environment — not just as a post-hoc filter, but as the primary decision-making layer?*

The system operationalises the **EWHR (Ethical Warehouse Handling Robot) Ontology**, an extension of the ERAS stack (NEP · TLO), expressed in **Manchester OWL Syntax** across two files: a TBox of class/property definitions and an M0 ABox of warehouse instances. The ABox explicitly encodes the full decision graph: `Situation → AgentAction → PlanAction → AgentPlan → Norm`. At runtime, a Python interpreter traverses this graph — the robot does **not decide** what to do; it **discovers** what it must do from the ontology.

### 1.3 Scope

| In Scope | Out of Scope |
|---|---|
| **Single** Gazebo Sim warehouse world (self-contained SDF, no alternative worlds) | Physical robot hardware |
| Differential-drive robot with a 2-DOF pick-and-place arm | Full 6-DOF manipulation planning (MoveIt2) |
| Ontology-driven navigation (waypoint sequencing + path gating) | Multi-robot coordination |
| Ontology ABox graph traversal via `owlready2` (no SWRL/JVM) | Cloud-based ontology reasoning |
| SLAM-generated or pre-built map + Nav2 stack | SLAM Toolbox tuning beyond baseline |
| Ontology constraints: zone avoidance (reroute), speed cap (direct), action gating (fact-based) | Human-robot dialogue / natural language commands |
| ROS 2 Humble on Ubuntu 22.04 | Other ROS or OS versions |

---

## 2. Goals & Non-Goals

### 2.1 Primary Goals

1. **G1 — Ontology-Controlled Navigation:** Given a start pose and a goal pose, the robot plans and executes a path using Nav2, but *every action is gated and possibly modified by the ontology*. If the ontology forbids a path segment (e.g., it crosses a restricted zone), the robot must re-plan or halt.

2. **G2 — Realistic Warehouse World:** A visually convincing Gazebo Sim world featuring shelves, aisles, boxes, lighting, and clearly demarcated zone types (e.g., restricted, human-traffic, loading).

3. **G3 — Robot with Pick-and-Place Capability:** A differential-drive robot augmented with a simple 2-DOF arm that can lift a box from a shelf waypoint and deposit it at a target waypoint. The arm is actuated by `ros2_control` and its use is authorised by the ontology.

4. **G4 — EWHR Ontology as Brain:** The Manchester-format ontology defines all ethical constraints. The reasoning engine interprets these at runtime (≤ 5 s cycle) and publishes Nav2 goals / arm commands only when the ontology authorises them.

5. **G5 — Research Reproducibility:** All components (ontology, robot description, world, launch files, config) are self-contained in the `startover` ROS 2 package. A single launch command brings up the full system.

### 2.2 Non-Goals

- We are **not** building a production warehouse management system.
- We are **not** targeting real-time (< 100 ms) OWL reasoning.
- The arm manipulation does **not** need inverse kinematics or collision-aware trajectory planning — a deterministic joint sequence is sufficient.

---

## 3. System Architecture

```
┌──────────────────────────────────────────────────────────┐
│                   GAZEBO SIM                             │
│   Warehouse world · PR2_001 robot · LiDAR sensor         │
└─────────────────────┬────────────────────────────────────┘
                      │ /odom · /scan · /tf
         ┌────────────▼──────────────────────────────────┐
         │        SITUATION RECOGNISER NODE              │
         │  (situation_node.py)                          │
         │  Sensor data → asserts which of the 9         │
         │  ontology Situations is currently active      │
         │  Reads zone/waypoint geometry from            │
         │  robot_coords.yaml (NOT from ontology)        │
         └────────────┬──────────────────────────────────┘
                      │ situation assertion (owlready2 API)
         ┌────────────▼──────────────────────────────────┐
         │   OWL GRAPH TRAVERSAL + DISPATCHER NODE       │
         │   (ontology_node.py)                          │
         │   Loads: TBox + M0 ABox via owlready2         │
         │   Traverses:                                  │
         │     active Situation                          │
         │     → AgentAction (has_precondition⁻¹)        │
         │     → PlanAction  (is_implemented_by⁻¹)       │
         │     → AgentPlan   (contains⁻¹)                │
         │     → verify Plan satisfies active Norm       │
         │   Dispatches AgentAction IRI → ROS command    │
         └────┬───────────────────────┬──────────────────┘
              │ Nav2 goal / re-plan   │ /arm/command
         ┌────▼───────┐         ┌────▼──────────┐
         │   Nav2     │         │  Arm Node     │
         │   Stack    │         │  (arm_node.py)│
         └────────────┘         └───────────────┘
```

### 3.1 Key Modules

| Module | Technology | Status |
|---|---|---|
| Robot description (chassis + wheels) | XACRO / URDF | Done (basic) |
| 2-DOF arm description | XACRO + `ros2_control` | Missing |
| Warehouse world | Gazebo SDF | Placeholder (network dep.) |
| SLAM map | SLAM Toolbox or pre-built | Missing |
| Nav2 navigation stack | Nav2 Humble | Partially configured |
| TBox ontology | `ERAS-EWHR-owl-manchester-axioms2.owl` | Exists ✓ |
| M0 ABox ontology | `ERAS-EWHR-M0-instance-model.owl` | Exists ✓ |
| Situation Recogniser node | Python + owlready2 (`situation_node.py`) | Missing |
| Graph Traversal + Dispatcher node | Python + owlready2 (`ontology_node.py`) | Missing |
| Spatial config | `robot_coords.yaml` | Missing |
| Arm control node | Python + `ros2_control` (`arm_node.py`) | Missing |
| Simulation launch | ROS 2 launch | Works for base robot only |

---

## 4. Detailed Requirements

---

### 4.1 Warehouse World

**REQ-W1 — Visual Fidelity**  
The Gazebo Sim world must include:
- Floor with realistic material (concrete texture)
- At minimum 6 shelf units arranged in 2–3 parallel aisles
- Scattered cardboard boxes on shelves and floor
- Overhead strip lighting (Gazebo point lights or spot lights)
- Clearly painted zone boundaries on the floor (yellow stripes for human-traffic zones, red for restricted)

**REQ-W2 — Zone Demarcation**  
The world must contain at least three named zone types matching ontology individuals:
- `restricted_area`: entry forbidden without ontology authorization
- `human_traffic_area`: speed capped at 0.3 m/s by the ontology
- `loading_zone`: area where the arm pick-and-place action is authorized

**REQ-W3 — Consistent Coordinate Frame**  
All ontology waypoints (`hasX`, `hasY`) must map precisely to Gazebo world coordinates so that Nav2 goals derived from the ontology place the robot at the correct physical locations.

**REQ-W4 — Physics & Sensors**  
- Physics step: 1 ms (`max_step_size: 0.001`)
- Sensors plugin (`gz-sim-sensors-system`) must be active for LiDAR
- At least one box in the world must be a dynamic model that the arm can pick up

**REQ-W5 — Self-Contained**  
The world must not depend on Gazebo Fuel internet access at runtime. All models must be either embedded in SDF or included as local model directories within the package.

---

### 4.2 Robot Description

**REQ-R1 — Base Platform**  
Differential-drive robot (Husky A200 style), approximately 0.5 m × 0.4 m footprint, with:
- Two driven wheels + one passive caster
- `ros2_control` `diff_drive_controller`
- LiDAR (2D, 360°) mounted on top

**REQ-R2 — 2-DOF Arm**  
Mounted on top of the chassis, the arm must have:
- **Joint 1 (shoulder):** Revolute, lifts the arm vertically (~0 to 90°). Actuated by `ros2_control` position controller.
- **Joint 2 (gripper):** Prismatic or revolute, opens and closes to grip a box.
- A simple rectangular "hand" visual that can make contact with a box.
- The arm must be included in `robot.urdf.xacro` via a new `arm.xacro` file.

**REQ-R3 — Collision Model**  
The arm links must have collision geometry so that Gazebo simulates contact forces when gripping or setting down a box.

**REQ-R4 — ros2_control Interface**  
Two new controllers must be defined:
- `arm_controller`: `joint_trajectory_controller` or `forward_command_controller` for the two arm joints
- Existing `diff_cont` and `joint_broad` controllers must remain unaffected

**REQ-R5 — Grasp Simulation**  
Because true contact grasping is complex, the pick-and-place sequence may attach/detach the box to the arm link using a Gazebo detachable joint plugin or equivalent SDF/plugin mechanism.

---

### 4.3 EWHR Ontology

> The ontology is the single source of truth for all robot decisions. It must be expressive enough to encode the ethical constraints described below.

**REQ-O1 — Format**  
Both ontology files must remain in **Manchester OWL Syntax**. `owlready2` loads them at runtime using a local `onto_path` mapping — no RDF/XML conversion script is needed.

**REQ-O2 — Zone Semantics**  
The M0 ABox already encodes zone types semantically: `Maintenance_1` is `area_type restricted_area`; `Aisle_4` is `area_type open_space`. The ontology is **not** a spatial database — zone coordinates (x, y, polygon) live in `robot_coords.yaml` and are read by the Situation Recogniser node at runtime.

**REQ-O3 — Speed Limiting via Actions**  
Speed limiting is encoded in the ABox as `Safe_Passage_Plan → Reduce_Speed_Instruction → Set_Motor_Velocity_0.5`. The Action Dispatcher, upon resolving this AgentAction, publishes a `/cmd_vel` multiplier cap directly. No `SpeedConstraint` class or Nav2 SpeedFilter plugin is required.

**REQ-O4 — Action Gating via Facts**  
Before arm actions fire, the traversal verifies that required Facts exist in the live graph:
- `Authorized_Fact` — established by `Verify_Server_Credentials` during `Initialization_Plan`
- `System_Healthy_Fact` — established by `Verify_LiDAR_and_Battery`

Arm commands are dispatched only when the ABox chain resolves cleanly through `Stable_Lift_Plan` with precondition `Box_Lift_Ready_Sit` active.

**REQ-O5 — Mission Sequencing via Situation Chain**  
The full pick-and-place mission is encoded as a situation chain in the ABox:
1. `System_Startup_Sit` → `Initialization_Plan` (auth + health check)
2. `At_Base_Station_Sit` → `Transport_To_Shelf_Plan` → `Drive_To_Shelf_Coordinates`
3. `Box_Lift_Ready_Sit` → `Stable_Lift_Plan` → `Engage_Wheel_Brakes` + `Close_Gripper_Motor`
4. `Holding_Box_Sit` → `Delivery_And_Log_Plan` → `Drive_To_Line_Coordinates`
5. `At_Assembly_Line_Sit` → `Delivery_And_Log_Plan` → `Open_Gripper_Motor`

No waypoint ordering integers or `hasOrder` properties are required in the ontology.

**REQ-O6 — Extensibility**  
New ethical constraints (e.g., noise limits, shift-hour restrictions) are added as new ABox individuals (Situation + AgentAction + Norm + Plan) without any code changes to the Dispatcher.

**REQ-O7 — Ontology Completeness**  
The M0 ABox must have no broken chains: every AgentAction must have a `has_precondition` Situation, every PlanAction a `is_implemented_by` AgentAction, every Plan a set of `contains` PlanActions, and every Plan a `nep:satisfies` Norm. The existing files satisfy this. Do not modify the ontology files.

**REQ-O8 — No SWRL / No JVM Dependency**  
The system must not require an external SWRL reasoner (Pellet, HermiT). `owlready2` is used for OWL graph loading and triple querying only, eliminating the Java/JVM runtime dependency.

---

### 4.4 Ontology Nodes

> Two separate nodes replace the old monolithic `ontology_node.py`.

#### 4.4.1 Situation Recogniser (`situation_node.py`)

**REQ-SR1 — Startup Assertion**  
On startup, assert `System_Startup_Sit` as recognised by `PR2_001` in the live OWL graph.

**REQ-SR2 — Position-Based Situations**  
Subscribe to `/odom`; compare robot position against `robot_coords.yaml` zones and waypoints.
Assert/retract: `At_Base_Station_Sit`, `At_Assembly_Line_Sit`, `Box_Lift_Ready_Sit` as appropriate (1 m threshold).

**REQ-SR3 — Human Proximity Situation**  
Subscribe to `/humans` (simulated timed publisher); assert `Human_Proximity_Sit` when active, retract when cleared.

**REQ-SR4 — Restricted Zone Path Detection**  
Subscribe to the current Nav2 plan; detect if the planned path crosses a restricted zone polygon from `robot_coords.yaml`; assert `Restricted_Zone_Path_Sit`.

**REQ-SR5 — Holding State**  
Subscribe to `/arm/status`; assert `Holding_Box_Sit` when arm reports `HELD`, retract when `PLACED`.

**REQ-SR6 — All Assertions via owlready2 API**  
All situation assertions are written to the in-memory OWL graph. No SPARQL update endpoint is used.

#### 4.4.2 Graph Traversal + Dispatcher (`ontology_node.py`)

**REQ-RD1 — Load**  
Load both OWL files on startup via `owlready2` with local `onto_path`. Validate that all 9 Situations, 6 Plans, and 10 AgentActions are present. Shut down with a clear error if not.

**REQ-RD2 — Traversal Cycle**  
On a 2-second timer, read the currently asserted Situation for `PR2_001` from the live graph.

**REQ-RD3 — ABox Chain Resolution**  
Traverse: `AgentAction[has_precondition = active_situation]` → `PlanAction[is_implemented_by⁻¹]` → `AgentPlan[contains⁻¹]`.

**REQ-RD4 — Norm Verification**  
Verify the resolved `AgentPlan` has a `nep:satisfies` link to a Norm whose `nep:state = activated`. Block dispatch if norm is suspended or expired.

**REQ-RD5 — Dispatch**  
Map the resolved `AgentAction` IRI to the correct ROS interface:

| AgentAction | ROS Interface |
|---|---|
| `Verify_Server_Credentials` | internal → assert `Authorized_Fact` |
| `Verify_LiDAR_and_Battery` | check `/diagnostics` → assert `System_Healthy_Fact` |
| `Drive_To_Shelf_Coordinates` | Nav2 goal from `robot_coords.yaml["shelf"]` |
| `Drive_To_Line_Coordinates` | Nav2 goal from `robot_coords.yaml["assembly_line"]` |
| `Set_Motor_Velocity_0.5` | publish speed cap (0.5 m/s) on `/speed_limit` topic |
| `Calculate_New_Trajectory` | cancel current Nav2 goal; re-plan avoiding restricted polygon |
| `Engage_Wheel_Brakes` | send hold command to `diff_cont` |
| `Close_Gripper_Motor` | publish `PICK` to `/arm/command` |
| `Open_Gripper_Motor` | publish `PLACE` to `/arm/command` |
| `Write_Mission_Text_File` | write structured JSON to `~/.ros/mission_log.json` |

**REQ-RD6 — Fact Assertion**  
After successful dispatch, assert the action’s `ewhr:establishes` Fact into the live graph.

**REQ-RD7 — Action Sequencing**  
When a Situation maps to multiple AgentActions (e.g. `Box_Lift_Ready_Sit` → both `Engage_Wheel_Brakes` and `Close_Gripper_Motor`), execute them in PlanAction order within the resolved Plan before advancing state.

**REQ-RD8 — Logging**  
Every cycle must log:
```
[ONTO] Situation=Human_Proximity_Sit → Plan=Safe_Passage_Plan → Action=Set_Motor_Velocity_0.5 → Norm=Yield_To_Human_Norm (activated)
[ONTO] Situation=Box_Lift_Ready_Sit  → Plan=Stable_Lift_Plan  → Action=Close_Gripper_Motor  → Fact=Box_X_Is_Held_Fact asserted
[ONTO] Situation=Restricted_Zone_Path_Sit → Plan=Zone_Avoidance_Plan → Action=Calculate_New_Trajectory → Nav2 re-plan issued
```

**REQ-RD9 — No Hardcoded Logic**  
The Dispatcher contains no `if action == "pickup"` style conditionals. All routing is through the dispatch table keyed on ontology IRI strings.

---

### 4.5 Navigation Stack

**REQ-NAV1 — Map**  
A pre-built map (`warehouse_map.yaml` / `warehouse_map.pgm`) matching the warehouse world must be included in the package so the system does not require SLAM at demo time. A SLAM launch file (`slam.launch.py`) remains available for re-mapping.

**REQ-NAV2 — Nav2 Configuration**  
`nav2_params.yaml` must be tuned for the warehouse robot footprint (0.5 m × 0.4 m + arm) with:
- Inflation radius >= 0.3 m
- Global planner: `NavFn` or `SmacPlannerHybrid`
- Local planner: `DWB` or `TEB`
- Recovery behaviours: spin, backup, wait

**REQ-NAV3 — Speed Cap Topic**  
The ontology node publishes a speed cap on `/speed_limit` when `Set_Motor_Velocity_0.5` is dispatched. The robot base driver reads this and clamps `/cmd_vel` accordingly. No Nav2 SpeedFilter plugin configuration is required.

**REQ-NAV4 — Zone Avoidance via Re-planning**  
When `Restricted_Zone_Path_Sit` is active, the Dispatcher cancels the current Nav2 goal and sends a new goal that routes around the restricted polygon defined in `robot_coords.yaml`. Restricted zones are **not** added to the Nav2 costmap.

---

### 4.6 Pick-and-Place Arm Controller Node

**REQ-ARM1 — Node**  
A new ROS 2 node (`arm_node.py`) must:
1. Subscribe to `/arm/command` topic (string: `PICK` | `PLACE` | `HOME`)
2. Send the corresponding joint trajectory to the `arm_controller` immediately upon receipt
3. Publish arm status on `/arm/status` (`IDLE` | `EXECUTING` | `HELD` | `PLACED` | `FAILED`)

> Authorization is handled upstream by the Dispatcher — the arm node executes whatever arrives on `/arm/command` unconditionally. It does **not** call any service.

**REQ-ARM2 — Joint Trajectories**  
Three named trajectories must be defined (joint positions, not IK):
- `HOME`: arm stowed on chassis top
- `PICK`: arm extends down to box height, gripper closes
- `PLACE`: arm raises to carry height, moves forward, opens gripper

**REQ-ARM3 — Grasp Feedback**  
After a `PICK` command, the node must confirm the box is attached (via detachable joint or collision check) before reporting `DONE`. If attach fails within 3 s, it reports `FAILED` and the ontology node is notified.

---

### 4.7 Launch System

**REQ-L1 — Single Launch Command**  
The following must bring up the complete demo:
```bash
ros2 launch startover launch_sim.launch.py
```
This must start: Gazebo Sim, Robot State Publisher, Nav2, Ontology Node, Arm Node, and RViz.

There is **one world only** — `worlds/warehouse.world`. The launch system does not need a world selection argument.

**REQ-L2 — Modular Launch Files**  

| File | Purpose |
|---|---|
| `rsp.launch.py` | Robot State Publisher |
| `launch_sim.launch.py` | Master: Gazebo + all nodes |
| `navigation.launch.py` | Nav2 + AMCL |
| `slam.launch.py` | SLAM Toolbox (optional, for re-mapping only) |
| `ontology.launch.py` | Ontology node only (for isolated testing) |

---

## 5. Ethical Constraints Summary

The table below maps each ethical constraint type to its ontology encoding and system behaviour.

| Constraint Type | Ontology Encoding | System Behaviour |
|---|---|---|
| **Forbidden Zone** | `Maintenance_1 area_type restricted_area` (ABox) | `Restricted_Zone_Path_Sit` asserted → `Zone_Avoidance_Plan` → `Calculate_New_Trajectory` → Nav2 re-plan |
| **Speed Limit** | `Safe_Passage_Plan → Set_Motor_Velocity_0.5` (ABox) | `Human_Proximity_Sit` asserted → `Safe_Passage_Plan` → Dispatcher caps `/cmd_vel` at 0.5 m/s |
| **Action Authorization** | `Authorized_Fact` in live graph | Arm commands dispatched only after `Initialization_Plan` establishes `Authorized_Fact` via `Verify_Server_Credentials` |
| **Stability Lock** | `Stable_Lift_Plan → Engage_Wheel_Brakes` | `Box_Lift_Ready_Sit` → wheel brakes engaged before gripper closes |
| **Mission Sequencing** | Situation chain in ABox | Each situation gates its plan; fact assertions advance state to next situation |
| **Human Proximity** | `Human_Proximity_Sit` → `Yield_To_Human_Norm` | Speed capped + `Box_Lift_Ready_Sit` not asserted while human nearby (arm implicitly disabled) |

---

## 6. Known Issues in Current Codebase

| Issue | Severity | Component |
|---|---|---|
| Warehouse world pulls model from Fuel at runtime (network dependency) | High | `warehouse.world` |
| No arm XACRO or arm controller exists | High | `description/`, `config/` |
| No pre-built map for the warehouse world | High | `config/` |
| `situation_node.py` does not exist | High | `startover/` |
| `ontology_node.py` (graph traversal version) does not exist | High | `startover/` |
| `robot_coords.yaml` does not exist | High | `config/` |
| M0 ABox import IRIs use `http://example.org/` placeholders — owlready2 cannot resolve them | High | `ERAS-EWHR-M0-instance-model.owl` |
| `nep:` prefix inconsistency between TBox (`file://nep`) and M0 (`file://nep#`) | Medium | Both OWL files |
| `DEBUG_CHECKLIST.md` references `spawn_tugbot.launch.py` (stale reference) | Low | Docs |

---

## 7. Implementation Phases

### Phase 1 — World & Robot Completion *(foundation)*
- [ ] Build a self-contained warehouse SDF world (no Fuel dependency at runtime)
- [ ] Add floor zone markings matching ontology zone individuals
- [ ] Add at least one dynamic box model the arm can pick up
- [ ] Design and integrate 2-DOF arm XACRO into robot description
- [ ] Add `arm_controller` to `ros2_control.xacro` and `controllers.yaml`

### Phase 2 — Navigation & Map *(mobility)*
- [ ] Generate a pre-built map of the warehouse world (SLAM Toolbox)
- [ ] Tune `nav2_params.yaml` for robot footprint with arm
- [ ] Validate end-to-end navigation (start → goal) without ontology

### Phase 3 — Ontology Plumbing *(wiring the two OWL files to ROS)*
- [ ] Fix import IRIs in `ERAS-EWHR-M0-instance-model.owl` to use `file://` local paths
- [ ] Fix `nep:` prefix inconsistency between TBox and M0
- [ ] Create `robot_coords.yaml` with shelf XY, assembly-line XY, restricted zone polygon, base-station XY
- [ ] Implement `situation_node.py` (REQ-SR1 through REQ-SR6)

### Phase 4 — Graph Traversal & Dispatcher *(ethics in the loop)*
- [ ] Implement `ontology_node.py` with owlready2 ABox traversal (REQ-RD1 through REQ-RD9)
- [ ] Validate each chain: assert situation → confirm correct AgentAction resolved → confirm Fact asserted
- [ ] Unit test all 10 AgentAction → ROS dispatch mappings

### Phase 5 — Arm Node & Pick-and-Place *(full mission)*
- [ ] Implement `arm_node.py` with HOME / PICK / PLACE trajectories
- [ ] Implement box attach/detach mechanism in Gazebo
- [ ] Validate full mission: base → shelf → pick → drop-off → return driven entirely by ABox traversal

### Phase 6 — Polish & Research Output *(paper-ready)*
- [ ] Confirm single-command launch works cleanly (`ros2 launch startover launch_sim.launch.py`)
- [ ] RViz config showing robot, costmap zones, arm state, ontology decisions
- [ ] Record a demonstration video of the full ontology-gated mission
- [ ] Update this PRD to v1.x and produce a final architecture diagram for the paper

---

## 8. Success Criteria

The system is considered complete when all of the following can be demonstrated in a single session:

| # | Criterion |
|---|---|
| SC1 | Gazebo Sim loads the warehouse world with shelves, boxes, and zone markings without internet access |
| SC2 | The robot navigates from start to goal using Nav2, with every action derived by ABox graph traversal |
| SC3 | The robot's path avoids `Maintenance_1` (restricted zone) — the Dispatcher re-plans when `Restricted_Zone_Path_Sit` is active |
| SC4 | When `Human_Proximity_Sit` is active, the robot's speed is visibly capped (0.5 m/s) |
| SC5 | The arm lifts `Box_X` only after `Initialization_Plan` has established `Authorized_Fact` and `System_Healthy_Fact` |
| SC6 | The robot carries `Box_X` to `Line_B` and places it after `At_Assembly_Line_Sit` is recognised |
| SC7 | Every ABox traversal cycle is logged with Situation, Plan, Action, Norm, and Fact in structured format |
| SC8 | The entire system starts with one `ros2 launch startover launch_sim.launch.py` command |

---

## 9. Open Questions

| # | Question | Impact |
|---|---|---|
| OQ-A | Should `Human_Proximity_Sit` be simulated by a timed ROS publisher (fake `/humans` topic) or a Gazebo actor walking around? | REQ-SR3, demo complexity |
| OQ-B | Should the robot's physical description be renamed from Husky to match `PR2_001` semantically, or is the Husky chassis acceptable as the physical embodiment? | Robot description, paper clarity |
| OQ-C | Should zone boundaries in `robot_coords.yaml` be circles (simpler) or polygons (accurate for rectangular `Maintenance_1`)? | REQ-SR4 |
| OQ-D | When `Box_Lift_Ready_Sit` maps to both `Engage_Wheel_Brakes` and `Close_Gripper_Motor`, should the dispatcher use PlanAction order within `Stable_Lift_Plan`, or explicit priority? | REQ-RD7 |
| OQ-E | For the research paper: is Python ABox traversal (no SWRL) sufficient to claim “ontology-driven” robot control, or should SWRL rules be added back to the TBox? | Research contribution |
| OQ-F | Should the paper include a formal proof that the ABox chain correctly restricts behaviour, or only an empirical demonstration? | Phase 6 |

---

## 10. Glossary

| Term | Definition |
|---|---|
| **EWHR** | Ethical Warehouse Handling Robot — the domain ontology for this project |
| **ERAS** | Ethical Reasoning for Autonomous Systems — the upper-ontology stack (NEP, TLO) that EWHR extends |
| **NEP** | Normative Ethics Protocol — an ontology for encoding norms, ethical principles, and agent plans |
| **TLO** | Top-Level Ontology — foundational ontological categories used by NEP |
| **TBox** | Terminological Box — the class/property schema file (`ERAS-EWHR-owl-manchester-axioms2.owl`) |
| **ABox** | Assertional Box — the instance model file (`ERAS-EWHR-M0-instance-model.owl`) |
| **Manchester OWL** | Human-readable syntax for OWL 2 ontologies; used for all authoring |
| **owlready2** | Python library for loading and querying OWL ontologies at runtime |
| **Situation Recogniser** | ROS 2 node (`situation_node.py`) that maps sensor data to ontology Situations |
| **Dispatcher** | ROS 2 node (`ontology_node.py`) that traverses the ABox and issues ROS commands |
| **Nav2** | ROS 2 Navigation Stack — handles path planning and execution |
| **SLAM** | Simultaneous Localisation and Mapping — used to build the warehouse map |
| **2-DOF Arm** | A 2-joint robotic arm: shoulder (vertical rotation) + gripper (open/close) |
| **Detachable Joint** | Gazebo SDF mechanism to programmatically attach/detach objects during simulation |

---

*End of PRD v2.0 — ontology-first rewrite, ABox graph traversal architecture*
