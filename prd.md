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

The system operationalises the **EWHR (Ethical Warehouse Handling Robot) Ontology**, an extension of the ERAS stack (NEP · TLO · DPP and related upper ontologies), expressed in **Manchester OWL Syntax**. This ontology encodes norms, situations, agent plans, and ethical principles. At runtime the robot must consult the ontology to decide *what to do* and *whether it is permitted to do so*.

### 1.3 Scope

| In Scope | Out of Scope |
|---|---|
| **Single** Gazebo Sim warehouse world (self-contained SDF, no alternative worlds) | Physical robot hardware |
| Differential-drive robot with a 2-DOF pick-and-place arm | Full 6-DOF manipulation planning (MoveIt2) |
| Ontology-driven navigation (waypoint sequencing + path gating) | Multi-robot coordination |
| Real-time ontology reasoning via `owlready2` (ROS 2 node) | Cloud-based ontology reasoning |
| SLAM-generated or pre-built map + Nav2 stack | SLAM Toolbox tuning beyond baseline |
| Ontology constraints: zone restrictions, speed profiles, action authorization | Human-robot dialogue / natural language commands |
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
+------------------------------------------------------------------------+
|                    GAZEBO SIM (Ignition Harmonic)                      |
|  +------------------------------------------------------------------+  |
|  |   Warehouse World                                                |  |
|  |   - Shelves, aisles, boxes                                       |  |
|  |   - Zone markers (restricted / human-traffic / loading)          |  |
|  |   - LiDAR sensor on robot                                        |  |
|  +------------------------------------------------------------------+  |
+-----------------------------------+------------------------------------+
                                    | ros_gz_bridge
        +---------------------------v------------------------------------+
        |                    ROS 2 (Humble)                              |
        |                                                                |
        |  +-------------+   /odom, /scan       +-------------------+   |
        |  |   Nav2      |<---------------------> |  Ontology Node   |   |
        |  |  Stack      |   /navigate_to_pose   |  (owlready2)     |   |
        |  |  (AMCL +    |<-------------------   |                  |   |
        |  |  BT Nav)    |                       |  Loads:          |   |
        |  +-------------+                       |  EWHR.owl        |   |
        |                                        |  (Manchester OWL)|   |
        |  +-------------+   /arm_joint_cmds     +-------------------+   |
        |  |  Arm        |<-------------------                           |
        |  |  Controller |                                               |
        |  |  (ros2ctrl) |                                               |
        |  +-------------+                                               |
        +----------------------------------------------------------------+
```

### 3.1 Key Modules

| Module | Technology | Status |
|---|---|---|
| Robot description (chassis + wheels) | XACRO / URDF | Done (basic) |
| 2-DOF arm description | XACRO + `ros2_control` | Missing |
| Warehouse world | Gazebo SDF | Placeholder (MovAi Fuel model, network dep.) |
| SLAM map | SLAM Toolbox or pre-built | Missing |
| Nav2 navigation stack | Nav2 Humble | Partially configured |
| Ontology (EWHR, Manchester OWL) | `.owl` file | Exists, incomplete/buggy |
| Ontology reasoning node | Python + owlready2 | Exists, clanky |
| Arm control node | Python + `ros2_control` | Missing |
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
The primary, human-authored ontology file (`EWHR.owl`) must remain in **Manchester OWL Syntax**. An auto-generated RDF/XML translation (`EWHR_integrated.owl`) is used at runtime by `owlready2`. A conversion script (`create_onto.py`) must produce the runtime file deterministically.

**REQ-O2 — Zone Restrictions**  
The ontology must encode zone boundaries with at minimum position and radius:
```
Individual: RestrictedZone1
    Types: WarehouseArea
    Facts: hasAreaType restricted_area,
           hasX "2.0"^^xsd:decimal,
           hasY "2.0"^^xsd:decimal,
           hasRadius "1.5"^^xsd:decimal
```
The reasoning engine must prevent the robot from entering any individual of type `restricted_area` unless `Authorized_Fact` is asserted.

**REQ-O3 — Speed Profiles (Situational Speed Constraints)**  
The ontology must encode a `SpeedConstraint` class or similar that maps a `Situation` to a maximum velocity:
```
Individual: HumanProximitySpeedCap
    Types: SpeedConstraint
    Facts: appliesInSituation Human_Proximity_Sit,
           hasMaxSpeed "0.3"^^xsd:decimal
```
The reasoning engine must publish a velocity cap to Nav2 when this situation is active.

**REQ-O4 — Action Authorization (Pick-and-Place)**  
Before the robot arm is commanded to pick up a box, the ontology must verify:
- Robot is at a `loading_zone` waypoint (`robot.is_at = LoadingZone`)
- `Authorized_Fact` is asserted for the current task
- No `restricted_area` is within the robot's immediate vicinity

Only when all conditions are met does the reasoning engine publish arm commands.

**REQ-O5 — Mission Sequencing**  
The ontology must encode the full pick-and-place mission as ordered `Waypoint` individuals:
1. Base station → Shelf pickup point (navigate)
2. At shelf → Pick up box (arm action, ontology-gated)
3. Shelf → Assembly line drop-off (navigate while holding box)
4. At assembly line → Drop box (arm action, ontology-gated)
5. Assembly line → Base station (return)

**REQ-O6 — Extensibility**  
The ontology must be structured so that new constraint types (e.g., noise limits, time-window restrictions) can be added as new OWL classes without modifying the reasoning engine's core logic.

---

### 4.4 Ontology Reasoning Node

**REQ-N1 — Load and Parse**  
On startup, the node loads `EWHR_integrated.owl` via `owlready2` and validates that all required classes and individuals are present. If loading fails, the node shuts down with a clear error.

**REQ-N2 — Semantic State Update**  
Every time `/odom` is received, the node:
1. Computes the robot's nearest ontology waypoint (within 1 m threshold)
2. Updates `robot.is_at` in the live ontology graph
3. Checks active situations (proximity to zones, speed constraints)

**REQ-N3 — Reasoning Cycle**  
On a 5-second timer, the node:
1. Runs `owlready2` HermiT/Pellet reasoning (or hand-coded SPARQL-style queries as a fallback)
2. Determines the next permitted action based on current situation and mission state
3. Publishes the appropriate Nav2 goal or arm command

**REQ-N4 — Zone Avoidance Integration**  
The node must publish a costmap layer topic or use the Nav2 `CostmapFilter` interface to inflate restricted zones dynamically from ontology data, so Nav2's planner inherently avoids them.

**REQ-N5 — Speed Constraint Enforcement**  
When `Human_Proximity_Sit` or equivalent is active, the node publishes to `/speed_limit` (or equivalent Nav2 speed filter topic) to cap robot velocity.

**REQ-N6 — Action Authorization Gate**  
The node exposes a ROS 2 service `/ontology/authorize_action` accepting an action name and returning `bool authorized`. The arm control node must call this service before executing any pick-or-place motion.

**REQ-N7 — Logging**  
Every ontology-level decision (situation detected, action authorized/denied, waypoint reached) must be logged in a structured format, e.g.:
```
[ONTO] Situation=Human_Proximity_Sit → SpeedCap=0.3 m/s
[ONTO] Action=Pickup_Target @ LoadingZone → AUTHORIZED
[ONTO] Zone=RestrictedZone1 → BLOCKED (no Authorized_Fact)
```

**REQ-N8 — No Hardcoded Coordinates**  
All waypoint coordinates and zone boundaries must be read from the ontology at runtime. No coordinates are to be hardcoded in the Python node.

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

**REQ-NAV3 — Speed Filter Plugin**  
Nav2's `SpeedFilter` costmap plugin must be configured and wired to the speed topic published by the ontology node (REQ-N5).

**REQ-NAV4 — Costmap Zones**  
Restricted zones from the ontology must appear as lethal obstacles in the costmap (REQ-N4), preventing the global planner from routing through them.

---

### 4.6 Pick-and-Place Arm Controller Node

**REQ-ARM1 — Node**  
A new ROS 2 node (`arm_node.py`) must:
1. Subscribe to a `/arm/command` topic (string: `PICK` | `PLACE` | `HOME`)
2. Before executing, call `/ontology/authorize_action` service
3. If authorized, send a joint trajectory to the `arm_controller`
4. Publish arm status on `/arm/status` (`IDLE` | `EXECUTING` | `DONE` | `DENIED`)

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

| Constraint Type | Ontology Class / Property | System Behaviour |
|---|---|---|
| **Forbidden Zone** | `AreaType: restricted_area` | Lethal costmap inflation; Nav2 re-routes |
| **Speed Limit** | `SpeedConstraint` → `hasMaxSpeed` | Nav2 SpeedFilter activated |
| **Action Authorization** | `Authorized_Fact` assertion | Arm action blocked until fact is true |
| **Holding State** | `Holding_Box_Sit` | Robot moves slower; drop-off location locked |
| **Mission Sequencing** | `Waypoint.hasOrder` | Next goal only issued after current is complete |
| **Human Proximity** | `Human_Proximity_Sit` | Speed capped; arm disabled |

---

## 6. Known Issues in Current Codebase

| Issue | Severity | Component |
|---|---|---|
| Warehouse world pulls MovAi model from Fuel at runtime (network dependency) | High | `warehouse.world` |
| Ontology node uses a hardcoded venv path for owlready2 | High | `ontology_node.py` |
| No arm XACRO or arm controller exists | High | `description/`, `config/` |
| `InboundWaypoint1` and `InboundWaypoint2` have identical coordinates | Medium | `EWHR_integrated.owl` |
| Zone restrictions defined in ontology but not wired to Nav2 costmap | High | `ontology_node.py` |
| Speed constraints defined but never published to Nav2 | High | `ontology_node.py` |
| No `/ontology/authorize_action` service exists | High | `ontology_node.py` |
| No pre-built map for the warehouse world | High | `config/` |
| `DEBUG_CHECKLIST.md` references `spawn_tugbot.launch.py` (stale reference) | Low | Docs |
| Manchester-format `EWHR.owl` is not auto-converted; runtime OWL may diverge from source | Medium | `ontology/` |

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
- [ ] Wire Nav2 `SpeedFilter` plugin to a ROS topic
- [ ] Validate end-to-end navigation (start → goal) without ontology

### Phase 3 — Ontology Refactor *(ethics engine)*
- [ ] Fix `InboundWaypoint` coordinate duplication in `EWHR_integrated.owl`
- [ ] Add `SpeedConstraint` class and individuals to `EWHR.owl`
- [ ] Add `hasRadius` to `WarehouseArea` for zone inflation
- [ ] Implement `create_onto.py` deterministic conversion from Manchester to RDF/XML
- [ ] Refactor `ontology_node.py` to remove hardcoded venv path (use package resources)

### Phase 4 — Ontology-Nav2 Integration *(ethics in the loop)*
- [ ] Implement REQ-N4: publish lethal costmap obstacles for restricted zones
- [ ] Implement REQ-N5: publish speed cap when `Human_Proximity_Sit` is active
- [ ] Implement REQ-N6: expose `/ontology/authorize_action` service

### Phase 5 — Arm Node & Pick-and-Place *(full mission)*
- [ ] Implement `arm_node.py` with HOME / PICK / PLACE trajectories
- [ ] Implement box attach/detach mechanism in Gazebo
- [ ] Wire arm node to ontology authorization service
- [ ] Validate full mission: base → shelf → pick → drop-off → return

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
| SC2 | The robot navigates from a specified start to a goal using Nav2, with the path planned and authorised by the ontology |
| SC3 | The robot's path does not enter any `restricted_area` zone — Nav2 routes around them because the ontology inflates the costmap |
| SC4 | When `Human_Proximity_Sit` is active, the robot's max speed is visibly reduced |
| SC5 | The arm lifts a box from a shelf waypoint only after the ontology authorises the action |
| SC6 | The robot carries the box to the drop-off zone and places it, again only after ontology authorisation |
| SC7 | All ontology decisions (blocked, authorised, speed-capped) appear in the console log in structured format |
| SC8 | The entire system starts with one `ros2 launch` command |

---

## 9. Open Questions

| # | Question | Impact |
|---|---|---|
| OQ1 | Should zone boundaries be polygons (more accurate) or circles (`hasRadius`) in the ontology? | REQ-O2, REQ-N4 |
| OQ2 | Should human proximity be simulated by a ROS topic (e.g., a fake `/humans` publisher) or by a fixed ontology situation for the demo? | REQ-N3, REQ-O3 |
| OQ3 | Do we need the Manchester-format `EWHR.owl` to be directly loadable by `owlready2`, or is the RDF/XML `EWHR_integrated.owl` the permanent runtime file? | REQ-O1 |
| OQ4 | Is SWRL (Semantic Web Rule Language) acceptable for encoding ethical rules, or must all logic be in OWL axioms? | REQ-O2 to REQ-O4 |
| OQ5 | Should the paper include a formal proof that the ontology correctly restricts robot behaviour, or only an empirical simulation demonstration? | Phase 6 |

---

## 10. Glossary

| Term | Definition |
|---|---|
| **EWHR** | Ethical Warehouse Handling Robot — the domain ontology for this project |
| **ERAS** | Ethical Reasoning for Autonomous Systems — the upper-ontology stack (NEP, TLO, DPP) that EWHR extends |
| **NEP** | Normative Ethics Protocol — an ontology for encoding norms, ethical principles, and agent plans |
| **TLO** | Top-Level Ontology — foundational ontological categories used by NEP |
| **DPP** | Dilemma Prioritisation Principle — handles norm conflicts within ERAS |
| **Manchester OWL** | Human-readable syntax for OWL 2 ontologies; used for authoring `EWHR.owl` |
| **owlready2** | Python library for loading and querying OWL ontologies at runtime |
| **Nav2** | ROS 2 Navigation Stack — handles path planning and execution |
| **SLAM** | Simultaneous Localisation and Mapping — used to build the warehouse map |
| **2-DOF Arm** | A 2-joint robotic arm: shoulder (vertical rotation) + gripper (open/close) |
| **Costmap Layer** | Nav2 component that represents traversability of the environment |
| **SpeedFilter** | Nav2 plugin that caps robot velocity in defined areas |
| **Detachable Joint** | Gazebo SDF mechanism to programmatically attach/detach objects during simulation |

---

*End of PRD v1.1 — corrected to single warehouse world*
