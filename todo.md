# TODO — Ethics-Integrated Warehouse Robot Simulation
> Reference: `prd.md` | Track status: `[ ]` open · `[/]` in progress · `[x]` done

---

## Phase 1 — World & Robot Foundation

> **Goal:** A working Gazebo Sim scene with the correct robot (arm included) that loads offline.

### 1.1 Warehouse World (SDF)
- [ ] **Remove the Fuel network dependency** — replace the MovAi `<include uri="https://...">` in `worlds/warehouse.world` with a locally-defined SDF world
- [ ] **Build warehouse geometry** — 6+ shelf units in 2–3 aisles, concrete-textured floor, bounding walls
- [ ] **Add overhead lighting** — point or spot lights above each aisle
- [ ] **Add zone floor markings** — coloured plane visuals for each zone type:
  - Yellow stripes → `human_traffic_area`
  - Red tiles → `restricted_area`
  - Green marker → `loading_zone`
- [ ] **Add a pickable box model** — at least one dynamic (non-static) box at the shelf pickup waypoint, sized to match the arm gripper

### 1.2 Robot Description — Arm
- [ ] **Create `description/arm.xacro`** — 2-DOF arm:
  - `shoulder_joint` (revolute, 0–90°, vertical lift)
  - `gripper_joint` (revolute or prismatic, open/close)
  - Visual + collision geometry for each link
  - Inertia macros applied to each link
- [ ] **Include arm in `robot.urdf.xacro`** — `<xacro:include>` the new arm file
- [ ] **Mount arm on chassis** — fixed parent joint attaching arm base to chassis top
- [ ] **Verify URDF** — `check_urdf` passes with no errors

### 1.3 ros2_control — Arm Controllers
- [ ] **Add arm joints to `ros2_control.xacro`** — `<joint>` entries for `shoulder_joint` and `gripper_joint`
- [ ] **Add `arm_controller` to `config/controllers.yaml`** — use `joint_trajectory_controller` with both arm joints
- [ ] **Add `arm_controller` spawner to `launch_sim.launch.py`** — delayed after spawn, same pattern as `diff_cont`

### 1.4 Validation Checkpoint ✓
- [ ] `ros2 launch startover launch_sim.launch.py` → Gazebo loads the warehouse offline
- [ ] Robot appears with arm visible in both Gazebo and RViz
- [ ] `ros2 topic list` shows `/arm_controller/...` topics
- [ ] Manually send a joint goal → arm moves

---

## Phase 2 — Navigation & Map

> **Goal:** Robot navigates reliably from start to goal using Nav2 with a pre-built map.

### 2.1 Map Generation
- [ ] **Launch SLAM** — `ros2 launch startover slam.launch.py` in the warehouse world
- [ ] **Drive the robot** — teleoperate through every aisle to cover the full map
- [ ] **Save the map** — `ros2 run nav2_map_server map_saver_cli -f config/warehouse_map`
- [ ] **Commit map files** — `config/warehouse_map.yaml` + `config/warehouse_map.pgm`

### 2.2 Nav2 Configuration
- [ ] **Update `config/nav2_params.yaml`**:
  - Robot footprint polygon matching chassis + arm footprint (~0.6 m × 0.4 m)
  - Inflation radius ≥ 0.3 m
  - Global planner: `NavFn` or `SmacPlannerHybrid`
  - Local planner: `DWB` or `TEB`
  - Recovery behaviours: spin → backup → wait → clear costmap
- [ ] **Enable `SpeedFilter` costmap plugin** — configure topic as `/speed_limit`, set default max speed 1.0 m/s
- [ ] **Configure `navigation.launch.py`** to load the pre-built map by default

### 2.3 Validation Checkpoint ✓
- [ ] Robot localises correctly on first launch (AMCL converges within 10 s)
- [ ] Nav2 sends robot from base station to loading zone without ontology
- [ ] Robot does not clip shelves (inflation radius working)
- [ ] `ros2 topic echo /speed_limit` is available

---

## Phase 3 — Ontology Refactor

> **Goal:** The EWHR ontology is clean, complete, and loadable without any machine-specific hacks.

### 3.1 Fix Existing Ontology Bugs
- [ ] **Fix duplicate waypoint coordinates** — `InboundWaypoint1` and `InboundWaypoint2` have the same `hasX`/`hasY`; assign correct distinct positions
- [ ] **Align all waypoint coordinates** to the final warehouse world coordinate frame (cross-reference with map)

### 3.2 Extend EWHR Ontology (`ontology/EWHR.owl` — Manchester format)
- [ ] **Add `hasRadius` data property** to `WarehouseArea` (zone inflation radius in metres)
- [ ] **Add `SpeedConstraint` class** with properties:
  - `appliesInSituation` (ObjectProperty → `Situation`)
  - `hasMaxSpeed` (DataProperty → `xsd:decimal`)
- [ ] **Add `SpeedConstraint` individuals** — one per situational speed limit (e.g., `HumanProximitySpeedCap`, `HoldingBoxSpeedCap`)
- [ ] **Add `hasRadius` to zone individuals** — `RestrictedZone1`, any others
- [ ] **Add `loading_zone` area type and individual** — matching the loading zone world position

### 3.3 Conversion Pipeline
- [ ] **Implement `ontology/create_onto.py`** — deterministically converts `EWHR.owl` (Manchester) to `EWHR_integrated.owl` (RDF/XML) using `owlready2` or `robot-framework`; must be idempotent
- [ ] **Add a `Makefile` target** — `make ontology` runs the conversion and validates the output loads cleanly

### 3.4 Fix `ontology_node.py` Portability
- [x] **Remove hardcoded venv path** (`/home/krish/.pyenv/...`) — use `ament_index` or standard `sys.path` resolution
- [ ] **Validate required classes/individuals on startup** — log a clear error and shut down if any are missing
- [ ] **Read zone radius from ontology** — use `hasRadius` property instead of any hardcoded value

### 3.5 Validation Checkpoint ✓
- [ ] `make ontology` produces a fresh `EWHR_integrated.owl` that matches the Manchester source
- [ ] `ros2 run startover ontology_node` starts without errors on a clean machine (no venv path needed)
- [ ] Node logs all waypoints and zones on startup with correct coordinates

---

## Phase 4 — Ontology–Nav2 Integration (Ethics in the Loop)

> **Goal:** The ontology actively constrains what Nav2 can do — restricted zones are lethal obstacles, speed caps are enforced.

### 4.1 Restricted Zone → Costmap (REQ-N4)
- [ ] **Publish zone obstacles** — on startup the ontology node publishes all `restricted_area` individuals as `nav2_msgs/OccupancyGrid` patches or uses the `CostmapFilter` keepout zone feature
- [ ] **Verify Nav2 sees them** — restricted zones appear as red in the RViz costmap display
- [ ] **Verify re-routing** — give a goal that would route through a restricted zone; Nav2 must find an alternate path

### 4.2 Speed Constraints → Nav2 SpeedFilter (REQ-N5)
- [ ] **Publish `/speed_limit`** — when a `SpeedConstraint`-linked situation becomes active, publish the `hasMaxSpeed` value to `/speed_limit` (type: `std_msgs/Float32` or Nav2's `SpeedLimit.msg`)
- [ ] **Test** — activate `Human_Proximity_Sit` manually via a ROS topic; confirm the robot slows down

### 4.3 Action Authorization Service (REQ-N6)
- [ ] **Define service interface** — create `srv/AuthorizeAction.srv`:
  ```
  string action_name
  ---
  bool authorized
  string reason
  ```
- [ ] **Implement `/ontology/authorize_action`** service in `ontology_node.py` — checks active situations and facts before approving
- [ ] **Log the decision** — `[ONTO] Action=<name> → AUTHORIZED / DENIED (<reason>)`

### 4.4 Validation Checkpoint ✓
- [ ] RViz shows restricted zone as impassable (lethal cost)
- [ ] Nav2 successfully re-routes around restricted zone
- [ ] `ros2 service call /ontology/authorize_action` returns correct `authorized` flag
- [ ] Speed visibly drops when `Human_Proximity_Sit` is forced active

---

## Phase 5 — Arm Node & Full Pick-and-Place Mission

> **Goal:** The robot executes the complete ethical mission end-to-end, with the arm gated by the ontology.

### 5.1 Arm Node (`startover/arm_node.py`)
- [ ] **Create `arm_node.py`** — subscribes to `/arm/command` (string: `PICK` | `PLACE` | `HOME`)
- [ ] **Before every motion, call `/ontology/authorize_action`** — if denied, publish `DENIED` on `/arm/status` and abort
- [ ] **Define three joint trajectories**:
  - `HOME` — arm stowed (shoulder=0°, gripper=open)
  - `PICK` — shoulder lowers arm to box height, gripper closes
  - `PLACE` — shoulder raises, gripper opens, shoulder returns to HOME
- [ ] **Send trajectories** via `JointTrajectory` action to `arm_controller`
- [ ] **Publish status** on `/arm/status` (`IDLE` | `EXECUTING` | `DONE` | `FAILED` | `DENIED`)
- [ ] **Register `arm_node` executable** in `setup.py`

### 5.2 Box Grasp Simulation
- [ ] **Implement attach/detach** — use `gz-sim-detachable-joint-system` plugin or a service call to parent the box to the gripper link at PICK time and de-parent at PLACE time
- [ ] **Confirm grasp** — arm node waits up to 3 s for attach confirmation; reports `FAILED` if none

### 5.3 Full Mission Sequencing in Ontology Node
- [ ] **Integrate arm commands into mission state machine** — after arriving at pickup waypoint, publish `PICK` to `/arm/command` and wait for `DONE`
- [ ] **Update ontology state** — assert `Holding_Box_Sit` after PICK, retract after PLACE
- [ ] **Gate drop-off navigation** — robot must not navigate to assembly line until `Holding_Box_Sit` is asserted
- [ ] **Return to base** — after PLACE, navigate back to base station and assert `Mission_Complete_Sit`

### 5.4 Launch Integration
- [ ] **Add `arm_node` to `launch_sim.launch.py`**
- [ ] **Add `ontology.launch.py`** — standalone launch for testing the ontology node alone

### 5.5 Validation Checkpoint ✓
- [ ] Full mission runs without manual intervention: base → shelf → PICK → assembly line → PLACE → base
- [ ] Arm does not move if ontology denies the action
- [ ] Box visually moves with the robot during transit
- [ ] `Mission_Complete_Sit` is logged at the end

---

## Phase 6 — Polish & Research Output

> **Goal:** Demo-ready, reproducible, paper-quality artefacts.

### 6.1 Single Launch Verification
- [ ] Clean build on a fresh terminal: `colcon build --packages-select startover && source install/setup.bash`
- [ ] `ros2 launch startover launch_sim.launch.py` brings up everything in one command

### 6.2 RViz Configuration
- [ ] **Update/create `config/demo.rviz`** with panels for:
  - Robot model
  - Global + local costmap (zones visible)
  - LiDAR scan
  - Nav2 path
  - TF tree
- [ ] Add a text marker or annotation showing the current ontology situation and last decision

### 6.3 Documentation
- [ ] Update `prd.md` to reflect any changes made during implementation
- [ ] Write a concise `README.md`:
  - Prerequisites (ROS 2 Humble, dependencies)
  - Build instructions
  - How to run
  - How to re-map (SLAM)
  - How to extend the ontology

### 6.4 Research Artefacts
- [ ] Record a demo video: full mission with ontology log visible in a terminal split
- [ ] Export a final architecture diagram (Mermaid or draw.io)
- [ ] Produce an ontology visualisation (Protégé screenshot or `onto-graph` export)

---

## Backlog / Deferred

> Items identified but not required for the initial paper submission.

- [ ] Polygon zone boundaries (more accurate than circle radius) — OQ1
- [ ] Live human detection via `/humans` topic to trigger `Human_Proximity_Sit` dynamically — OQ2
- [ ] SWRL rules for ethical reasoning instead of hand-coded Python — OQ4
- [ ] Formal proof of ontology constraint correctness — OQ5
- [ ] Multi-box mission (pick multiple boxes in sequence)
- [ ] Noise limit or time-window constraint types in the ontology

