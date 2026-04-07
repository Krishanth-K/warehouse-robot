# Warehouse Robot Ontology Control - Project Plan (v2: Restart)

## 1. Project Concept
A modular warehouse automation system where a robot's decision-making is driven by a dynamic OWL ontology (`owlready2`). The system follows a clean, decoupled architecture inspired by `articubot_one`.

---

## 2. Structural Architecture
We will organize the `startover` package with clear separation of concerns:

- `description/`: URDF and XACRO files (robot model, sensors, gazebo plugins). [DONE]
- `launch/`: Modular launch files (`rsp.launch.py`, `sim.launch.py`, `nav.launch.py`). [DONE]
- `config/`: Configuration files (controllers, Nav2 parameters, RViz profiles). [DONE]
- `worlds/`: Gazebo world files (`empty.world`, `warehouse.world`). [DONE]
- `ontology/`: OWL files and the Python logic for the reasoning engine.
- `startover/`: ROS 2 Python nodes (the "Bridge" between ROS and Ontology).

---

## 3. Implementation Phases

### Phase 1: Foundation & Robot Import [DONE]
- [x] **Cleanup**: Wipe existing redundant files in `startover`.
- [x] **Robot Description**: Create a modular A200-like (Husky) description using XACRO.
    - `robot.urdf.xacro`: Main entry point.
    - `robot_core.xacro`: Physical structure (chassis, wheels).
    - `ros2_control.xacro`: Differential drive controllers.
    - `lidar.xacro` & `ultrasonic.xacro`: Sensor definitions.
- [x] **Simulation Launch**: 
    - `rsp.launch.py`: Robot State Publisher.
    - `launch_sim.launch.py`: Spawn robot in Gazebo Sim (Ignition/Modern).
- [x] **Validation**: See the robot in an empty world and visualize sensor data in RViz.

### Phase 2: Sensors & Visualization [DONE]
- [x] **Sensor Activation**: Configure `ros_gz_bridge` to pass LiDAR and Ultrasonic data to ROS 2.
- [x] **RViz Setup**: Create a `view_robot.rviz` config to monitor everything.

### Phase 3: SLAM, Nav2 & Warehouse [IN PROGRESS]
- [ ] **Warehouse Environment**: Import a world with shelves and boxes.
- [ ] **SLAM Implementation**: Generate a map of the warehouse using SLAM Toolbox.
- [ ] **Navigation Stack**: Configure Nav2 for the A200.

### Phase 4: The Ontology "Brain"
- [ ] **Ontology Design**: Create `warehouse.owl` (Robot, Shelf, Box, Cargo).
- [ ] **Ontology Node**: A Python node using `owlready2` that:
    - Subscribes to Robot Pose & Sensor Data.
    - Updates the Ontology (e.g., `robot.is_at = shelf_1`).
    - Reasons about the next task.
    - Publishes Nav2 goals based on logic.

---

## 4. Technical Decisions & Assumptions
1. **Robot**: A200 (Husky) style. Custom XACRO inspired by `articubot_one`.
2. **Simulation**: Gazebo Sim (Modern).
3. **Control**: `ros2_control` with `diff_drive_controller`.
4. **Communication**: `ros_gz_bridge` for all sim-to-ros communication.

---

## 5. Next Steps
1.  **Resolve Gazebo World Path**: Ensure `empty.world` is correctly installed.
2.  **Verify Lidar Visibility**: Confirm red box obstacle is seen in RViz.
3.  **Create Warehouse World**: Move from `empty.world` to a structured environment.
4.  **Install SLAM Toolbox**: Set up mapping.
