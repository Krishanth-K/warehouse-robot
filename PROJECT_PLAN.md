# Warehouse Robot Ontology Control - Project Plan (v2: Restart)

## 1. Project Concept
A modular warehouse automation system where a robot's decision-making is driven by a dynamic OWL ontology (`owlready2`). The system follows a clean, decoupled architecture inspired by `articubot_one`.

---

## 2. Structural Architecture
We will organize the `startover` package with clear separation of concerns:

- `description/`: URDF and XACRO files (robot model, sensors, gazebo plugins).
- `launch/`: Modular launch files (`rsp.launch.py`, `sim.launch.py`, `nav.launch.py`).
- `config/`: Configuration files (controllers, Nav2 parameters, RViz profiles).
- `worlds/`: Gazebo world files (`empty.world`, `warehouse.world`).
- `ontology/`: OWL files and the Python logic for the reasoning engine.
- `startover/`: ROS 2 Python nodes (the "Bridge" between ROS and Ontology).

---

## 3. Implementation Phases

### Phase 1: Foundation & Robot Import
- [ ] **Cleanup**: Wipe existing redundant files in `startover`.
- [ ] **Robot Description**: Create a modular A200-like (Husky) description using XACRO.
    - `robot.urdf.xacro`: Main entry point.
    - `robot_core.xacro`: Physical structure (chassis, wheels).
    - `ros2_control.xacro`: Differential drive controllers.
    - `lidar.xacro` & `ultrasonic.xacro`: Sensor definitions.
- [ ] **Simulation Launch**: 
    - `rsp.launch.py`: Robot State Publisher.
    - `launch_sim.launch.py`: Spawn robot in Gazebo Sim (Ignition/Modern).
- [ ] **Validation**: See the robot in an empty world and visualize sensor data in RViz.

### Phase 2: Sensors & Visualization
- [ ] **Sensor Activation**: Configure `ros_gz_bridge` to pass LiDAR and Ultrasonic data to ROS 2.
- [ ] **RViz Setup**: Create a `view_robot.rviz` config to monitor everything.

### Phase 3: SLAM, Nav2 & Warehouse
- [ ] **Warehouse Environment**: Import a world with shelves and boxes.
- [ ] **SLAM Toolbox**: Generate a map of the warehouse.
- [ ] **Nav2**: Configure the navigation stack for the A200.

### Phase 4: The Ontology "Brain"
- [ ] **Ontology Design**: Create `warehouse.owl` (Robot, Shelf, Box, Cargo).
- [ ] **Ontology Node**: A Python node using `owlready2` that:
    - Subscribes to Robot Pose & Sensor Data.
    - Updates the Ontology (e.g., `robot.is_at = shelf_1`).
    - Reasons about the next task.
    - Publishes Nav2 goals based on logic.

---

## 4. Technical Decisions & Assumptions
1. **Robot**: A200 (Husky) style. I will create a custom XACRO inspired by the clean structure of `articubot_one`.
2. **Simulation**: Gazebo Sim (modern version, likely Harmonic or Garden depending on your ROS distro).
3. **Control**: `ros2_control` with `diff_drive_controller`.
4. **Communication**: `ros_gz_bridge` for all sim-to-ros communication.

---

## 5. First Task: "The Clean Slate"
1. Delete `models/`, `config/*.yaml`, `launch/*.py` that are currently cluttered.
2. Initialize `description/`, `launch/`, `config/` directories.
3. Create the basic `robot.urdf.xacro`.
