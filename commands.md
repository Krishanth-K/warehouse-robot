# TurtleBot3 Simulation: Running Commands & Launch Methods

This document details the build, launch, and control commands for the **Custom Self-Contained Simulation** (integrated directly into the `startover` package).

---

## 1. Custom Self-Contained Simulation (`startover` Package)

This configuration spawns the **TurtleBot3 Burger** model inside the custom warehouse world (`worlds/warehouse.world`) using localized SDF descriptions, robot state publishers, and ROS-Gazebo bridges.

### A. Build

```bash
export TURTLEBOT3_MODEL=burger
colcon build --packages-select startover --symlink-install
source install/setup.bash
```

Or simply:
```bash
make build
```

---

## 2. SLAM Mapping (Building a New Map)

Use this workflow to create or rebuild the warehouse map by teleoperating the robot.

> ⚠️ **Important:** Run terminals in this order. Kill Cartographer *before* restarting Gazebo to avoid sim-clock crash.

### Terminal 1 — Simulation
```bash
export TURTLEBOT3_MODEL=burger
source install/setup.bash
ros2 launch startover launch_sim.launch.py
```
Wait for: `Entity creation successful`

### Terminal 2 — Custom Cartographer SLAM (Optimized for Warehouse)
```bash
export TURTLEBOT3_MODEL=burger
source install/setup.bash
ros2 launch startover slam.launch.py
```

### Terminal 3 — Teleop Keyboard (drive to map the environment)
```bash
export TURTLEBOT3_MODEL=burger
source /opt/ros/jazzy/setup.bash
ros2 run turtlebot3_teleop teleop_keyboard
```
> Keep this terminal **focused** when driving with `W`, `A`, `S`, `D` keys.

### Save the Map (run in any free terminal after mapping is complete)
```bash
ros2 run nav2_map_server map_saver_cli -f ~/Desktop/warehouse_map
```
This saves:
- `~/Desktop/warehouse_map.yaml` — map metadata
- `~/Desktop/warehouse_map.pgm` — map image

> After saving, press **Ctrl+C** in Terminal 2 (Cartographer) **first**, then Ctrl+C in Terminal 1 (Gazebo).

---

## 3. Autonomous Navigation (Using a Saved Map)

Use this workflow to localize the robot and send autonomous navigation goals.

> ⚠️ **Important:** Start Gazebo first, wait for it to be fully up, then launch Nav2.

### Terminal 1 — Simulation
```bash
export TURTLEBOT3_MODEL=burger
source install/setup.bash
ros2 launch startover launch_sim.launch.py
```
Wait for: `Entity creation successful`

### Terminal 2 — Nav2 + Navigation RViz
```bash
export TURTLEBOT3_MODEL=burger
source install/setup.bash
ros2 launch startover navigation.launch.py
```
Wait for: `Managed nodes are active` + `Creating bond timer...`

This opens a **Nav2 RViz window** with:
- 🗺️ Loaded warehouse map
- 🤖 Robot model with correct TF localization
- 📡 LiDAR scan overlay
- 🎯 `2D Pose Estimate` — click to correct robot's initial position if needed
- 🏁 `Nav2 Goal` — click on map to send navigation goals

#### Optional: launch Nav2 without RViz
```bash
ros2 launch startover navigation.launch.py use_rviz:=false
```

---

## 4. Teleop Only (Manual Driving without SLAM or Nav2)

```bash
export TURTLEBOT3_MODEL=burger
source /opt/ros/jazzy/setup.bash
ros2 run turtlebot3_teleop teleop_keyboard
```

---

## 5. Cleanup (Kill All Simulation Processes)

Run this when switching between workflows or if processes get stuck:

```bash
killall -9 gz rviz2 parameter_bridge robot_state_publisher ruby python3 component_container_isolated cartographer_node cartographer_occupancy_grid_node 2>/dev/null; sleep 2
```

---

## 6. Key Notes

| Topic | Detail |
|---|---|
| Nav2 launch file | Always use `startover navigation.launch.py`, **not** `turtlebot3_navigation2 navigation2.launch.py` |
| AMCL initial pose | Auto-set to `(0, 0, 0)` on startup via `set_initial_pose: true` in `config/nav2_params.yaml` |
| Map location | `~/Desktop/warehouse_map.yaml` + `~/Desktop/warehouse_map.pgm` |
| Custom LiDAR config | Increased to 12.0m range and 10Hz to handle large 22x38m warehouse space (in `model.sdf` + `warehouse_cartographer.lua`) |
| Custom Nav2 Speed | Increased MPPI limits to 1.5 m/s max velocity (in `config/nav2_params.yaml`) |
| Clock jump crash | Always kill Cartographer **before** restarting Gazebo |
| Exit code 137 | Gazebo killed by OOM — close other heavy apps, never run Cartographer + Nav2 simultaneously |
| Nav2 RViz config | `/opt/ros/jazzy/share/nav2_bringup/rviz/nav2_default_view.rviz` |
