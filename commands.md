# TurtleBot3 Simulation: Running Commands & Launch Methods

This document details the build, launch, and control commands for both the **Custom Self-Contained Simulation** (integrated directly into the `startover` package) and the **Original/Official TurtleBot3 Simulation** (using `turtlebot3_gazebo`).

---

## 1. Custom Self-Contained Simulation (`startover` Package)

This configuration spawns the **TurtleBot3 Burger** model inside your custom warehouse world (`worlds/warehouse.world`) using localized SDF descriptions, robot state publishers, and bridges without invoking any external launch files from `turtlebot3_gazebo`. 

**In this configuration, RViz and the simulation are set up to start together automatically.**

### A. Automatic Build & Launch (Makefile)
The easiest way to build and start the simulation and RViz together:
```bash
# Force model type environment variable
export TURTLEBOT3_MODEL=burger

# Build and start simulation + RViz
make
```

To run individual targets defined in the `Makefile`:
```bash
make build  # Rebuild workspace packages
make sim    # Start Gazebo sim server/client (with RViz included)
make rviz   # Start RViz visualizer only
```

### B. Manual Multi-Terminal Guide (Step-by-Step)
If you want to run each node manually in separate terminals:

#### **Terminal 1: Combined Simulation & RViz Bringup**
Starts the simulator world, loads the custom robot, parameter bridges, and opens the RViz window:
```bash
# 1. Open Terminal 1 and navigate to project
cd ~/Desktop/warehouse-robot

# 2. Set model, source workspace, and launch simulation
export TURTLEBOT3_MODEL=burger
source install/setup.bash
ros2 launch startover launch_sim.launch.py
```
*(Leave this terminal running in the background).*

#### **Terminal 2: Robot Control (Teleop Keyboard)**
Used to capture your keystrokes to drive the robot around:
```bash
# 1. Open Terminal 2
# 2. Sourced globally to ensure keyboard driver loads correctly
export TURTLEBOT3_MODEL=burger
source /opt/ros/jazzy/setup.bash
ros2 run turtlebot3_teleop teleop_keyboard
```
*(Keep this window focused when you want to use the `W`, `A`, `S`, `D` keys to drive the robot).*

#### **Terminal 3: SLAM Mapping (Cartographer)**
Starts the SLAM node to map your warehouse world:
```bash
# 1. Open Terminal 3 and navigate to project
cd ~/Desktop/warehouse-robot

# 2. Set model, source workspace, and launch Cartographer mapping
export TURTLEBOT3_MODEL=burger
source install/setup.bash
ros2 launch turtlebot3_cartographer cartographer.launch.py use_sim_time:=true
```

To save the completed map after driving around, run this command in **Terminal 3** (or a new Terminal 4):
```bash
ros2 run nav2_map_server map_saver_cli -f ~/Desktop/warehouse_map
```

#### **Terminal 4: Navigation (Navigation2)**
Run this terminal when you want to use autonomous navigation instead of SLAM mapping (ensure SLAM nodes in Terminal 3 are closed first).
```bash
# 1. Open Terminal 4 and navigate to project
cd ~/Desktop/warehouse-robot

# 2. Set model, source workspace, and launch Nav2 using your saved map
export TURTLEBOT3_MODEL=burger
source install/setup.bash
ros2 launch turtlebot3_navigation2 navigation2.launch.py use_sim_time:=true map:=/home/jaikrrishs/Desktop/warehouse_map.yaml
```

---

## 2. Original / Official Simulation (`turtlebot3_gazebo`)

This configuration uses the official launch methods from the `turtlebot3_gazebo` and `turtlebot3_bringup` packages (built from the cloned sources).

### A. Simulation (Spawns Burger in Default TurtleBot3 World)
```bash
export TURTLEBOT3_MODEL=burger
source install/setup.bash
ros2 launch turtlebot3_gazebo turtlebot3_world.launch.py
```

### B. RViz Visualizer (Official Configuration)
```bash
export TURTLEBOT3_MODEL=burger
source install/setup.bash
ros2 launch turtlebot3_bringup rviz2.launch.py
```

### C. Teleop Keyboard Control
```bash
export TURTLEBOT3_MODEL=burger
source install/setup.bash
ros2 run turtlebot3_teleop teleop_keyboard
```
