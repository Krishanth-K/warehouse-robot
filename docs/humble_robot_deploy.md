# PC (Jazzy) → robot (Humble): how the code gets to the robot

For humans and AI agents. **Read this before touching launch files, Nav2 config, or the robot.**

## The setup
| | PC | Robot (Raspberry Pi 4, TurtleBot3 Burger) |
|---|---|---|
| OS / ROS | Ubuntu 24.04, **ROS 2 Jazzy** | Ubuntu 22.04, **ROS 2 Humble** (not changeable: no reflashing) |
| Used for | development, Gazebo simulation, tests | the real robot: driver, Nav2, ontology nodes |
| Address | – | `ubuntu@10.187.40.102` (changes with the Wi-Fi; password is the Ubuntu default) |

The two machines **never talk to each other over ROS** (Jazzy and Humble are not
compatible on one network). The robot runs the whole stack itself. Only the logic moves
across: Python in `startover/`, the ontology, and launch/config files.

## Everyday command (the only one you need)
```
make deploy                              # from the repo on the PC
make deploy ROBOT_HOST=ubuntu@<new-ip>   # if the robot's address changed
```
It builds the merged ontology on the PC (the robot has no Java), copies the project to
`~/startover_ws/src/startover` on the robot, applies the Humble files, and runs
`colcon build` there. The password is asked once. It does not start or stop anything on
the robot, so restart the nodes there afterwards. Implementation: `scripts/deploy_robot.sh`.

## What is different on Humble (and how one codebase handles it)
- **`geometry_msgs/Twist` vs `TwistStamped` for `/cmd_vel`.** Jazzy's TurtleBot3 uses
  `TwistStamped`, Humble's uses `Twist`. `startover/distro.py` reads `$ROS_DISTRO` and
  `cmd_vel_filter_node`, `real_robot.launch.py` pick the right type. Gazebo always uses `Twist`.
- **Nav2 settings and launch.** Two files differ and cannot be shared, so the Humble
  versions live in `humble/`: `humble/nav2_params.yaml` and `humble/navigation.launch.py`.
  `make deploy` copies them over `config/nav2_params.yaml` and `launch/navigation.launch.py`
  on the robot. **If you change either of those two files for Jazzy, make the equivalent
  change in `humble/`.** (Humble: plugin names use `/` not `::`, no collision monitor or
  docking server, `goal_checker_plugins`, explicit `velocity_smoother` wiring.)
- **`websockets`**: Humble's Python (3.10) uses an older API; the UI server's handler accepts both.
- **Makefile** uses `$(ROS_DISTRO)` (default `jazzy`) instead of a fixed distro.

## Not copied (and why)
`worlds/`, `models/`, `description/`, `launch/launch_sim.launch.py`, the Gazebo bridge
config (Gazebo is PC-only), `.git`, tests, `reference/`. Never overwritten on the robot:
`config/site_overrides.yaml` and `maps/site_map*` (the real room's calibration).

## One-time robot setup (already done on the current robot)
```
sudo apt install ros-humble-navigation2 ros-humble-nav2-bringup ros-humble-slam-toolbox \
                 python3-pil python3-pip rsync
python3 -m pip install --user owlready2 websockets
```
Then `make deploy`. The robot's TurtleBot3 driver is built separately in `~/turtlebot3_ws`
(Humble) and its `.bashrc` sets `ROS_DOMAIN_ID=30`, `TURTLEBOT3_MODEL=burger`, `LDS_MODEL=LDS-03`.

## Running on the robot (over `ssh ubuntu@<ip>`, then `cd ~/startover_ws/src/startover`)
```
make real        # driver + LiDAR = ros2 launch turtlebot3_bringup robot.launch.py; Ctrl+C stops
make real-nav    # Nav2   (after calibrating the site)
make real-demo   # ontology nodes + dashboard
```
Each runs in its own terminal. Restart them after a `make deploy` so they pick up the new code.
From the PC, `make real-bringup` runs `make real` on the robot over ssh.
Calibrate the real site first (docs/real_robot_runbook.md, steps 2–3); otherwise the mission
drives to simulation coordinates. Use a different `ROS_DOMAIN_ID` on the PC than 30 so a
simulation can never command the real robot.

## Hardware facts learned the hard way
- Continuous beeping = low battery; the OpenCR then disables the motors and the driver logs
  `Failed connection with Devices` / `no status packet`. A full 3S battery reads ≈12.3–12.6 V.
- The LiDAR (LDS-03 / COIN-D4) spins whenever it has USB power and cannot be stopped by
  software; unplug its USB cable to stop it. `kill` the driver with TERM on the process
  group (children are orphaned otherwise).
- Backups of the robot made before the first deploy are kept on the PC (outside git).
