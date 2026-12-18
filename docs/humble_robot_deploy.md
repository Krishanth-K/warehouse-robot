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

## Driving the robot from the laptop (one command each)
After `make deploy`, these run from the PC. Each opens an ssh session to the robot and runs
`scripts/robot_session.sh` there. Everything runs on the robot (Humble); the laptop only
types keys and shows a browser window, so no ROS crosses between Jazzy and Humble.

| Command | What it does |
|---|---|
| `make map [MAP=name]` | Map the room: starts the driver (if not already running), SLAM, the velocity filter, the live window, and keyboard teleop. Drive with W/S/A/D, press **Q** when the map looks complete; it asks to save it as `MAP` (default `site_map`). |
| `make navigate [MAP=name] [ONTOLOGY=1]` | Start navigation on a saved map: driver, Nav2, velocity filter, live window, keyboard teleop. In the window press *Set start pose* (drag towards where the robot faces), then *Send goal*. `ONTOLOGY=1` also runs the ontology nodes and dashboard (needs the site calibrated). |
| `make real-teleop` | Only the keyboard (W/S/A/D, space = stop, Q = quit). Use it while `make navigate` is running in another terminal. |
| `make view` | Open the live window (the page is `http://<robot-ip>:8082`). `map` and `navigate` open it for you. |
| `make real-map-save [MAP=name]` | Save the map of a mapping session that is still running (from a second terminal). |
| `make maps` / `make real-maps` | List saved maps / copy them from the robot into `real_maps/` here. |

The live window shows the LiDAR scan, the map as it grows, the robot and the planned path,
live. It sends only start poses and goals; it cannot drive.

**Keyboard overrides navigation.** Teleop goes through `cmd_vel_filter_node` on `/cmd_vel_teleop`
(speed limit, ontology veto and LiDAR E-stop still apply). While a key is held, and for 1 s
after, `/cmd_vel_nav` is ignored; then Nav2 carries on towards its goal. Nothing is sent
while no key is pressed. Teleop speed is capped at 0.15 m/s.

**Maps.** Saved on the robot in `~/startover_ws/real_maps/` (outside the deployed tree, so
`make deploy` never touches them) and copied to `real_maps/` here after `make map`, so they
can be committed. Saving over an existing name first keeps the old one as `name.<date>`.
`navigate` makes an empty keepout mask (`name_keepout`) when there is none; to restrict an
area later use `make real-mask`. The robot's AMCL starts at (0, 0), so set the start pose in
the window if it is not where mapping began.

The session starts only what is not already running (the driver, the filter, the live
view) and on exit stops only what it started. If `make map` is cut off (Wi-Fi loss) the
map is lost unless saved; the LiDAR keeps spinning either way (see below).

## Hardware facts learned the hard way
- Continuous beeping = low battery; the OpenCR then disables the motors and the driver logs
  `Failed connection with Devices` / `no status packet`. A full 3S battery reads ≈12.3–12.6 V.
- The LiDAR (LDS-03 / COIN-D4) spins whenever it has USB power and cannot be stopped by
  software; unplug its USB cable to stop it. `kill` the driver with TERM on the process
  group (children are orphaned otherwise).
- Backups of the robot made before the first deploy are kept on the PC (outside git).
