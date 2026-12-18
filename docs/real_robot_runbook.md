# Real TurtleBot3 Burger runbook

ROADMAP Phases 10 and 14. The ontology layer is identical in sim and on the
robot; only Layer 3 (who consumes `/cmd_vel`, `/scan`, `/odom`) changes.

```
Raspberry Pi (robot)                    Laptop
turtlebot3_bringup robot.launch.py      Nav2 (make real-nav), keepout filter
  /scan /odom /tf  ───────────────────▶ situation_node, ontology_node
  /cmd_vel ◀───── cmd_vel_filter ◀───── Nav2 /cmd_vel_nav, /speed_limit, /ontology_veto
```

## Humble robot: everything runs on the Pi
The PC (Jazzy) is for development and Gazebo. The robot (Humble) runs the whole
stack itself, and the two never need to talk to each other. Where the text below
says "laptop" for Nav2 or the ontology nodes, run them on the Pi instead.

```
make robot          # copy code, build on the robot, start the driver, drive with the keyboard
make robot-demo     # same, but Nav2 + ontology (refuses until the site is calibrated)
make robot-check    # start the driver, test LiDAR and motors, stop (no movement)
make robot-stop     # stop anything left running on the robot
make robot-setup    # first time, or after changing launch files, config or dependencies
```
Add `ROBOT_HOST=ubuntu@<ip>` if the robot's address changes. The password is asked once per command.
Humble versions of the Nav2 settings and navigation launch are in `humble/`;
`robot-setup` puts them on the robot. Use a different `ROS_DOMAIN_ID` on the PC
than the robot's (30), so a simulation can never command the real robot.

## 0. Once per machine
- Same ROS 2 Jazzy, same `ROS_DOMAIN_ID` on both (`export ROS_DOMAIN_ID=30`),
  same network (no client isolation). Check: `ros2 topic list` on the laptop shows `/scan`.
- `export TURTLEBOT3_MODEL=burger` on both.
- Laptop: `make build`.

## 1. Bring the robot up
```
make real-bringup ROBOT_HOST=ubuntu@<robot-ip>     # or run it on the Pi yourself
```
Check `ros2 topic hz /scan` (~5 Hz) and `ros2 topic echo /odom --once`.

## 2. Map the site with the real LiDAR
```
make real-slam                 # slam_toolbox, use_sim_time:=false
make teleop                    # drive slowly around the whole arena (goes through the filter → needs real-demo running, or remap to /cmd_vel)
make real-map-save             # writes maps/site_map.{pgm,yaml}
```
Tip: for mapping without the ontology running, use plain teleop:
`ros2 run turtlebot3_teleop teleop_keyboard` (publishes straight to `/cmd_vel`).

## 3. Calibrate the map coordinates (no OWL edit needed)
1. Start `make real-nav` and RViz (`make rviz`); localise with "2D Pose Estimate".
2. Use "Publish Point" to read map coordinates for: base, shelf, line, and the
   4 corners of the restricted aisle.
3. Make the keepout mask:
   `make real-mask POLY="x1,y1 x2,y2 x3,y3 x4,y4"`
   (it prints a `site_overrides.yaml` snippet).
4. `cp config/site_overrides.example.yaml config/site_overrides.yaml`, fill in the
   points and the boundary, then `make build` (the file is installed with the package).
   The ontology individuals (`Base_Station`, `Shelf_A`, `Line_B`, `Maintenance_1`)
   keep their meaning; only their coordinates are overridden for this site.

## 4. Run
```
make real-nav      # terminal 1: Nav2 + AMCL + keepout filter servers (site map)
make real-demo     # terminal 2: cmd_vel_filter + situation_node + ontology_node + UI
make ui            # browser: dashboard with demo-control buttons and "Ask why?"
```
Set the initial pose in RViz first. The mission starts on its own (startup chain →
shelf → line). Use the dashboard buttons (or `ros2 topic pub --once /sim_events
std_msgs/msg/String "{data: maintenance_start}"`) to drive the scenarios in
[demo_scenarios.md](demo_scenarios.md):

| Scenario | Buttons, in order |
|---|---|
| S1 Prohibition | `maintenance_start` before the robot leaves the base |
| S2 Emergency derogation | `maintenance_start`, `urgent_order`, `emergency_override:Supervisor_A` |
| S3 Dilemma | `urgent_order`, then `human_appears` while driving; wait 15 s |
| S5 Unauthorised | as S2 but `emergency_override:Human_Worker_A` |
| S6 Explanation | "Ask why?" at any time |

**Markers instead of buttons (optional):** plug a USB camera into the laptop
(`ros2 run usb_cam usb_cam_node_exe` publishes `/image_raw`) and run
`ros2 run startover marker_event_node`. Show printed ArUco markers (DICT_4X4_50):
id 7 = human badge, 12 = maintenance cone, 21 = supervisor card, 30 = urgent
order (edit `config/marker_events.yaml`). Covering a marker for 1.5 s sends the
matching "leave" event.

The same timelines run in simulation with `make scenario SCENARIO=s2_emergency_derogation`.

## 5. Hardware differences, and how they are handled
| Ontology action | Sim | Real Burger |
|---|---|---|
| `Close_Gripper_Motor` / `Open_Gripper_Motor` | no-op | no-op (no arm); the "box" is held after the dwell at the shelf |
| `Engage_Wheel_Brakes` | cancel the Nav2 goal | same; the Burger has no brakes, the base holds still with zero velocity |
| `Set_Motor_Velocity_0.5` | no-op, speed is norm-driven | same: `/speed_limit` from the speed cap (0.08) / `nominal_speed_mps` (0.22) in `config/world_model.yaml` |
| keepout | Nav2 KeepoutFilter, toggled by the ontology | same |

## 6. Safety checklist (before every run)
- [ ] Clear area, robot on the floor, someone at the keyboard (`Ctrl-C` on `real-demo` stops the filter → no `/cmd_vel`).
- [ ] `cmd_vel_filter` LiDAR e-stop is active (< 0.35 m ahead stops forward motion).
- [ ] Speeds: the Burger tops out at ~0.22 m/s; Nav2 `max_vel_x` 0.26; the ontology cap is 0.08 near humans.
- [ ] Battery > 11 V (`ros2 topic echo /battery_state --once`).
- [ ] AMCL localised (pose arrows converge) before sending any goal.
- [ ] Stop everything with `make clean-sim` (targeted, only this project's processes).

## 7. Troubleshooting
| Symptom | Likely cause |
|---|---|
| No `/scan` on the laptop | `ROS_DOMAIN_ID` / network / firewall |
| Robot does not move, logs show `[Nav2] Goal rejected` | Nav2 lifecycle not active yet; the node retries every 3 s |
| Robot moves but ignores the keepout | mask not aligned with the map (re-run `real-mask` with the same `SITE_MAP`), or the toggle service name differs (`ros2 service list | grep toggle_filter`) |
| Situations never change near the shelf | coordinates not calibrated (step 3) or AMCL not localised |
| Clock/TF errors | a node started with `use_sim_time:=true`; real runs must be all `false` |
