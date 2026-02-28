# Startover Gazebo + RViz Lidar Debug Checklist

Use this when lidar does not appear in Gazebo or RViz.

## 1) Rebuild and relaunch cleanly

```bash
cd /home/krish/ros2_ws
colcon build --packages-select startover
source install/setup.zsh
ros2 launch startover spawn_tugbot.launch.py world:=/absolute/path/to/your_saved_world.sdf
```

## 2) Confirm required processes are running

```bash
ros2 node list | rg "parameter_bridge|rviz2|create"
```

Expected:
- `parameter_bridge` present
- RViz node present

## 3) Confirm sensor topics exist on ROS side

```bash
ros2 topic list | rg "scan|tf|clock"
```

Expected:
- `/scan_front`
- `/scan_back`
- `/scan_omni`
- `/scan_omni/points` (optional if your Gazebo build publishes points)
- `/tf`
- `/tf_static`

## 4) Confirm lidar data really arrives

Use best-effort QoS for lidar:

```bash
ros2 topic echo /scan_front --qos-reliability best_effort --once
ros2 topic echo /scan_back --qos-reliability best_effort --once
ros2 topic echo /scan_omni --qos-reliability best_effort --once
```

If these print data, bridge is working.

## 5) RViz settings that must match

Load `startover/config/lidar.rviz`.

Check:
- Global Fixed Frame: `tugbot`
- `Scan Front`, `Scan Back`, `Scan Omni`, `Scan Omni Points` are enabled
- For each scan display:
  - Topic is correct
  - Reliability is `Best Effort`
  - Queue Size >= `200`
  - `Use Fixed Frame` is `false`

## 6) If only one scan is visible

This is usually transform filter starvation.

Actions:
1. Set RViz Fixed Frame to `tugbot` (not a sensor frame).
2. Disable `Scan Omni Points` first (heaviest display).
3. Keep only one scan enabled, then re-enable others one by one.

## 7) If Gazebo has no lidar output

Check your world contains Sensors system plugin:

```xml
<plugin name='gz::sim::systems::Sensors' filename='gz-sim-sensors-system'>
  <render_engine>ogre2</render_engine>
</plugin>
```

Without this, GPU lidar will not publish.

## 8) Known warnings you can ignore

- `XML Element[frame_id] ... not defined in SDF`
  - Non-fatal parser warning.
  - We removed custom `<frame_id>` in tugbot sensors to reduce this.

## 9) Known failure that was removed

- `robot_state_publisher` crash via `sdformat_urdf` parser:
  - Your tugbot SDF includes model pose patterns that parser does not support.
  - Robot body visualization via `RobotModel` was removed to keep lidar pipeline stable.
