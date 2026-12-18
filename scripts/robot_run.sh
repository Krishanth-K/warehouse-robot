#!/usr/bin/env bash
# Runs ON the robot (started by "make robot"). usage: robot_run.sh teleop|demo|check
#   teleop  driver + keyboard driving in this terminal (Q or Ctrl+C stops everything)
#   demo    driver + Nav2 + ontology nodes + dashboard (autonomous, needs a calibrated site)
#   check   start the driver, confirm the LiDAR and motors respond, stop (no movement)
# Everything it starts is stopped again on exit. The LiDAR keeps spinning while it has power.
set -u
mode="${1:-teleop}"
ws="$HOME/startover_ws"; pkg="$ws/src/startover"; logs="$ws/logs"
mkdir -p "$logs"
set +u
source /opt/ros/humble/setup.bash
source "$HOME/turtlebot3_ws/install/setup.bash"
source "$ws/install/setup.bash"
set -u
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-30}" TURTLEBOT3_MODEL="${TURTLEBOT3_MODEL:-burger}" LDS_MODEL="${LDS_MODEL:-LDS-03}"

if pgrep -f 'turtlebot3_node/turtlebot3_ros|turtlebot3_bringup robot.launch' >/dev/null; then
    echo "The robot driver is already running. Stop it first: make robot-stop"; exit 1
fi
if [ "$mode" = demo ] && [ "${FORCE:-0}" != 1 ] && \
   { [ ! -f "$pkg/config/site_overrides.yaml" ] || [ ! -f "$pkg/maps/site_map.yaml" ]; }; then
    echo "Not starting the autonomous demo: this site is not calibrated yet"
    echo "(missing config/site_overrides.yaml or maps/site_map.yaml; see docs/real_robot_runbook.md steps 2-3)."
    echo "The mission would drive to simulation coordinates. To run anyway: make robot-demo FORCE=1"
    exit 1
fi

pids=()
start() {  # start NAME COMMAND...  (own process group, so the whole tree can be stopped)
    local name="$1"; shift
    setsid "$@" > "$logs/$name.log" 2>&1 < /dev/null &
    pids+=($!)
}
cleanup() {
    trap - EXIT INT TERM HUP
    echo "Stopping robot programs..."
    for ((i=${#pids[@]}-1; i>=0; i--)); do kill -TERM -- "-${pids[i]}" 2>/dev/null; done
    for _ in $(seq 1 16); do
        alive=0
        for p in "${pids[@]}"; do kill -0 -- "-$p" 2>/dev/null && alive=1; done
        [ "$alive" = 0 ] && break
        sleep 0.5
    done
    for p in "${pids[@]}"; do kill -KILL -- "-$p" 2>/dev/null; done
    echo "Stopped. (The LiDAR keeps spinning while it has power.)"
}
trap cleanup EXIT INT TERM HUP

echo "Starting the robot driver (log: $logs/bringup.log)..."
start bringup ros2 launch turtlebot3_bringup robot.launch.py
ok=0
for _ in $(seq 1 30); do
    sleep 1
    if ! pgrep -f 'turtlebot3_node/turtlebot3_ros' >/dev/null && [ "$_" -gt 5 ]; then break; fi
    if timeout 4 ros2 topic list 2>/dev/null | grep -qx /scan && pgrep -f 'turtlebot3_node/turtlebot3_ros' >/dev/null; then ok=1; break; fi
done
if [ "$ok" != 1 ] || grep -q "Failed connection with Devices" "$logs/bringup.log"; then
    echo "The driver did not come up cleanly. Last lines:"; grep -E "ERROR|Failed" "$logs/bringup.log" | tail -5 | cut -c1-200
    echo "Check: OpenCR switched on, battery charged (beeping = low), USB cables plugged in."
    exit 1
fi
echo "Driver is up: LiDAR and motor board respond."

case "$mode" in
  check)
    timeout 6 ros2 topic hz /scan 2>&1 | tail -1
    timeout 6 ros2 topic hz /odom 2>&1 | tail -1
    ;;
  teleop)
    python3 "$pkg/scripts/keyboard_drive.py"
    ;;
  demo)
    start nav ros2 launch startover navigation.launch.py use_sim_time:=false \
        map:="$pkg/maps/site_map.yaml" keepout_mask:="$pkg/maps/site_map_keepout.yaml"
    echo "Starting Nav2 (log: $logs/nav.log), waiting 45 s..."; sleep 45
    start demo ros2 launch startover real_robot.launch.py
    echo "Running. Dashboard: http://$(hostname -I | awk '{print $1}'):8080   Ctrl+C stops everything."
    wait
    ;;
  *) echo "usage: $0 teleop|demo|check"; exit 1 ;;
esac
