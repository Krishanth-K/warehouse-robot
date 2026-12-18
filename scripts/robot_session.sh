#!/usr/bin/env bash
# Runs ON THE ROBOT (Humble). Started from the laptop by `make map`, `make navigate`,
# `make view` and `make real-teleop`; see docs/humble_robot_deploy.md.
#
#   robot_session.sh map        SLAM + live view + keyboard teleop; saves the map when you quit
#   robot_session.sh navigate   Nav2 on a saved map + live view + keyboard teleop (overrides Nav2)
#   robot_session.sh view       only the live view server
#   robot_session.sh teleop     only the keyboard teleop (starts the velocity filter if needed)
#   robot_session.sh save       save the map of a running session as MAP (no prompt)
#
# Environment: MAP (map name, default site_map), ONTOLOGY=1 (navigate: also run the
# ontology nodes), TELEOP=0 (no keyboard; stop with Ctrl+C), ROS_DOMAIN_ID,
# TURTLEBOT3_MODEL, LDS_MODEL (the robot's usual values are the defaults).
#
# It starts the TurtleBot3 driver only if it is not already running, and on exit
# stops ONLY the programs it started itself. It never deletes anything: an
# existing map with the same name is copied to <name>.<date> before being replaced.

mode="${1:-}"
MAP="${MAP:-site_map}"
PKG_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
WS_DIR="$(cd "$PKG_DIR/../.." && pwd)"
LOG_DIR="$WS_DIR/logs"
MAPS="$WS_DIR/real_maps"   # outside the deployed tree: `make deploy` never touches saved maps
mkdir -p "$MAPS"
TB3_WS="${TB3_WS:-$HOME/turtlebot3_ws}"
ROBOT_DISTRO="${ROBOT_DISTRO:-humble}"
VIEW_PORT=8082

case "$mode" in map|navigate|view|teleop|save) ;; *)
    echo "usage: robot_session.sh map|navigate|view|teleop|save" >&2; exit 2 ;;
esac

set +u
source "/opt/ros/$ROBOT_DISTRO/setup.bash"
[ -f "$TB3_WS/install/setup.bash" ] && source "$TB3_WS/install/setup.bash"
[ -f "$WS_DIR/install/setup.bash" ] && source "$WS_DIR/install/setup.bash"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-30}" TURTLEBOT3_MODEL="${TURTLEBOT3_MODEL:-burger}" LDS_MODEL="${LDS_MODEL:-LDS-03}"
mkdir -p "$LOG_DIR"

PIDS=()
start() {   # start <name> <command...>: own process group, log in $LOG_DIR/<name>.log
    local name="$1"; shift
    setsid "$@" >"$LOG_DIR/$name.log" 2>&1 &
    PIDS+=("$!")
    echo "  started $name (log: $LOG_DIR/$name.log)"
}
cleanup() {
    trap - EXIT INT TERM HUP
    [ "${#PIDS[@]}" -gt 0 ] || return
    echo; echo "Stopping what this session started..."
    for ((i = ${#PIDS[@]} - 1; i >= 0; i--)); do kill -TERM -- "-${PIDS[$i]}" 2>/dev/null; done
    for _ in 1 2 3 4 5 6 7 8; do
        alive=0
        for pid in "${PIDS[@]}"; do kill -0 "$pid" 2>/dev/null && alive=1; done
        [ "$alive" = 0 ] && break
        sleep 0.5
    done
    for pid in "${PIDS[@]}"; do kill -KILL -- "-$pid" 2>/dev/null; done
    echo "Stopped."
}
trap cleanup EXIT
trap 'exit 130' INT TERM HUP

running() { pgrep -f "$1" >/dev/null 2>&1; }
my_ip() { hostname -I 2>/dev/null | awk '{print $1}'; }

start_driver() {
    if running 'turtlebot3_ros'; then
        echo "  TurtleBot3 driver already running, leaving it alone"
    else
        start driver ros2 launch turtlebot3_bringup robot.launch.py
        sleep 6
    fi
}
start_filter() {
    if running 'cmd_vel_filter_node'; then
        echo "  velocity filter already running, leaving it alone"
    else
        start filter ros2 run startover cmd_vel_filter_node
    fi
}
start_view() {
    if ss -ltn 2>/dev/null | grep -q ":$VIEW_PORT "; then
        echo "  live view already running"
    else
        start view ros2 run startover live_view_server
    fi
    echo "  live view: http://$(my_ip):$VIEW_PORT"
}
drive() {   # foreground: keyboard teleop, or just wait
    if [ "${TELEOP:-1}" = 0 ]; then
        echo "Running. Press Ctrl+C to stop."; while true; do sleep 3600; done
    else
        python3 "$PKG_DIR/scripts/keyboard_drive.py" --topic /cmd_vel_teleop
    fi
}
free_keepout() {  # a keepout mask with nothing restricted, if the map has none yet
    local out="$MAPS/${MAP}_keepout"
    [ -f "$out.yaml" ] && return
    python3 "$PKG_DIR/scripts/make_keepout_mask.py" "$MAPS/$MAP.yaml" \
        "1000,1000 1001,1000 1001,1001" --out "$out" >/dev/null && echo "  made an empty keepout mask ($MAP""_keepout)"
}
save_map() {
    if [ "${1:-ask}" = ask ]; then read -r -p "Save the map as '$MAP'? [Y/n] " answer; fi
    case "${answer:-}" in n|N) echo "Map not saved."; return ;; esac
    if [ -f "$MAPS/$MAP.yaml" ]; then
        stamp="$(date +%Y%m%d-%H%M%S)"
        cp "$MAPS/$MAP.pgm" "$MAPS/$MAP.$stamp.pgm"
        sed "s|^image:.*|image: $MAP.$stamp.pgm|" "$MAPS/$MAP.yaml" > "$MAPS/$MAP.$stamp.yaml"
        echo "  the previous '$MAP' is kept as $MAP.$stamp"
    fi
    # slam_toolbox publishes /map only every ~5 s; the saver default waits 2 s and often misses it
    if ros2 run nav2_map_server map_saver_cli -f "$MAPS/$MAP" --ros-args -p use_sim_time:=false -p save_map_timeout:=15.0; then
        free_keepout
        echo "Saved: $MAPS/$MAP.yaml"
    else
        echo "Saving failed (is a mapping session still running?). Try again from another terminal: make real-map-save"
    fi
}

echo "== robot session: $mode (domain $ROS_DOMAIN_ID, $TURTLEBOT3_MODEL, $LDS_MODEL) =="
case "$mode" in
save)
    save_map noask
    ;;
view)
    start_view
    [ "${#PIDS[@]}" -gt 0 ] && { echo "Ctrl+C to stop."; wait; }
    ;;
teleop)
    start_filter
    echo "Hold W/S = forward/back, A/D = turn. Space = stop, Q = quit. Overrides navigation."
    sleep 1; drive
    ;;
map)
    start_driver
    start_filter
    start scanfix ros2 run startover scan_resampler_node   # fixed beam count: slam rejects the lidar's varying one
    start slam ros2 launch startover slam.launch.py use_sim_time:=false scan_topic:=/scan_fixed
    start_view
    echo; echo "Drive around the whole room, slowly. Press Q when the map in the window looks complete."
    sleep 3; drive
    echo; save_map
    ;;
navigate)
    if [ ! -f "$MAPS/$MAP.yaml" ]; then
        echo "No map called '$MAP' on the robot. Maps there:" >&2
        ls "$MAPS"/*.yaml 2>/dev/null | grep -v keepout | sed 's|.*/||; s|\.yaml$||' >&2
        echo "Make one with: make map MAP=$MAP" >&2; exit 1
    fi
    free_keepout
    start_driver
    if [ "${ONTOLOGY:-0}" = 1 ]; then
        start ontology ros2 launch startover real_robot.launch.py
    else
        start_filter
    fi
    start nav2 ros2 launch startover navigation.launch.py use_sim_time:=false \
        "map:=$MAPS/$MAP.yaml" "keepout_mask:=$MAPS/${MAP}_keepout.yaml"
    start_view
    echo; echo "In the window: 'Set start pose' where the robot really is, then 'Send goal'."
    echo "The keyboard overrides Nav2 at any time. Q quits and stops everything started here."
    sleep 3; drive
    ;;
esac
