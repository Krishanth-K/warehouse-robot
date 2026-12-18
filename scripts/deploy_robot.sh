#!/usr/bin/env bash
# Copy the project to the Humble robot, build it there, and optionally run it.
#   setup          whole package + the Humble files from humble/ (first time, or after
#                  changing launch files, config or dependencies)
#   deploy         only the Python code, ontology and scripts (everyday)
#   go MODE        deploy, then run on the robot: teleop | demo | check
#   stop           stop anything left running on the robot
# Nothing on the robot is deleted; its Humble config, maps and site coordinates are left alone.
# One ssh connection is reused, so the password is asked once per command.
set -euo pipefail
mode="$1"; host="$2"; ws="$3"; run_mode="${4:-teleop}"
[ -n "$host" ] || { echo "Set ROBOT_HOST=ubuntu@<robot-ip>"; exit 1; }
cd "$(dirname "$0")/.."
pkg="$ws/src/startover"
ssh_opts=(-o ControlMaster=auto -o "ControlPath=/tmp/startover-robot-%C" -o ControlPersist=120 -o ConnectTimeout=10)
rsh() { ssh "${ssh_opts[@]}" "$@"; }
copy() { rsync -a -e "ssh ${ssh_opts[*]}" --exclude '__pycache__' "$@"; }

if ! rsh "$host" true 2>/dev/null; then
    echo "Cannot reach $host. Is the robot on and on the same network? (find it: ping, or check the hotspot's device list)"
    exit 1
fi

case "$mode" in
  stop)
    rsh "$host" "pkill -TERM -f 'turtlebot3_bringup robot.launch|turtlebot3_node/turtlebot3_ros|coin_d4_driver/single_coin_d4_node|startover/lib/startover|keyboard_drive' ; sleep 3; pgrep -af 'turtlebot3_ros|single_coin_d4|robot.launch' || echo 'Nothing running on the robot.'"
    exit 0 ;;
  setup)
    rsh "$host" "mkdir -p $pkg"
    copy --exclude '.git' --exclude 'ontology/robot.jar' --exclude 'reference' \
         --exclude '/config/nav2_params.yaml' --exclude '/launch/navigation.launch.py' \
         ./ "$host:$pkg/"
    copy humble/nav2_params.yaml "$host:$pkg/config/nav2_params.yaml"
    copy humble/navigation.launch.py "$host:$pkg/launch/navigation.launch.py"
    ;;
  deploy|go)
    rsh "$host" "mkdir -p $pkg"
    copy startover ontology scripts --exclude 'robot.jar' "$host:$pkg/"
    ;;
  *) echo "usage: $0 setup|deploy|go|stop host workspace [teleop|demo|check]"; exit 1 ;;
esac
rsh "$host" "bash -c 'source /opt/ros/humble/setup.bash && cd $ws && colcon build --packages-select startover --symlink-install 2>&1 | tail -2'"
if [ "$mode" = go ]; then
    exec ssh "${ssh_opts[@]}" -t "$host" "FORCE=${FORCE:-0} bash $pkg/scripts/robot_run.sh $run_mode"
fi
echo "Done."
