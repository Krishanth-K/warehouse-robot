#!/usr/bin/env bash
# Send the project from the PC (ROS 2 Jazzy) to the robot (ROS 2 Humble) and build it there.
# usage: deploy_robot.sh <user@robot> <workspace-on-robot>     (normally: make deploy)
#
# What it does, in order:
#   1. copies every project file the robot needs (not the Gazebo worlds/models, not .git)
#   2. puts the Humble versions in humble/ over config/nav2_params.yaml and
#      launch/navigation.launch.py (these two differ between Jazzy and Humble)
#   3. runs colcon build on the robot (Humble)
# Never deleted or overwritten on the robot: its site calibration (config/site_overrides.yaml,
# maps/site_map*) and anything not in the project. Nothing is started or stopped.
# One ssh connection is reused, so the password is asked once.
# Testing: DEPLOY_DEST_DIR=/some/dir copies there instead (no ssh, no build).
set -euo pipefail
host="${1:-}"; ws="${2:-startover_ws}"
cd "$(dirname "$0")/.."
pkg="$ws/src/startover"

excludes=(--exclude '.git' --exclude '__pycache__' --exclude '*.pyc' --exclude 'ontology/robot.jar'
          --exclude '/reference' --exclude '/worlds' --exclude '/models' --exclude '/description'
          --exclude '/launch/launch_sim.launch.py' --exclude '/config/turtlebot3_burger_bridge.yaml'
          --exclude '/config/nav2_params.yaml' --exclude '/launch/navigation.launch.py'
          --exclude '/config/site_overrides.yaml' --exclude '/maps/site_map*' --exclude '/humble'
          --exclude '/test' --exclude '/scenarios' --exclude '/real_maps')

if [ -n "${DEPLOY_DEST_DIR:-}" ]; then
    mkdir -p "$DEPLOY_DEST_DIR/config" "$DEPLOY_DEST_DIR/launch"
    rsync -a "${excludes[@]}" ./ "$DEPLOY_DEST_DIR/"
    cp humble/nav2_params.yaml "$DEPLOY_DEST_DIR/config/nav2_params.yaml"
    cp humble/navigation.launch.py "$DEPLOY_DEST_DIR/launch/navigation.launch.py"
    echo "Copied to $DEPLOY_DEST_DIR (test mode, nothing built)."
    exit 0
fi

[ -n "$host" ] || { echo "Set ROBOT_HOST=ubuntu@<robot-ip>  (make deploy ROBOT_HOST=...)"; exit 1; }
ssh_opts=(-o ControlMaster=auto -o "ControlPath=/tmp/startover-robot-%C" -o ControlPersist=120 -o ConnectTimeout=10)
if ! ssh "${ssh_opts[@]}" "$host" "mkdir -p $pkg" 2>/dev/null; then
    echo "Cannot reach $host (or wrong password)."
    echo "Is the robot on, on the same network, and is the address right? Try: make deploy ROBOT_HOST=ubuntu@<ip>"
    exit 1
fi
copy() { rsync -a -e "ssh ${ssh_opts[*]}" "$@"; }
copy "${excludes[@]}" ./ "$host:$pkg/"
copy humble/nav2_params.yaml "$host:$pkg/config/nav2_params.yaml"
copy humble/navigation.launch.py "$host:$pkg/launch/navigation.launch.py"
ssh "${ssh_opts[@]}" "$host" "bash -c 'source /opt/ros/humble/setup.bash && cd $ws && colcon build --packages-select startover --symlink-install 2>&1 | tail -3'"
echo "Deployed to $host:$pkg and built with Humble. Restart your nodes on the robot."
