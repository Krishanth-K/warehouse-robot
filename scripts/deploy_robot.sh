#!/usr/bin/env bash
# Copy the project to the Humble robot and build it there.
#   setup  - whole package, then the Humble files from humble/ on top (first time,
#            or after changing launch files, config or dependencies)
#   deploy - only the Python code and the ontology (everyday use)
# Nothing on the robot is deleted; the Humble config, maps and site coordinates
# are left alone by "deploy".
set -euo pipefail
mode="$1"; host="$2"; ws="$3"
[ -n "$host" ] || { echo "Set ROBOT_HOST=ubuntu@<robot-ip>"; exit 1; }
cd "$(dirname "$0")/.."
pkg="$ws/src/startover"
copy() { rsync -a --exclude '__pycache__' "$@"; }

ssh "$host" "mkdir -p $pkg"
case "$mode" in
  setup)
    copy --exclude '.git' --exclude 'ontology/robot.jar' --exclude 'reference' \
         --exclude '/config/nav2_params.yaml' --exclude '/launch/navigation.launch.py' \
         ./ "$host:$pkg/"
    copy humble/nav2_params.yaml "$host:$pkg/config/nav2_params.yaml"
    copy humble/navigation.launch.py "$host:$pkg/launch/navigation.launch.py"
    ;;
  deploy)
    copy startover ontology --exclude 'robot.jar' "$host:$pkg/"
    ;;
  *) echo "usage: $0 setup|deploy host workspace"; exit 1 ;;
esac
ssh "$host" "bash -c 'source /opt/ros/humble/setup.bash && cd $ws && colcon build --packages-select startover --symlink-install'"
echo "Done. Restart the running nodes on the robot."
