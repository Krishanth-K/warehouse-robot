#!/usr/bin/env bash
# Stop only this project's simulation / navigation processes.
# Matches by full command line, so unrelated python3 or ROS processes are left alone
# (the old `make clean-sim` ran `killall -9 python3`).
set -u
PATTERN='ros2 launch startover|/install/startover/lib/startover/|/opt/ros/[a-z]+/lib/(ros_gz_bridge|ros_gz_sim|nav2_[a-z_]+|robot_state_publisher|slam_toolbox|turtlebot3_node)/|gz sim |gz_sim_vendor|ruby .*gz sim|rviz2'

list() { pgrep -f -a -- "$PATTERN" | grep -v -- "stop_sim.sh" || true; }

if [ -z "$(list)" ]; then
  echo "stop_sim: nothing running"
  exit 0
fi
echo "stop_sim: stopping:"; list | cut -c1-120
pgrep -f -- "$PATTERN" | xargs -r kill -INT 2>/dev/null
for _ in 1 2 3 4 5 6 7 8; do
  sleep 1
  [ -z "$(list)" ] && { echo "stop_sim: done"; exit 0; }
done
pgrep -f -- "$PATTERN" | xargs -r kill -TERM 2>/dev/null
sleep 3
pgrep -f -- "$PATTERN" | xargs -r kill -KILL 2>/dev/null
sleep 1
if [ -n "$(list)" ]; then echo "stop_sim: still running:"; list; exit 1; fi
echo "stop_sim: done"
