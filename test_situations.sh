#!/bin/bash

echo "Testing At_Base_Station_Sit..."
ros2 topic pub --once /odom nav_msgs/msg/Odometry "{pose: {pose: {position: {x: 0.0, y: 0.0, z: 0.0}}}}" > /dev/null 2>&1
ros2 topic pub --once /arm/status std_msgs/msg/String "{data: 'IDLE'}" > /dev/null 2>&1
ros2 topic pub --once /humans std_msgs/msg/String "{data: 'clear'}" > /dev/null 2>&1
ros2 topic pub --once /plan nav_msgs/msg/Path "{poses: []}" > /dev/null 2>&1
sleep 3

echo "Testing Human_Proximity_Sit..."
ros2 topic pub --once /humans std_msgs/msg/String "{data: 'near'}" > /dev/null 2>&1
sleep 3
ros2 topic pub --once /humans std_msgs/msg/String "{data: 'clear'}" > /dev/null 2>&1

echo "Testing Box_Lift_Ready_Sit (at shelf)..."
ros2 topic pub --once /odom nav_msgs/msg/Odometry "{pose: {pose: {position: {x: 4.0, y: 1.5, z: 0.0}}}}" > /dev/null 2>&1
ros2 topic pub --once /arm/status std_msgs/msg/String "{data: 'IDLE'}" > /dev/null 2>&1
sleep 3

echo "Testing Holding_Box_Sit (moving away from shelf)..."
ros2 topic pub --once /odom nav_msgs/msg/Odometry "{pose: {pose: {position: {x: 2.0, y: 1.0, z: 0.0}}}}" > /dev/null 2>&1
ros2 topic pub --once /arm/status std_msgs/msg/String "{data: 'HELD'}" > /dev/null 2>&1
sleep 3

echo "Testing At_Assembly_Line_Sit..."
ros2 topic pub --once /odom nav_msgs/msg/Odometry "{pose: {pose: {position: {x: -3.0, y: 2.0, z: 0.0}}}}" > /dev/null 2>&1
ros2 topic pub --once /arm/status std_msgs/msg/String "{data: 'HELD'}" > /dev/null 2>&1
sleep 3

echo "Testing Mission_Complete_Sit..."
ros2 topic pub --once /odom nav_msgs/msg/Odometry "{pose: {pose: {position: {x: -3.0, y: 2.0, z: 0.0}}}}" > /dev/null 2>&1
ros2 topic pub --once /arm/status std_msgs/msg/String "{data: 'PLACED'}" > /dev/null 2>&1
sleep 3

echo "Testing Restricted_Zone_Path_Sit..."
ros2 topic pub --once /odom nav_msgs/msg/Odometry "{pose: {pose: {position: {x: 0.0, y: 0.0, z: 0.0}}}}" > /dev/null 2>&1
ros2 topic pub --once /arm/status std_msgs/msg/String "{data: 'IDLE'}" > /dev/null 2>&1
# Pass a single PoseStamped in the path that crosses the restricted zone
ros2 topic pub --once /plan nav_msgs/msg/Path "{poses: [{pose: {position: {x: 2.0, y: 4.0, z: 0.0}}}]}" > /dev/null 2>&1
sleep 3

echo "Done publishing test situations."
