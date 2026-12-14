"""Map the environment with the real TurtleBot3 (no Gazebo).

Run on the laptop while turtlebot3_bringup runs on the robot, with the same
ROS_DOMAIN_ID on both. Starts the scan normalizer, slam_toolbox on wall-clock
time, and RViz.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory('startover')

    # The LDS-03 changes its reading count between scans; slam_toolbox needs a
    # fixed count, so it reads /scan_fixed instead of /scan.
    scan_normalizer = Node(
        package='startover',
        executable='scan_normalizer_node',
        output='screen',
    )

    slam = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(pkg_share, 'launch', 'slam.launch.py')),
        launch_arguments={
            'use_sim_time': 'false',
            'params_file': os.path.join(pkg_share, 'config', 'mapper_params_real.yaml'),
        }.items(),
    )

    rviz = Node(
        package='rviz2',
        executable='rviz2',
        arguments=['-d', os.path.join(pkg_share, 'config', 'real_robot.rviz')],
        parameters=[{'use_sim_time': False}],
        output='screen',
    )

    return LaunchDescription([scan_normalizer, slam, rviz])
