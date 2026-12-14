"""Navigate the real TurtleBot3 on a saved map (no Gazebo).

Run on the laptop while turtlebot3_bringup runs on the robot, with the same
ROS_DOMAIN_ID on both. Starts map_server + AMCL + Nav2 on wall-clock time, and
RViz with Nav2's tools. auto_localize_node then turns the robot in place
until AMCL finds it on the map, so "2D Pose Estimate" is not needed; wait for
"Localized" in the log, then use "Nav2 Goal". Turn it off with auto_localize:=false.

    ros2 launch startover real_robot_nav.launch.py map:=/abs/path/real_map.yaml
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory('startover')
    nav2_share = get_package_share_directory('nav2_bringup')

    map_yaml = LaunchConfiguration('map')
    declare_map = DeclareLaunchArgument(
        'map', default_value=os.path.join(pkg_share, 'maps', 'real_map.yaml'),
        description='Map saved with make real-map-save')

    # Localization (map_server + AMCL) and navigation, from nav2_bringup.
    # Nav2's own launch writes the final /cmd_vel (via velocity_smoother and
    # collision_monitor), which turtlebot3_node on the robot drives from.
    nav2 = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(nav2_share, 'launch', 'bringup_launch.py')),
        launch_arguments={
            'map': map_yaml,
            'use_sim_time': 'false',
            'params_file': os.path.join(pkg_share, 'config', 'nav2_params_real.yaml'),
            'autostart': 'true',
            'use_composition': 'False',
        }.items(),
    )

    auto_localize = LaunchConfiguration('auto_localize')
    declare_auto_localize = DeclareLaunchArgument(
        'auto_localize', default_value='true',
        description='Turn in place at startup until AMCL finds the robot on the map')
    # Starts after Nav2 so AMCL is up; the node also waits for AMCL itself.
    auto_localize_node = TimerAction(period=5.0, actions=[Node(
        package='startover',
        executable='auto_localize_node',
        output='screen',
        condition=IfCondition(auto_localize),
    )])

    rviz = Node(
        package='rviz2',
        executable='rviz2',
        arguments=['-d', os.path.join(nav2_share, 'rviz', 'nav2_default_view.rviz')],
        parameters=[{'use_sim_time': False}],
        output='screen',
    )

    return LaunchDescription([declare_map, declare_auto_localize, nav2, rviz, auto_localize_node])
