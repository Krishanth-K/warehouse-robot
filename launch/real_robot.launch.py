"""Laptop-side launch for the real TurtleBot3 Burger (ROADMAP Phases 10 and 14).

The robot (Raspberry Pi) runs only `ros2 launch turtlebot3_bringup robot.launch.py`
(LiDAR /scan, /odom, TF, /cmd_vel). This launch runs the same Layer 1-2 nodes as
the simulation plus the velocity filter, on wall-clock time:

  situation_node + ontology_node + cmd_vel_filter_node (+ optional UI server)

Nav2 is started separately with `make real-nav` (navigation.launch.py with
use_sim_time:=false and the site map / keepout mask).
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from startover.distro import TURTLEBOT3_USES_STAMPED


def generate_launch_description():
    ui = LaunchConfiguration('ui')
    common = {
        'output': 'screen', 'emulate_tty': True,
        'parameters': [{'use_sim_time': False, 'cmd_vel_stamped': TURTLEBOT3_USES_STAMPED}],
    }
    return LaunchDescription([
        DeclareLaunchArgument('ui', default_value='true', description='Also start the web dashboard server'),
        Node(package='startover', executable='cmd_vel_filter_node', **common),
        Node(package='startover', executable='situation_node', **common),
        Node(package='startover', executable='ontology_node', **common),
        Node(package='startover', executable='ontology_ui_server', condition=IfCondition(ui), **common),
    ])
