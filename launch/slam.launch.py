import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
from launch.substitutions import LaunchConfiguration
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node, SetRemap
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    use_sim_time = LaunchConfiguration('use_sim_time')
    params_file = LaunchConfiguration('params_file')
    default_params_file = os.path.join(get_package_share_directory("startover"),
                                       'config', 'mapper_params_online_async.yaml')

    declare_use_sim_time_argument = DeclareLaunchArgument(
        'use_sim_time',
        default_value='true',
        description='Use simulation/Gazebo clock')
    
    declare_params_file_cmd = DeclareLaunchArgument(
        'params_file',
        default_value=default_params_file,
        description='Full path to the ROS2 parameters file to use for the slam_toolbox node')

    # The real lidar's beam count varies per scan, which slam_toolbox rejects; the robot
    # session feeds it the fixed-size /scan_fixed from scan_resampler_node instead.
    declare_scan_topic = DeclareLaunchArgument(
        'scan_topic',
        default_value='/scan',
        description='Scan topic slam_toolbox reads (/scan_fixed on the real robot)')

    slam_toolbox_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([os.path.join(
            get_package_share_directory('slam_toolbox'), 'launch', 'online_async_launch.py'
        )]),
        launch_arguments={'use_sim_time': use_sim_time,
                          'slam_params_file': params_file}.items()
    )

    return LaunchDescription([
        declare_use_sim_time_argument,
        declare_params_file_cmd,
        declare_scan_topic,
        GroupAction([SetRemap(src='/scan', dst=LaunchConfiguration('scan_topic')),
                     slam_toolbox_launch]),
    ])
