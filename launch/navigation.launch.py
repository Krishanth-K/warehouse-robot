import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.substitutions import LaunchConfiguration
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import SetRemap

def generate_launch_description():
    use_sim_time = LaunchConfiguration('use_sim_time', default='true')
    params_file = LaunchConfiguration('params_file', default=os.path.join(
        get_package_share_directory('startover'), 'config', 'nav2_params.yaml'))
    map_dir = LaunchConfiguration('map', default=os.path.join(
        get_package_share_directory('startover'), 'maps', 'warehouse_map.yaml'))

    declare_use_sim_time_cmd = DeclareLaunchArgument(
        'use_sim_time',
        default_value='true',
        description='Use simulation (Gazebo) clock if true')

    declare_params_file_cmd = DeclareLaunchArgument(
        'params_file',
        default_value=os.path.join(get_package_share_directory('startover'), 'config', 'nav2_params.yaml'),
        description='Full path to the ROS2 parameters file to use for all launched nodes')

    declare_map_yaml_cmd = DeclareLaunchArgument(
        'map',
        default_value=os.path.join(get_package_share_directory('startover'), 'maps', 'warehouse_map.yaml'),
        description='Full path to map yaml file to load')

    nav2_bringup_dir = get_package_share_directory('nav2_bringup')
    
    # Include the Nav2 bringup launch file (navigation only, independent of slam)
    navigation_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(nav2_bringup_dir, 'launch', 'navigation_launch.py')),
        launch_arguments={'use_sim_time': use_sim_time,
                          'params_file': params_file,
                          'map': map_dir,
                          'autostart': 'true'}.items())

    # Create the launch description and populate
    ld = LaunchDescription()

    # Declare the launch options
    ld.add_action(declare_use_sim_time_cmd)
    ld.add_action(declare_params_file_cmd)
    ld.add_action(declare_map_yaml_cmd)

    # Remap cmd_vel to cmd_vel_nav for Nav2 so it goes through cmd_vel_filter_node
    ld.add_action(SetRemap(src='/cmd_vel', dst='/cmd_vel_nav'))

    # Add the actions to launch all of the navigation nodes
    ld.add_action(navigation_cmd)

    return ld
