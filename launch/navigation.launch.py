import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.substitutions import LaunchConfiguration
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node, SetRemap
from nav2_common.launch import RewrittenYaml

def generate_launch_description():
    pkg_share = get_package_share_directory('startover')
    nav2_bringup_dir = get_package_share_directory('nav2_bringup')

    use_sim_time = LaunchConfiguration('use_sim_time', default='true')
    params_file = LaunchConfiguration(
        'params_file',
        default=os.path.join(pkg_share, 'config', 'nav2_params.yaml'))
    map_yaml_file = LaunchConfiguration(
        'map',
        default=os.path.join(pkg_share, 'maps', 'two_aisle_map.yaml'))
    keepout_mask_file = LaunchConfiguration('keepout_mask')
    # use_sim_time is rewritten into every node's params so the same file serves
    # the simulation (true) and the real TurtleBot3 (false).
    configured_params = RewrittenYaml(
        source_file=params_file,
        param_rewrites={'use_sim_time': use_sim_time},
        convert_types=True)

    declare_use_sim_time_cmd = DeclareLaunchArgument(
        'use_sim_time',
        default_value='true',
        description='Use simulation (Gazebo) clock if true')

    declare_params_file_cmd = DeclareLaunchArgument(
        'params_file',
        default_value=os.path.join(pkg_share, 'config', 'nav2_params.yaml'),
        description='Full path to the nav2 params yaml file')

    declare_map_yaml_cmd = DeclareLaunchArgument(
        'map',
        default_value=os.path.join(pkg_share, 'maps', 'two_aisle_map.yaml'),
        description='Full path to map yaml file to load')

    declare_keepout_mask_cmd = DeclareLaunchArgument(
        'keepout_mask',
        default_value=os.path.join(pkg_share, 'maps', 'two_aisle_keepout.yaml'),
        description='Keepout mask (black = restricted area) for the Prohibition keepout filter')

    # Costmap filter servers for the ontology-controlled keepout zone (Phase 7)
    filter_mask_server = Node(
        package='nav2_map_server', executable='map_server', name='filter_mask_server',
        output='screen',
        parameters=[configured_params, {'yaml_filename': keepout_mask_file, 'use_sim_time': use_sim_time}])
    filter_info_server = Node(
        package='nav2_map_server', executable='costmap_filter_info_server',
        name='costmap_filter_info_server', output='screen',
        parameters=[configured_params, {'use_sim_time': use_sim_time}])
    filter_lifecycle = Node(
        package='nav2_lifecycle_manager', executable='lifecycle_manager',
        name='lifecycle_manager_costmap_filters', output='screen',
        parameters=[{'use_sim_time': use_sim_time, 'autostart': True,
                     'node_names': ['filter_mask_server', 'costmap_filter_info_server']}])

    # Localization launch: map_server + AMCL localization
    localization_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(nav2_bringup_dir, 'launch', 'localization_launch.py')),
        launch_arguments={
            'use_sim_time': use_sim_time,
            'params_file': configured_params,
            'map': map_yaml_file,
            'autostart': 'true',
        }.items())

    # Navigation launch: planner_server, controller_server, bt_navigator, etc.
    navigation_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(nav2_bringup_dir, 'launch', 'navigation_launch.py')),
        launch_arguments={
            'use_sim_time': use_sim_time,
            'params_file': configured_params,
            'autostart': 'true',
        }.items())

    ld = LaunchDescription()

    ld.add_action(declare_use_sim_time_cmd)
    ld.add_action(declare_params_file_cmd)
    ld.add_action(declare_map_yaml_cmd)
    ld.add_action(declare_keepout_mask_cmd)
    ld.add_action(filter_mask_server)
    ld.add_action(filter_info_server)
    ld.add_action(filter_lifecycle)

    # Remap cmd_vel to cmd_vel_nav so velocity goes through cmd_vel_filter_node
    ld.add_action(SetRemap(src='/cmd_vel', dst='/cmd_vel_nav'))

    ld.add_action(localization_cmd)
    # Start the navigation servers a few seconds after localization and the
    # filter servers: fewer simultaneous DDS discoveries avoids the lifecycle
    # "failed to send response to .../change_state (timeout)" startup hang.
    ld.add_action(TimerAction(period=6.0, actions=[navigation_cmd]))

    return ld
