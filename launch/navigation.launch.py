import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def generate_launch_description():
    use_sim_time = LaunchConfiguration('use_sim_time', default='true')
    map_file = LaunchConfiguration('map', default=os.path.expanduser('~/Desktop/warehouse_map.yaml'))
    nav2_params_file = LaunchConfiguration(
        'nav2_params_file',
        default=os.path.join(
            get_package_share_directory('startover'), 'config', 'nav2_params.yaml'
        )
    )
    use_rviz = LaunchConfiguration('use_rviz', default='true')

    declare_use_sim_time_cmd = DeclareLaunchArgument(
        'use_sim_time',
        default_value='true',
        description='Use simulation (Gazebo) clock if true')

    declare_map_cmd = DeclareLaunchArgument(
        'map',
        default_value=os.path.expanduser('~/Desktop/warehouse_map.yaml'),
        description='Full path to the saved map YAML file')

    declare_params_file_cmd = DeclareLaunchArgument(
        'nav2_params_file',
        default_value=os.path.join(
            get_package_share_directory('startover'), 'config', 'nav2_params.yaml'
        ),
        description='Full path to the ROS2 parameters file for all launched nodes')

    declare_use_rviz_cmd = DeclareLaunchArgument(
        'use_rviz',
        default_value='true',
        description='Whether to launch RViz with Nav2 panels')

    nav2_bringup_dir = get_package_share_directory('nav2_bringup')

    # IMPORTANT: Use bringup_launch.py, NOT navigation_launch.py.
    # bringup_launch.py includes: map_server + AMCL + full navigation stack.
    # navigation_launch.py is navigation-only (no AMCL, no map_server) and will
    # never produce the map->odom TF transform required for localization.
    bringup_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(nav2_bringup_dir, 'launch', 'bringup_launch.py')
        ),
        launch_arguments={
            'use_sim_time': use_sim_time,
            'map': map_file,
            'params_file': nav2_params_file,
            'autostart': 'true',
        }.items()
    )

    # RViz with the Nav2 default config (includes: Map, RobotModel, LaserScan,
    # Nav2 Goal tool, 2D Pose Estimate tool, and Navigation panels)
    rviz_config = os.path.join(nav2_bringup_dir, 'rviz', 'nav2_default_view.rviz')
    rviz_cmd = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2_nav',
        arguments=['-d', rviz_config],
        parameters=[{'use_sim_time': use_sim_time}],
        condition=IfCondition(use_rviz),
        output='screen'
    )

    ld = LaunchDescription()
    ld.add_action(declare_use_sim_time_cmd)
    ld.add_action(declare_map_cmd)
    ld.add_action(declare_params_file_cmd)
    ld.add_action(declare_use_rviz_cmd)
    ld.add_action(bringup_cmd)
    ld.add_action(rviz_cmd)

    return ld
