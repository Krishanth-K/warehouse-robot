import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.substitutions import LaunchConfiguration
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    use_sim_time = LaunchConfiguration('use_sim_time', default='true')
    pkg_share = get_package_share_directory('startover')

    declare_use_sim_time_argument = DeclareLaunchArgument(
        'use_sim_time',
        default_value='true',
        description='Use simulation/Gazebo clock')

    # Custom Cartographer config stored in this package.
    # Uses imu_link as tracking_frame (present in URDF) with use_imu_data=false.
    # IMPORTANT: launch_sim.launch.py must be running first so that
    # robot_state_publisher publishes the imu_link TF frame.
    cartographer_config_dir = os.path.join(pkg_share, 'config')
    cartographer_config_basename = 'warehouse_cartographer.lua'

    cartographer_node = Node(
        package='cartographer_ros',
        executable='cartographer_node',
        name='cartographer_node',
        output='screen',
        parameters=[{'use_sim_time': use_sim_time}],
        arguments=[
            '-configuration_directory', cartographer_config_dir,
            '-configuration_basename', cartographer_config_basename,
        ]
    )

    occupancy_grid_node = Node(
        package='cartographer_ros',
        executable='cartographer_occupancy_grid_node',
        name='cartographer_occupancy_grid_node',
        output='screen',
        parameters=[{'use_sim_time': use_sim_time}],
        arguments=['-resolution', '0.05']
    )

    # RViz with the official Cartographer config for visualizing the map as it builds
    rviz_config = os.path.join(
        get_package_share_directory('turtlebot3_cartographer'),
        'rviz', 'tb3_cartographer.rviz'
    )
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2_cartographer',
        arguments=['-d', rviz_config],
        parameters=[{'use_sim_time': use_sim_time}],
        output='screen'
    )

    return LaunchDescription([
        declare_use_sim_time_argument,
        cartographer_node,
        occupancy_grid_node,
        rviz_node,
    ])
