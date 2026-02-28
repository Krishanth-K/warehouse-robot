import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, SetEnvironmentVariable, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import EnvironmentVariable, LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory('startover')
    model_path = os.path.join(pkg_share, 'models', 'tugbot', 'model.sdf')
    default_world_path = os.path.join(pkg_share, 'worlds', 'empty.world.sdf')
    bridge_config = os.path.join(pkg_share, 'config', 'gz_bridge.yaml')
    default_rviz_config = os.path.join(pkg_share, 'config', 'lidar.rviz')
    models_dir = os.path.join(pkg_share, 'models')

    world = LaunchConfiguration('world')
    start_rviz = LaunchConfiguration('start_rviz')
    rviz_config = LaunchConfiguration('rviz_config')
    spawn_x = LaunchConfiguration('spawn_x')
    spawn_y = LaunchConfiguration('spawn_y')
    spawn_z = LaunchConfiguration('spawn_z')


    gz_resource_path = SetEnvironmentVariable(
        name='GZ_SIM_RESOURCE_PATH',
        value=[models_dir, ':', EnvironmentVariable('GZ_SIM_RESOURCE_PATH', default_value='')],
    )

    gz_sim_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory('ros_gz_sim'),
                'launch',
                'gz_sim.launch.py',
            )
        ),
        launch_arguments={'gz_args': ['-r ', world]}.items(),
    )

    spawn_tugbot = Node(
        package='ros_gz_sim',
        executable='create',
        output='screen',
        arguments=[
            '-name', 'tugbot',
            '-file', model_path,
            '-x', spawn_x,
            '-y', spawn_y,
            '-z', spawn_z,
        ],
    )

    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        output='screen',
        parameters=[
            {'config_file': bridge_config},
            {'qos_overrides./tf_static.publisher.durability': 'transient_local'},
        ],
    )

    rviz = Node(
        package='rviz2',
        executable='rviz2',
        output='screen',
        arguments=['-d', rviz_config],
        parameters=[{'use_sim_time': True}],
        condition=IfCondition(start_rviz),
    )

    scan_front_static_tf = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        arguments=[
            '0.221', '0.0', '0.1404', '0', '0', '0',
            'tugbot',
            'tugbot/scan_front/scan_front',
        ],
        output='screen',
    )

    scan_back_static_tf = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        arguments=[
            '-0.2075', '0.0', '0.205', '0', '0', '3.141592654',
            'tugbot',
            'tugbot/scan_back/scan_back',
        ],
        output='screen',
    )

    scan_omni_static_tf = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        arguments=[
            '-0.1855', '0.0', '0.5318', '0', '0', '0',
            'tugbot',
            'tugbot/scan_omni/scan_omni',
        ],
        output='screen',
    )

    delayed_start = TimerAction(
        period=5.0,
        actions=[
            scan_front_static_tf,
            scan_back_static_tf,
            scan_omni_static_tf,
            spawn_tugbot,
            bridge,
            rviz,
        ],
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'world',
            default_value=default_world_path,
            description='Absolute path to the SDF world file.',
        ),
        DeclareLaunchArgument(
            'start_rviz',
            default_value='true',
            description='Whether to auto-start RViz2.',
        ),
        DeclareLaunchArgument(
            'rviz_config',
            default_value=default_rviz_config,
            description='Absolute path to RViz2 config file.',
        ),
        DeclareLaunchArgument('spawn_x', default_value='0.0'),
        DeclareLaunchArgument('spawn_y', default_value='0.0'),
        DeclareLaunchArgument('spawn_z', default_value='0.25'),
        gz_resource_path,
        gz_sim_launch,
        delayed_start,
    ])
