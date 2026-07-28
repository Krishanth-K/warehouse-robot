import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, DeclareLaunchArgument, SetEnvironmentVariable, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

def generate_launch_description():

    package_name = 'startover'

    # Get directory paths
    pkg_share = get_package_share_directory(package_name)
    tb3_gazebo_share = get_package_share_directory('turtlebot3_gazebo')

    # Add worlds, models, and turtlebot3_gazebo meshes resource paths to GZ_SIM_RESOURCE_PATH
    gz_resource_path = SetEnvironmentVariable(
        name='GZ_SIM_RESOURCE_PATH',
        value=os.path.join(pkg_share, 'worlds') + ':' + \
              os.path.join(pkg_share, 'models') + ':' + \
              os.path.join(tb3_gazebo_share, 'models')
    )

    # Declare world launch argument
    declare_world_cmd = DeclareLaunchArgument(
        'world',
        default_value=os.path.join(pkg_share, 'worlds', 'warehouse.world'),
        description='Full path to world model file to load'
    )

    # Include Gazebo Sim
    world_file = LaunchConfiguration('world')
    gazebo_ros_gz_sim_path = get_package_share_directory('ros_gz_sim')
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([os.path.join(
            gazebo_ros_gz_sim_path, 'launch', 'gz_sim.launch.py')]),
        launch_arguments={'gz_args': ['-r ', world_file]}.items()
    )

    # Include custom Robot State Publisher
    robot_state_publisher = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_share, 'launch', 'rsp.launch.py')
        ),
        launch_arguments={'use_sim_time': 'true'}.items()
    )

    # Spawn the Burger robot from our local SDF model file
    model_sdf_path = os.path.join(pkg_share, 'models', 'turtlebot3_burger', 'model.sdf')
    spawn_turtlebot = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=[
            '-file', model_sdf_path,
            '-name', 'turtlebot3_burger',
            '-x', '0.0',
            '-y', '0.0',
            '-z', '0.05'
        ],
        output='screen'
    )

    # ROS-Gazebo Parameter Bridge using our own configuration file
    bridge_params = os.path.join(pkg_share, 'config', 'turtlebot3_burger_bridge.yaml')
    ros_gz_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=[
            '--ros-args',
            '-p', f'config_file:={bridge_params}'
        ],
        output='screen'
    )

    # Include RViz
    rviz = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_share, 'launch', 'view_robot.launch.py')
        )
    )

    # Include Ontology
    ontology_launch = TimerAction(
        period=5.0,
        actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(pkg_share, 'launch', 'ontology.launch.py')
                )
            )
        ]
    )

    # Include cmd_vel_filter for speed limits
    cmd_vel_filter = Node(
        package=package_name,
        executable='cmd_vel_filter_node',
        output='screen',
        emulate_tty=True
    )

    # Include SLAM (publishes /map topic and map→odom TF required by Nav2)
    slam_launch = TimerAction(
        period=7.0,
        actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(pkg_share, 'launch', 'slam.launch.py')
                ),
                launch_arguments={'use_sim_time': 'true'}.items()
            )
        ]
    )

    # Include Navigation
    navigation_launch = TimerAction(
        period=10.0,
        actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(pkg_share, 'launch', 'navigation.launch.py')
                ),
                launch_arguments={
                    'use_sim_time': 'true',
                }.items()
            )
        ]
    )

    # Web UI Telemetry Dashboard Server
    ui_server = Node(
        package=package_name,
        executable='ontology_ui_server',
        output='screen',
        emulate_tty=True
    )

    return LaunchDescription([
        gz_resource_path,
        declare_world_cmd,
        gazebo,
        robot_state_publisher,
        spawn_turtlebot,
        ros_gz_bridge,
        rviz,
        ontology_launch,
        cmd_vel_filter,
        slam_launch,
        navigation_launch,
        ui_server
    ])
