import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node

def generate_launch_description():
    package_name = 'startover'
    pkg_share = get_package_share_directory(package_name)

    # 1. Include SLAM (slam_toolbox)
    slam_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(pkg_share, 'launch', 'slam.launch.py')),
        launch_arguments={'use_sim_time': 'true'}.items()
    )

    # 2. Include Navigation (Nav2)
    navigation_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(pkg_share, 'launch', 'navigation.launch.py')),
        launch_arguments={'use_sim_time': 'true'}.items()
    )

    # 3. Situation Recogniser Node
    situation_node = Node(
        package=package_name,
        executable='situation_node',
        output='screen',
        emulate_tty=True
    )

    # 4. Ontology Graph Traversal + Dispatcher Node
    ontology_node = Node(
        package=package_name,
        executable='ontology_node',
        output='screen',
        emulate_tty=True
    )

    return LaunchDescription([
        slam_launch,
        navigation_launch,
        situation_node,
        ontology_node
    ])
