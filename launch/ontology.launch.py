import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    package_name = 'startover'

    # 1. Situation Recogniser Node
    situation_node = Node(
        package=package_name,
        executable='situation_node',
        output='screen',
        emulate_tty=True
    )

    # 2. Ontology Graph Traversal + Dispatcher Node
    ontology_node = Node(
        package=package_name,
        executable='ontology_node',
        output='screen',
        emulate_tty=True
    )

    return LaunchDescription([
        situation_node,
        ontology_node
    ])
