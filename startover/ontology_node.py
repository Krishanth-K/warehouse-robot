import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Odometry
import os
import sys

# Inject pyenv venv site-packages for owlready2 compatibility
venv_path = '/home/krish/.pyenv/versions/3.11.0/envs/webots-venv/lib/python3.11/site-packages'
if venv_path not in sys.path:
    sys.path.append(venv_path)

from owlready2 import *
import time

class OntologyNode(Node):
    def __init__(self):
        super().__init__('ontology_node')
        
        # 1. Load the Ontology
        # First try the source directory, then the install share directory
        onto_path = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'ontology', 'warehouse.owl')
        if not os.path.exists(onto_path):
            from ament_index_python.packages import get_package_share_directory
            onto_path = os.path.join(get_package_share_directory('startover'), 'ontology', 'warehouse.owl')
        
        self.get_logger().info(f"Loading ontology from: {onto_path}")
        try:
            self.onto = get_ontology(f"file://{onto_path}").load()
            self.get_logger().info("Ontology loaded successfully.")
        except Exception as e:
            self.get_logger().error(f"Failed to load ontology: {e}")
            return

        # 2. Individuals
        self.robot = self.onto.search_one(name="my_robot")
        self.loading_dock = self.onto.search_one(name="loading_dock")
        self.shelf_1 = self.onto.search_one(name="shelf_1")
        self.shelf_2 = self.onto.search_one(name="shelf_2")

        # 3. State
        self.current_pos = (0.0, 0.0)
        self.last_reasoning_time = time.time()
        self.is_navigating = False

        # 4. ROS Interfaces
        self.odom_sub = self.create_subscription(Odometry, '/odom', self.odom_callback, 10)
        self.nav_client = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        
        # Reasoning Timer (every 5 seconds)
        self.reason_timer = self.create_timer(5.0, self.reason)

    def odom_callback(self, msg):
        self.current_pos = (msg.pose.pose.position.x, msg.pose.pose.position.y)
        self.update_location_in_onto()

    def update_location_in_onto(self):
        x, y = self.current_pos
        new_loc = None
        
        # Simple Semantic Mapping
        if -1.0 <= x <= 1.0 and -1.0 <= y <= 1.0:
            new_loc = self.loading_dock
        elif 2.5 <= x <= 3.5 and 0.5 <= y <= 1.5:
            new_loc = self.shelf_1
        elif 2.5 <= x <= 3.5 and -1.5 <= y <= -0.5:
            new_loc = self.shelf_2
        
        if new_loc and self.robot.is_at != [new_loc]:
            with self.onto:
                self.robot.is_at = [new_loc]
                self.get_logger().info(f"Ontology Update: Robot is now at {new_loc.name}")

    def reason(self):
        if self.is_navigating:
            return

        # Simple logic: If at Loading Dock and IDLE, go to Shelf 1
        if self.loading_dock in self.robot.is_at:
            if "IDLE" in self.robot.has_status:
                self.get_logger().info("Reasoning: Robot is IDLE at Loading Dock. Sending to Shelf 1...")
                self.send_goal(3.0, 1.0)
        
        # If at Shelf 1, go to Shelf 2
        elif self.shelf_1 in self.robot.is_at:
             self.get_logger().info("Reasoning: Robot reached Shelf 1. Sending to Shelf 2...")
             self.send_goal(3.0, -1.0)

        # If at Shelf 2, return to Loading Dock
        elif self.shelf_2 in self.robot.is_at:
             self.get_logger().info("Reasoning: Robot reached Shelf 2. Returning to Loading Dock...")
             self.send_goal(0.0, 0.0)

    def send_goal(self, x, y):
        if not self.nav_client.wait_for_server(timeout_sec=1.0):
            self.get_logger().error("Nav2 server not available!")
            return

        self.is_navigating = True
        goal_msg = NavigateToPose.Goal()
        goal_msg.pose.header.frame_id = 'map'
        goal_msg.pose.header.stamp = self.get_clock().now().to_msg()
        goal_msg.pose.pose.position.x = x
        goal_msg.pose.pose.position.y = y
        goal_msg.pose.pose.orientation.w = 1.0

        self.get_logger().info(f"Sending goal to ({x}, {y})")
        
        send_goal_future = self.nav_client.send_goal_async(goal_msg)
        send_goal_future.add_done_callback(self.goal_response_callback)

    def goal_response_callback(self, future):
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().info("Goal rejected!")
            self.is_navigating = False
            return

        self.get_logger().info("Goal accepted!")
        get_result_future = goal_handle.get_result_async()
        get_result_future.add_done_callback(self.get_result_callback)

    def get_result_callback(self, future):
        result = future.result().result
        self.get_logger().info(f"Navigation finished with result: {result}")
        self.is_navigating = False

def main(args=None):
    rclpy.init(args=args)
    node = OntologyNode()
    if rclpy.ok():
        rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
