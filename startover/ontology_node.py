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
        
        # 1. Load the Ontology (High-Fidelity Integrated version)
        self.onto_path = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'ontology', 'EWHR_integrated.owl')
        if not os.path.exists(self.onto_path):
            from ament_index_python.packages import get_package_share_directory
            try:
                self.onto_path = os.path.join(get_package_share_directory('startover'), 'ontology', 'EWHR_integrated.owl')
            except:
                pass
        
        self.get_logger().info(f"Loading integrated ontology from: {self.onto_path}")
        try:
            self.onto = get_ontology(f"file://{self.onto_path}").load()
            self.get_logger().info("Ontology loaded successfully.")
        except Exception as e:
            self.get_logger().error(f"Failed to load integrated ontology: {e}")
            return

        # 2. Namespace & Core Individuals
        with self.onto:
            # Sync classes with the ontology namespace
            self.Robot = self.onto.Robot
            self.Waypoint = self.onto.Waypoint
            self.Situation = self.onto.Situation
            
            # Map individuals
            self.robot = self.onto.PR2_001
            self.base_sit = self.onto.At_Base_Station_Sit
            self.mission_complete_sit = self.onto.Mission_Complete_Sit
            
            # Extract Navigation Goals (Waypoints)
            self.waypoints = sorted(
                self.onto.search(type=self.Waypoint),
                key=lambda w: getattr(w, "hasOrder", [99])[0] if hasattr(w, "hasOrder") else 99
            )
            
            # Ensure is_at and executes exist for our bridge
            if not hasattr(self.onto, "is_at"):
                class is_at(ObjectProperty): pass
            if not hasattr(self.onto, "executes"):
                class executes(ObjectProperty): pass

        # 3. State
        self.current_pos = (0.0, 0.0)
        self.is_navigating = False
        self.waypoint_index = 0

        # Debug Waypoints
        for wp in self.waypoints:
            x = wp.hasX[0] if hasattr(wp, "hasX") and wp.hasX else 0.0
            y = wp.hasY[0] if hasattr(wp, "hasY") and wp.hasY else 0.0
            self.get_logger().info(f"Found Waypoint: {wp.name} at ({x}, {y})")

        # 4. ROS Interfaces
        self.odom_sub = self.create_subscription(Odometry, '/odom', self.odom_callback, 10)
        self.nav_client = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        
        # Reasoning Timer (every 5 seconds)
        self.reason_timer = self.create_timer(5.0, self.reason)

    def odom_callback(self, msg):
        self.current_pos = (msg.pose.pose.position.x, msg.pose.pose.position.y)
        # In a real system, we'd update 'is_at' here based on proximity to waypoints
        self.update_semantic_state()

    def update_semantic_state(self):
        """Update robot's location state relative to ontology waypoints."""
        if not self.robot or not self.waypoints: return
        
        rx, ry = self.current_pos
        closest_wp = None
        min_dist = 1.0 # 1 meter proximity threshold
        
        for wp in self.waypoints:
            wx = float(wp.hasX[0]) if wp.hasX else 0.0
            wy = float(wp.hasY[0]) if wp.hasY else 0.0
            dist = ((rx - wx)**2 + (ry - wy)**2)**0.5
            if dist < min_dist:
                closest_wp = wp
                break
        
        if closest_wp and self.robot.is_at != [closest_wp]:
            with self.onto:
                self.robot.is_at = [closest_wp]
                self.get_logger().info(f"Ontology Update: Robot reached {closest_wp.name}")

    def reason(self):
        if self.is_navigating or not self.robot:
            return

        # Start mission if at base
        if self.waypoint_index < len(self.waypoints):
            target_wp = self.waypoints[self.waypoint_index]
            tx = float(target_wp.hasX[0]) if target_wp.hasX else 0.0
            ty = float(target_wp.hasY[0]) if target_wp.hasY else 0.0
            
            self.get_logger().info(f"Mission Progress: Moving to {target_wp.name} ({tx}, {ty})")
            self.send_goal(tx, ty)
            self.waypoint_index += 1
        elif self.waypoint_index == len(self.waypoints):
            self.get_logger().info("Mission Complete according to Ontology Waypoints.")
            self.waypoint_index += 1 # Stop repeating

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
            self.is_navigating = False
            return
        get_result_future = goal_handle.get_result_async()
        get_result_future.add_done_callback(self.get_result_callback)

    def get_result_callback(self, future):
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
