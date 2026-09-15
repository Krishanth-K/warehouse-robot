"""
human_detector_node.py

Reads known human positions from robot_coords.yaml and computes
real-time distance from the robot (via /odom). Publishes to /humans:
  "near"  — if any human is within human_proximity_threshold_m
  "far"   — if all humans are beyond the threshold

The situation_node picks up /humans and asserts Human_Proximity_Sit,
which the ontology_node resolves to Safe_Passage_Plan → speed cap 0.3 m/s.
"""

import os
import yaml
import math

import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from std_msgs.msg import String
from ament_index_python.packages import get_package_share_directory


class HumanDetectorNode(Node):
    def __init__(self):
        super().__init__('human_detector')

        # --- Load config -------------------------------------------------
        self.humans = []
        self.threshold = 2.5  # default proximity threshold (metres)
        self._load_config()

        # --- State -------------------------------------------------------
        self.robot_x = 0.0
        self.robot_y = 0.0

        # --- ROS interfaces ----------------------------------------------
        self.create_subscription(Odometry, '/odom', self._odom_cb, 10)
        self.humans_pub = self.create_publisher(String, '/humans', 10)

        # Publish at 5 Hz
        self.create_timer(0.2, self._detect_and_publish)

        self.get_logger().info(
            f"HumanDetector started: tracking {len(self.humans)} workers, "
            f"proximity threshold = {self.threshold} m"
        )
        for h in self.humans:
            self.get_logger().info(
                f"  [{h['name']}] @ ({h['x']}, {h['y']})"
            )

    # ------------------------------------------------------------------
    # Config loading
    # ------------------------------------------------------------------
    def _load_config(self):
        yaml_path = None

        # 1. Try source-tree path (works during development)
        src_path = os.path.join(
            os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
            'config', 'robot_coords.yaml'
        )
        if os.path.exists(src_path):
            yaml_path = src_path
        else:
            # 2. Fall back to installed share path
            try:
                installed = os.path.join(
                    get_package_share_directory('startover'),
                    'config', 'robot_coords.yaml'
                )
                if os.path.exists(installed):
                    yaml_path = installed
            except Exception:
                pass

        if yaml_path is None:
            self.get_logger().warn("robot_coords.yaml not found — no humans tracked.")
            return

        try:
            with open(yaml_path, 'r') as f:
                cfg = yaml.safe_load(f)
            self.humans = cfg.get('humans', [])
            self.threshold = cfg.get('human_proximity_threshold_m', 2.5)
            self.get_logger().info(f"Loaded config from: {yaml_path}")
        except Exception as e:
            self.get_logger().error(f"Failed to parse robot_coords.yaml: {e}")

    # ------------------------------------------------------------------
    # Callbacks
    # ------------------------------------------------------------------
    def _odom_cb(self, msg: Odometry):
        self.robot_x = msg.pose.pose.position.x
        self.robot_y = msg.pose.pose.position.y

    def _detect_and_publish(self):
        closest_name = None
        closest_dist = float('inf')

        for human in self.humans:
            dist = math.hypot(self.robot_x - human['x'],
                              self.robot_y - human['y'])
            if dist < closest_dist:
                closest_dist = dist
                closest_name = human['name']

        msg = String()
        if closest_dist <= self.threshold:
            msg.data = 'near'
            self.get_logger().info(
                f"[HumanDetector] {closest_name} is NEAR ({closest_dist:.2f} m) — publishing 'near'",
                throttle_duration_sec=2.0
            )
        else:
            msg.data = 'far'

        self.humans_pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = HumanDetectorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
