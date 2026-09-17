import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from nav_msgs.msg import Odometry, Path
from sensor_msgs.msg import LaserScan
import yaml
import os
from ament_index_python.packages import get_package_share_directory

class SituationNode(Node):
    def __init__(self):
        super().__init__('situation_node')
        
        # 1. Load coordinates configuration
        self.coords = {
            'base_station': {'x': 0.0, 'y': 0.0},
            'shelf': {'x': 4.0, 'y': 1.5},
            'assembly_line': {'x': -3.0, 'y': 2.0},
            'restricted_zone': {
                'polygon': [[1.0, 3.0], [3.0, 3.0], [3.0, 5.0], [1.0, 5.0]]
            },
            'proximity_threshold_m': 1.0
        }
        
        # Try loading coords from YAML file
        pkg_dir = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
        yaml_path = os.path.join(pkg_dir, 'config', 'robot_coords.yaml')
        if not os.path.exists(yaml_path):
            try:
                yaml_path = os.path.join(get_package_share_directory('startover'), 'config', 'robot_coords.yaml')
            except Exception:
                pass
                
        if os.path.exists(yaml_path):
            self.get_logger().info(f"Loading spatial config from: {yaml_path}")
            try:
                with open(yaml_path, 'r') as f:
                    loaded_coords = yaml.safe_load(f)
                    if loaded_coords:
                        self.coords.update(loaded_coords)
            except Exception as e:
                self.get_logger().error(f"Failed to parse robot_coords.yaml: {e}")
        else:
            self.get_logger().warn(f"robot_coords.yaml not found at {yaml_path}. Using defaults.")

        # 2. Setup internal state
        self.current_x = 0.0
        self.current_y = 0.0
        self.human_near = False
        self.obstacle_detected = False
        self.obstacle_first_detected_time = None
        self.yield_timeout_sec = 10.0
        self.path_crosses_restricted = False
        self.start_time = self.get_clock().now()
        self.last_plan_time = self.get_clock().now()
        self.last_scan_time = self.get_clock().now()
        
        # 3. ROS Subscriptions
        self.odom_sub = self.create_subscription(Odometry, '/odom', self.odom_callback, 10)
        self.humans_sub = self.create_subscription(String, '/humans', self.humans_callback, 10)
        self.plan_sub = self.create_subscription(Path, '/plan', self.plan_callback, 10)
        self.scan_sub = self.create_subscription(LaserScan, '/scan', self.scan_callback, 10)
        
        # 4. ROS Publishers
        self.situation_pub = self.create_publisher(String, '/active_situation', 10)
        
        # Simulated Humans publisher
        self.humans_pub = self.create_publisher(String, '/humans', 10)
        self._human_pulse_on = False
        
        # 5. Timer to publish active situation (e.g. 0.5s frequency)
        self.pub_timer = self.create_timer(0.5, self.determine_and_publish_situation)
        self.get_logger().info("Situation Recogniser Node Initialized.")

    def odom_callback(self, msg):
        self.current_x = msg.pose.pose.position.x
        self.current_y = msg.pose.pose.position.y

    def humans_callback(self, msg):
        # Assert proximity if message content indicates human is close
        data = msg.data.lower().strip()
        if data in ['near', 'proximity', 'close', 'true'] or (len(data) > 0 and data not in ['far', 'none', 'false', 'clear']):
            self.human_near = True
        else:
            self.human_near = False

    def scan_callback(self, msg):
        # Inspect front arc (e.g. ±30° around 0° angle) for obstacles within 0.8 meters
        if not msg.ranges:
            return
        
        num_ranges = len(msg.ranges)
        # Check indices near front (index 0 and end of array for 360 LIDAR, or middle for 180 LIDAR)
        front_arc_indices = list(range(0, min(30, num_ranges))) + list(range(max(0, num_ranges - 30), num_ranges))
        
        obstacle_in_front = False
        threshold_m = 0.8
        
        for idx in front_arc_indices:
            r = msg.ranges[idx]
            if msg.range_min < r < threshold_m:
                obstacle_in_front = True
                break
                
        if obstacle_in_front:
            if not self.obstacle_detected:
                self.obstacle_detected = True
                self.obstacle_first_detected_time = self.get_clock().now()
            self.last_scan_time = self.get_clock().now()
        else:
            # Clear scan obstacle flag if clear for 2 seconds
            if (self.get_clock().now() - self.last_scan_time).nanoseconds / 1e9 > 2.0:
                self.obstacle_detected = False
                self.obstacle_first_detected_time = None

    def plan_callback(self, msg):
        self.last_plan_time = self.get_clock().now()
        # Check if the Nav2 plan path crosses the restricted zone polygon
        poly = self.coords['restricted_zone']['polygon']
        crosses = False
        for pose_stamped in msg.poses:
            px = pose_stamped.pose.position.x
            py = pose_stamped.pose.position.y
            if self.is_point_in_polygon(px, py, poly):
                crosses = True
                break
        self.path_crosses_restricted = crosses

    def is_point_in_polygon(self, x, y, poly):
        n = len(poly)
        inside = False
        p1x, p1y = poly[0]
        for i in range(n + 1):
            p2x, p2y = poly[i % n]
            if y > min(p1y, p2y):
                if y <= max(p1y, p2y):
                    if x <= max(p1x, p2x):
                        if p1y != p2y:
                            xinters = (y - p1y) * (p2x - p1x) / (p2y - p1y) + p1x
                        if p1x == p2x or x <= xinters:
                            inside = not inside
            p1x, p1y = p2x, p2y
        return inside

    def determine_and_publish_situation(self):
        msg = String()
        
        # Determine active situation based on prioritized conditions
        if self.human_near:
            msg.data = "Human_Proximity_Sit"
        elif self.obstacle_detected:
            # Measure how long obstacle has been present in front
            if self.obstacle_first_detected_time is not None:
                elapsed_yield = (self.get_clock().now() - self.obstacle_first_detected_time).nanoseconds / 1e9
            else:
                elapsed_yield = 0.0

            if elapsed_yield < self.yield_timeout_sec:
                # Stage 1: Yield and wait for obstacle to clear
                msg.data = "Human_Proximity_Sit"
                self.get_logger().info(f"[SITUATION] Obstacle in front — Yielding & waiting ({elapsed_yield:.1f}s / {self.yield_timeout_sec}s)...", throttle_duration_sec=1.0)
            else:
                # Stage 2: Obstacle persisted after yield window -> Escalate to Restricted_Zone_Path_Sit for trajectory re-planning
                msg.data = "Restricted_Zone_Path_Sit"
                self.get_logger().warn("[SITUATION] Obstacle persisted after yield timeout! Escalating to Restricted_Zone_Path_Sit for rerouting.", throttle_duration_sec=2.0)
        elif self.path_crosses_restricted:
            # Check for plan staleness
            if (self.get_clock().now() - self.last_plan_time).nanoseconds / 1e9 > 5.0:
                self.path_crosses_restricted = False
            else:
                msg.data = "Restricted_Zone_Path_Sit"
        
        if not msg.data:
            # Distance calculations
            th = self.coords['proximity_threshold_m']
            dist_base = ((self.current_x - self.coords['base_station']['x'])**2 + 
                         (self.current_y - self.coords['base_station']['y'])**2)**0.5
            dist_shelf = ((self.current_x - self.coords['shelf']['x'])**2 + 
                          (self.current_y - self.coords['shelf']['y'])**2)**0.5
            dist_line = ((self.current_x - self.coords['assembly_line']['x'])**2 + 
                          (self.current_y - self.coords['assembly_line']['y'])**2)**0.5
            
            # Dynamic continuous canonical OWL workflow situation determination
            if dist_base < th:
                msg.data = "Authorization_Required_Sit"
            else:
                msg.data = "At_Base_Station_Sit"

        # Publish the identified active situation dynamically
        self.situation_pub.publish(msg)

def main(args=None):
    rclpy.init(args=args)
    node = SituationNode()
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
