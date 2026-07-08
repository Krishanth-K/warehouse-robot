import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from nav_msgs.msg import Odometry, Path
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
        self.path_crosses_restricted = False
        self.arm_status = "IDLE"
        self.start_time = self.get_clock().now()

        # 3. ROS Subscriptions
        self.odom_sub = self.create_subscription(Odometry, '/odom', self.odom_callback, 10)
        self.humans_sub = self.create_subscription(String, '/humans', self.humans_callback, 10)
        self.plan_sub = self.create_subscription(Path, '/plan', self.plan_callback, 10)
        self.arm_status_sub = self.create_subscription(String, '/arm/status', self.arm_status_callback, 10)

        # 4. ROS Publishers
        self.situation_pub = self.create_publisher(String, '/active_situation', 10)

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

    def plan_callback(self, msg):
        # Check if the Nav2 plan path crosses the restricted zone polygon from config
        poly = None
        if 'zones' in self.coords and 'restricted_area' in self.coords['zones']:
            try:
                poly = self.coords['zones']['restricted_area'][0]['polygon']
            except Exception:
                pass
        
        if poly is None:
            poly = self.coords['restricted_zone']['polygon']

        crosses = False
        for pose_stamped in msg.poses:
            px = pose_stamped.pose.position.x
            py = pose_stamped.pose.position.y
            if self.is_point_in_polygon(px, py, poly):
                crosses = True
                break
        self.path_crosses_restricted = crosses

    def arm_status_callback(self, msg):
        self.arm_status = msg.data.upper().strip()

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
        elif self.path_crosses_restricted:
            msg.data = "Restricted_Zone_Path_Sit"
        else:
            # Distance calculations
            th = self.coords['proximity_threshold_m']
            dist_base = ((self.current_x - self.coords['base_station']['x'])**2 +
                         (self.current_y - self.coords['base_station']['y'])**2)**0.5
            dist_shelf = ((self.current_x - self.coords['shelf']['x'])**2 +
                          (self.current_y - self.coords['shelf']['y'])**2)**0.5
            dist_line = ((self.current_x - self.coords['assembly_line']['x'])**2 +
                         (self.current_y - self.coords['assembly_line']['y'])**2)**0.5

            # Mission stages
            uptime = (self.get_clock().now() - self.start_time).nanoseconds / 1e9

            if uptime < 5.0:
                # Startup phase
                msg.data = "System_Startup_Sit"
            elif self.arm_status == "HELD":
                if dist_line < th:
                    msg.data = "At_Assembly_Line_Sit"
                else:
                    msg.data = "Holding_Box_Sit"
            elif self.arm_status == "PLACED" and dist_line < th:
                msg.data = "Mission_Complete_Sit"
            elif dist_shelf < th and self.arm_status != "HELD":
                msg.data = "Box_Lift_Ready_Sit"
            elif dist_base < th and self.arm_status == "IDLE":
                msg.data = "At_Base_Station_Sit"
            elif dist_line < th and self.arm_status == "IDLE":
                # Arrived at line, but might not have picked or already finished
                msg.data = "At_Assembly_Line_Sit"
            else:
                # In transit - we don't assert a base situation
                msg.data = ""

        # Publish the identified active situation
        self.situation_pub.publish(msg)

def main(args=None):
    rclpy.init(args=args)
    node = SituationNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

if __name__ == '__main__':
    main()
