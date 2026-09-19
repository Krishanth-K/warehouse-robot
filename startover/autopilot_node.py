import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool
import random
import math

class AutopilotNode(Node):
    def __init__(self):
        super().__init__('autopilot_node')
        
        # Parameters
        self.max_linear_speed = 0.10  # m/s (10 cm/s)
        self.max_angular_speed = 0.5  # rad/s
        self.is_vetoed = False
        self.front_obstacle = False
        
        # Publishers and Subscribers
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel_nav', 10)
        self.scan_sub = self.create_subscription(LaserScan, '/scan', self.scan_callback, 10)
        self.veto_sub = self.create_subscription(Bool, '/ontology_veto', self.veto_callback, 10)
        
        # 10 Hz Control Loop
        self.timer = self.create_timer(0.1, self.control_loop)
        self.change_dir_counter = 0
        self.target_angular = 0.0
        
        self.get_logger().info("Autopilot Node Started. Publishing 0.10 m/s random movement to /cmd_vel_nav.")

    def veto_callback(self, msg):
        self.is_vetoed = msg.data

    def scan_callback(self, msg):
        # Check front sector (+/- 30 degrees) for close obstacles (< 0.45 m)
        if not msg.ranges:
            self.front_obstacle = False
            return
            
        n = len(msg.ranges)
        front_angles = list(range(0, 30)) + list(range(n - 30, n))
        min_dist = float('inf')
        for i in front_angles:
            if i < n:
                r = msg.ranges[i]
                if not math.isnan(r) and not math.isinf(r) and r > 0.05:
                    if r < min_dist:
                        min_dist = r
                        
        self.front_obstacle = (min_dist < 0.45)

    def control_loop(self):
        cmd = Twist()
        
        if self.is_vetoed:
            # Stop immediately if vetoed by ontology
            self.cmd_pub.publish(cmd)
            return

        if self.front_obstacle:
            # Obstacle avoidance: reverse slightly and turn hard
            cmd.linear.x = -0.2
            cmd.angular.z = random.choice([-1.2, 1.2])
            self.cmd_pub.publish(cmd)
            return

        # Change random angular direction every 1.5 seconds (15 ticks)
        self.change_dir_counter += 1
        if self.change_dir_counter >= 15:
            self.change_dir_counter = 0
            self.target_angular = random.uniform(-self.max_angular_speed, self.max_angular_speed)

        # Drive at maximum speed (situation speed filter will clamp to 0.5 m/s when required)
        cmd.linear.x = self.max_linear_speed
        cmd.angular.z = self.target_angular
        
        self.cmd_pub.publish(cmd)

def main(args=None):
    rclpy.init(args=args)
    node = AutopilotNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
