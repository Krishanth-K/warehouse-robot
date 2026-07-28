import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from std_msgs.msg import Float32
import math

class CmdVelFilter(Node):
    def __init__(self):
        super().__init__('cmd_vel_filter')
        self.speed_limit = 1.5  # default max m/s
        self.create_subscription(Twist,  '/cmd_vel_nav',    self.vel_callback,   10)
        self.create_subscription(Twist,  '/cmd_vel_teleop', self.vel_callback,   10)
        self.create_subscription(Float32, '/speed_limit',   self.limit_callback, 10)
        self.pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.get_logger().info("CmdVel Filter Node started. Forwarding /cmd_vel_nav & /cmd_vel_teleop -> /cmd_vel with speed limit.")

    def limit_callback(self, msg):
        if msg.data != self.speed_limit:
            self.speed_limit = msg.data
            self.get_logger().info(f"Speed limit updated to {self.speed_limit} m/s")

    def vel_callback(self, msg):
        # Clamp linear.x to the current speed limit
        limited = Twist()
        speed = msg.linear.x
        if abs(speed) > self.speed_limit:
            speed = math.copysign(self.speed_limit, speed)
        limited.linear.x = speed
        limited.angular.z = msg.angular.z   # angular unchanged
        self.pub.publish(limited)

def main(args=None):
    rclpy.init(args=args)
    node = CmdVelFilter()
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
