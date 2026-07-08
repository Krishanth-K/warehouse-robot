import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist, TwistStamped

class TwistStamper(Node):
    def __init__(self):
        super().__init__('twist_stamper')
        self.subscription = self.create_subscription(
            Twist,
            'cmd_vel_in',
            self.listener_callback,
            10)
        self.publisher = self.create_publisher(TwistStamped, 'cmd_vel_out', 10)

    def listener_callback(self, msg):
        msg_stamped = TwistStamped()
        msg_stamped.header.stamp = self.get_clock().now().to_msg()
        msg_stamped.header.frame_id = 'base_link'
        msg_stamped.twist = msg
        self.publisher.publish(msg_stamped)

def main(args=None):
    rclpy.init(args=args)
    twist_stamper = TwistStamper()
    rclpy.spin(twist_stamper)
    twist_stamper.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
