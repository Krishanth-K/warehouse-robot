"""Find the robot on the map at startup, without "2D Pose Estimate".

Asks AMCL to spread its particles over the whole map
(/reinitialize_global_localization), then turns the robot slowly in place
while AMCL matches scans to the map. Stops as soon as AMCL's pose is
confident, or after max_turns full turns, and always ends with a zero
velocity. Publishes straight to /cmd_vel: run it before sending Nav2 goals,
with teleop closed on the robot.
"""
import math
import time

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped, Twist
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_srvs.srv import Empty


class AutoLocalize(Node):
    def __init__(self):
        super().__init__('auto_localize')
        self.angular_speed = self.declare_parameter('angular_speed', 0.4).value  # rad/s
        self.max_turns = self.declare_parameter('max_turns', 2.0).value
        self.xy_std_ok = self.declare_parameter('xy_std_ok', 0.15).value          # m
        self.yaw_std_ok = self.declare_parameter('yaw_std_ok', 0.15).value        # rad
        self.min_turn = self.declare_parameter('min_turn', math.pi).value         # rad before trusting a result

        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        amcl_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                              reliability=ReliabilityPolicy.RELIABLE)
        self.pose = None
        self.create_subscription(PoseWithCovarianceStamped, '/amcl_pose', self.pose_cb, amcl_qos)
        self.scan_seen = False
        self.create_subscription(LaserScan, '/scan', self.scan_cb, qos_profile_sensor_data)
        self.global_loc = self.create_client(Empty, '/reinitialize_global_localization')

    def pose_cb(self, msg):
        self.pose = msg

    def scan_cb(self, _msg):
        self.scan_seen = True

    def spin_for(self, seconds):
        end = time.monotonic() + seconds
        while rclpy.ok() and time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.05)

    def stds(self):
        c = self.pose.pose.covariance
        return math.sqrt(max(c[0], 0.0) + max(c[7], 0.0)), math.sqrt(max(c[35], 0.0))

    def stop(self):
        for _ in range(5):
            self.cmd_pub.publish(Twist())
            time.sleep(0.05)

    def run(self):
        log = self.get_logger()
        log.info('Waiting for AMCL and /scan...')
        while rclpy.ok() and not (self.global_loc.service_is_ready() and self.scan_seen):
            self.spin_for(0.5)

        log.info('Spreading AMCL particles over the whole map...')
        future = self.global_loc.call_async(Empty.Request())
        while rclpy.ok() and not future.done():
            self.spin_for(0.1)
        self.pose = None

        log.info(f'Turning in place at {self.angular_speed:.2f} rad/s to find the robot '
                 f'(up to {self.max_turns:g} turns). Keep the area clear.')
        twist = Twist()
        twist.angular.z = float(self.angular_speed)
        turned, last, ok = 0.0, time.monotonic(), False
        try:
            while rclpy.ok() and turned < self.max_turns * 2.0 * math.pi:
                self.cmd_pub.publish(twist)
                self.spin_for(0.1)
                now = time.monotonic()
                turned += abs(self.angular_speed) * (now - last)
                last = now
                if self.pose is not None and turned >= self.min_turn:
                    xy, yaw = self.stds()
                    if xy < self.xy_std_ok and yaw < self.yaw_std_ok:
                        ok = True
                        break
        finally:
            self.stop()

        if self.pose is None:
            log.error('AMCL published no pose. Set "2D Pose Estimate" in RViz.')
            return False
        p = self.pose.pose.pose
        yaw_deg = math.degrees(2.0 * math.atan2(p.orientation.z, p.orientation.w))
        xy, yaw = self.stds()
        msg = (f'x={p.position.x:.2f} y={p.position.y:.2f} heading={yaw_deg:.0f} deg '
               f'(std {xy:.2f} m, {math.degrees(yaw):.0f} deg)')
        if ok:
            log.info(f'Localized: {msg}. Ready for Nav2 goals.')
        else:
            log.warn(f'Not confident after {self.max_turns:g} turns: {msg}. '
                     'Check the scan matches the walls, or set "2D Pose Estimate" in RViz.')
        return ok


def main(args=None):
    rclpy.init(args=args)
    node = AutoLocalize()
    try:
        node.run()
    except KeyboardInterrupt:
        node.stop()
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
