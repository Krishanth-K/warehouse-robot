"""Resample /scan to a fixed number of readings and publish it on /scan_fixed.

The real TurtleBot3's LDS-03 LiDAR returns 400 or 401 readings per scan,
changing from one scan to the next. slam_toolbox rejects every scan whose
count differs from the first one ("LaserRangeScan contains 401 range
readings, expected 402"), so it never builds a map. Each output reading is
the input reading nearest in angle.
"""
import math

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan


class ScanNormalizer(Node):
    def __init__(self):
        super().__init__('scan_normalizer')
        self.num_readings = self.declare_parameter('num_readings', 360).value
        self.pub = self.create_publisher(LaserScan, '/scan_fixed', qos_profile_sensor_data)
        self.create_subscription(LaserScan, '/scan', self.callback, qos_profile_sensor_data)
        self.get_logger().info(f'Resampling /scan to {self.num_readings} readings on /scan_fixed')

    def callback(self, msg):
        n_in = len(msg.ranges)
        if n_in == 0 or msg.angle_increment == 0.0:
            return
        n_out = self.num_readings
        inc_out = 2.0 * math.pi / n_out

        out = LaserScan()
        out.header = msg.header
        out.angle_min = msg.angle_min
        out.angle_increment = inc_out
        out.angle_max = msg.angle_min + inc_out * (n_out - 1)
        out.scan_time = msg.scan_time
        out.time_increment = msg.scan_time / n_out if msg.scan_time > 0.0 else 0.0
        out.range_min = msg.range_min
        out.range_max = msg.range_max

        has_intensity = len(msg.intensities) == n_in
        ranges = [0.0] * n_out
        intensities = [0.0] * n_out if has_intensity else []
        for i in range(n_out):
            j = int(round(i * inc_out / msg.angle_increment)) % n_in
            ranges[i] = msg.ranges[j]
            if has_intensity:
                intensities[i] = msg.intensities[j]
        out.ranges = ranges
        out.intensities = intensities
        self.pub.publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = ScanNormalizer()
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
