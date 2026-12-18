"""
scan_resampler_node.py

Republish /scan on /scan_fixed with a constant number of beams.

Why: the real robot's lidar driver (coin_d4_driver) sizes `ranges` to however many
points one revolution happened to produce (397..402), and slam_toolbox/Karto locks onto
the first scan's beam count and rejects every scan that differs ("LaserRangeScan contains
N range readings, expected M"). That starves SLAM, /map is never published and
map_saver fails with "Failed to spin map subscription".

Each output beam takes the nearest input beam, so no ranges are invented or averaged.
"""

import math

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

BEAMS = 360


def resample(angle_min, angle_increment, ranges, intensities, beams=BEAMS):
    """Return (ranges, intensities) with exactly `beams` entries covering one full turn.

    Output beam i points at angle_min + i * 2*pi/beams and copies the nearest input beam
    (wrapping around), so it works for any input beam count of at least 1.
    """
    count = len(ranges)
    if count == 0 or angle_increment == 0.0:
        return None
    step = 2.0 * math.pi / beams
    out_r, out_i = [], []
    for i in range(beams):
        j = int(round(i * step / angle_increment)) % count
        out_r.append(ranges[j])
        out_i.append(intensities[j] if intensities else 0.0)
    return out_r, out_i


class ScanResampler(Node):
    def __init__(self):
        super().__init__('scan_resampler')
        self.declare_parameter('input_topic', '/scan')
        self.declare_parameter('output_topic', '/scan_fixed')
        self.declare_parameter('beams', BEAMS)
        self.beams = int(self.get_parameter('beams').value)
        self.pub = self.create_publisher(
            LaserScan, self.get_parameter('output_topic').value, qos_profile_sensor_data)
        self.create_subscription(
            LaserScan, self.get_parameter('input_topic').value, self.on_scan,
            qos_profile_sensor_data)

    def on_scan(self, msg):
        res = resample(msg.angle_min, msg.angle_increment,
                       list(msg.ranges), list(msg.intensities), self.beams)
        if res is None:
            return
        out = LaserScan()
        out.header = msg.header
        out.angle_min = msg.angle_min
        out.angle_increment = 2.0 * math.pi / self.beams
        out.angle_max = out.angle_min + out.angle_increment * (self.beams - 1)
        out.time_increment = msg.time_increment
        out.scan_time = msg.scan_time
        out.range_min = msg.range_min
        out.range_max = msg.range_max
        out.ranges, out.intensities = res
        self.pub.publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = ScanResampler()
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
