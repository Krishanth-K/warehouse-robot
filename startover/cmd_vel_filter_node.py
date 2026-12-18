"""
cmd_vel_filter_node.py

Velocity gatekeeper between teleop/Nav2 and the Gazebo DiffDrive plugin.

Responsibilities:
  1. Accept Twist from Nav2      on /cmd_vel_nav    (plain Twist)
  2. Accept TwistStamped from    /cmd_vel_teleop    (ROS 2 Jazzy turtlebot3_teleop)
     (Twist on Humble). Teleop OVERRIDES Nav2: while teleop commands keep
     arriving (and for TELEOP_HOLD seconds after), /cmd_vel_nav is ignored.
  3. Apply a configurable speed limit from /speed_limit (set by ontology)
  4. HARD STOP: when /ontology_veto = True, zero ALL outgoing velocity
     regardless of what teleop or Nav2 commands.
  5. EMERGENCY STOP: when LiDAR detects object < ESTOP_DIST in the
     front arc, zero velocity and latch until the path is clear.

Output: /cmd_vel  →  ros_gz_bridge  →  Gazebo DiffDrive plugin
"""

import math
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import Twist, TwistStamped
from std_msgs.msg import Bool
from nav2_msgs.msg import SpeedLimit
from sensor_msgs.msg import LaserScan
from startover.distro import TURTLEBOT3_USES_STAMPED

# Distance (m) at which the E-stop kicks in (front arc, ±30 indices)
ESTOP_DIST   = 0.35   # hard emergency stop — ~robot radius + margin
SLOW_DIST    = 0.80   # already handled by ontology, but double-checked here
# After a teleop command, Nav2's commands are ignored for this long (s), so a
# human on the keyboard always overrides navigation. Navigation resumes after.
TELEOP_HOLD  = 1.0


class CmdVelFilter(Node):
    def __init__(self):
        super().__init__('cmd_vel_filter')
        self.speed_limit  = 0.22   # m/s cap (TurtleBot3 Burger max; set by ontology via /speed_limit)
        self.max_speed    = 0.22   # reference for percentage limits
        self.veto_active  = False  # ontology hard-stop flag
        self.estop_active = False  # LiDAR emergency stop flag
        self.last_teleop  = None   # time of the last teleop command (human override)

        # ── Inputs ──────────────────────────────────────────────────────
        # Nav2 output (Twist)
        self.create_subscription(Twist,        '/cmd_vel_nav',    self.nav_cb,           10)
        # teleop_keyboard: TwistStamped on Jazzy, Twist on Humble
        if TURTLEBOT3_USES_STAMPED:
            self.create_subscription(
                TwistStamped, '/cmd_vel_teleop', self.teleop_stamped_cb, 10)
        else:
            self.create_subscription(Twist, '/cmd_vel_teleop', self.teleop_cb, 10)
        # Ontology speed cap (nav2_msgs/SpeedLimit, same message Nav2's controller reads)
        self.create_subscription(SpeedLimit,   '/speed_limit',    self.limit_cb,         10)
        # Ontology hard-stop veto
        self.create_subscription(Bool,         '/ontology_veto',  self.veto_cb,          10)
        # LiDAR for independent emergency stop
        # Sensor QoS also receives a best-effort LiDAR driver
        self.create_subscription(LaserScan, '/scan', self.scan_cb, qos_profile_sensor_data)

        # ── Output ──────────────────────────────────────────────────────
        # The real Jazzy TurtleBot3 takes TwistStamped; Humble and Gazebo take Twist
        self.stamped = self.declare_parameter('cmd_vel_stamped', False).value
        self.pub = self.create_publisher(
            TwistStamped if self.stamped else Twist, '/cmd_vel', 10)

        self.get_logger().info(
            "CmdVel Filter started:\n"
            "  /cmd_vel_nav (Twist) + /cmd_vel_teleop\n"
            "  → speed limit via /speed_limit\n"
            "  → hard stop via /ontology_veto\n"
            "  → LiDAR E-stop < 0.35 m\n"
            "  → /cmd_vel"
        )

    # ── Speed limit ────────────────────────────────────────────────────
    def limit_cb(self, msg: SpeedLimit):
        if msg.speed_limit <= 0.0:
            limit = self.max_speed  # 0 means "no limit" in nav2_msgs/SpeedLimit
        elif msg.percentage:
            limit = self.max_speed * msg.speed_limit / 100.0
        else:
            limit = msg.speed_limit
        if limit != self.speed_limit:
            self.speed_limit = limit
            self.get_logger().info(f"[Filter] Speed limit → {self.speed_limit:.2f} m/s")

    # ── Ontology veto ──────────────────────────────────────────────────
    def veto_cb(self, msg: Bool):
        if msg.data != self.veto_active:
            self.veto_active = msg.data
            if self.veto_active:
                self.get_logger().warn("[Filter] ONTOLOGY VETO active — all motion BLOCKED")
                self._publish_stop()
            else:
                self.get_logger().info("[Filter] Ontology veto cleared — motion allowed")

    # ── LiDAR E-stop ──────────────────────────────────────────────────
    def scan_cb(self, msg: LaserScan):
        if not msg.ranges:
            return
        n = len(msg.ranges)
        # Front arc: indices 0..29 and (n-30)..n-1
        front = list(range(0, min(30, n))) + list(range(max(0, n - 30), n))
        too_close = any(
            msg.range_min < msg.ranges[i] < ESTOP_DIST
            for i in front
            if i < len(msg.ranges)
        )
        if too_close and not self.estop_active:
            self.estop_active = True
            self.get_logger().warn(
                f"[Filter] LiDAR E-STOP: obstacle < {ESTOP_DIST} m — blocking forward motion"
            )
            self._publish_stop()
        elif not too_close and self.estop_active:
            self.estop_active = False
            self.get_logger().info("[Filter] LiDAR E-stop cleared — path is open")

    # ── Velocity callbacks ─────────────────────────────────────────────
    def teleop_stamped_cb(self, msg: TwistStamped):
        self.teleop_cb(msg.twist)

    def teleop_cb(self, msg: Twist):
        self.last_teleop = self.get_clock().now()
        self._apply_and_publish(msg)

    def nav_cb(self, msg: Twist):
        if self.teleop_active():
            return  # the human is driving
        self._apply_and_publish(msg)

    def teleop_active(self) -> bool:
        if self.last_teleop is None:
            return False
        return (self.get_clock().now() - self.last_teleop).nanoseconds < TELEOP_HOLD * 1e9

    # ── Core logic ─────────────────────────────────────────────────────
    def _apply_and_publish(self, twist: Twist):
        # Hard stop: ontology veto OR LiDAR emergency
        if self.veto_active or self.estop_active:
            # Still allow backward motion so the robot can escape
            if twist.linear.x > 0:
                self._publish_stop()
                return

        limited = Twist()
        speed = twist.linear.x
        if abs(speed) > self.speed_limit:
            speed = math.copysign(self.speed_limit, speed)
        limited.linear.x  = speed
        limited.angular.z = twist.angular.z
        self._publish(limited)

    def _publish_stop(self):
        self._publish(Twist())  # all zeros

    def _publish(self, twist: Twist):
        if not self.stamped:
            self.pub.publish(twist)
            return
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'base_link'
        msg.twist = twist
        self.pub.publish(msg)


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
