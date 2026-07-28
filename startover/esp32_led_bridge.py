#!/usr/bin/env python3
"""
esp32_led_bridge.py
===================
ROS 2 Jazzy node that mirrors the reference architecture:

    /cmd_vel  ──►  serial  ──►  ESP32 LED (ON while moving, OFF stopped)

Protocol sent to ESP32 (matches esp32_receiver.ino):
    Every cmd_vel:   "L:<linear_x>, A:<angular_z>\\n"
    On state change: "LED:1\\n"  (moving)  |  "LED:0\\n"  (stopped)

The ESP32 sketch responds with:
    "ESP:L:<f>,A:<f>,STATE:<s>,PWML:<i>,PWMR:<i>,LED:<i>\\n"

Usage
-----
    ros2 run startover esp32_led_bridge \\
        --ros-args -p port:=/dev/ttyUSB0 -p baud:=115200

Parameters
----------
    port            Serial device   (default: /dev/ttyUSB0)
    baud            Baud rate        (default: 115200)
    cmd_vel_topic   Topic to watch   (default: /cmd_vel)
    move_threshold  Min speed (m/s)  (default: 0.001)
"""

import os
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import TwistStamped, Twist

try:
    import serial
    SERIAL_AVAILABLE = True
except ImportError:
    SERIAL_AVAILABLE = False

# Lines from ESP32 that are pure startup noise — suppress after first occurrence
_SUPPRESS_PATTERNS = (
    '===',
    'Waiting for commands',
    'Format: L:',
)


class Esp32LedBridgeNode(Node):
    """
    Forwards /cmd_vel to ESP32 and controls LED state based on motion.
    Architecture mirrors the reference esp project (dashboard.py / serial_bridge.py).
    """

    def __init__(self) -> None:
        super().__init__('esp32_led_bridge')

        # ── Parameters ──────────────────────────────────────────────────────
        self.declare_parameter('port',           '/dev/ttyUSB0')
        self.declare_parameter('baud',           115200)
        self.declare_parameter('cmd_vel_topic',  '/cmd_vel')
        self.declare_parameter('move_threshold', 0.001)

        port      = self.get_parameter('port').get_parameter_value().string_value
        baud      = self.get_parameter('baud').get_parameter_value().integer_value
        topic     = self.get_parameter('cmd_vel_topic').get_parameter_value().string_value
        self._eps = self.get_parameter('move_threshold').get_parameter_value().double_value

        # ── State ────────────────────────────────────────────────────────────
        self._last_led_state: int | None = None   # None = not yet sent
        self._suppressed_lines: set = set()       # suppress repeated banner lines

        # ── Serial ──────────────────────────────────────────────────────────
        self._serial = None
        if not SERIAL_AVAILABLE:
            self.get_logger().warn(
                'pyserial not installed — serial output DISABLED. '
                'Install with: pip3 install pyserial'
            )
        else:
            self._open_serial(port, baud)

        # ── Subscribe: detect Jazzy (TwistStamped) vs Humble (Twist) ───────
        ros_distro = os.environ.get('ROS_DISTRO', 'jazzy')
        if ros_distro == 'humble':
            self.create_subscription(Twist, topic, self._twist_cb, 10)
            self.get_logger().info(f'Subscribed to "{topic}" (Twist / Humble)')
        else:
            self.create_subscription(TwistStamped, topic, self._twist_stamped_cb, 10)
            self.get_logger().info(f'Subscribed to "{topic}" (TwistStamped / Jazzy)')

        # ── Read-back timer: ESP32 → PC (20 Hz) ────────────────────────────
        self.create_timer(0.05, self._read_serial_cb)

        self.get_logger().info(
            f'ESP32 LED bridge ready | port={port} baud={baud} '
            f'threshold={self._eps} m/s'
        )

    # ── Callbacks ────────────────────────────────────────────────────────────

    def _twist_stamped_cb(self, msg: TwistStamped) -> None:
        self._process(msg.twist.linear.x, msg.twist.angular.z)

    def _twist_cb(self, msg: Twist) -> None:
        self._process(msg.linear.x, msg.angular.z)

    def _process(self, linear_x: float, angular_z: float) -> None:
        """
        1. Send the standard L/A packet the ESP32 expects (same as serial_bridge.py).
        2. If moving/stopped state changed, send LED:0 or LED:1.
        """
        # ── Send velocity packet ─────────────────────────────────────────
        cmd_payload = f'L:{linear_x:.4f}, A:{angular_z:.4f}\n'
        self._send(cmd_payload, log=False)  # high-frequency — don't spam log

        # ── LED state logic ──────────────────────────────────────────────
        is_moving = abs(linear_x) > self._eps or abs(angular_z) > self._eps
        target    = 1 if is_moving else 0

        if target != self._last_led_state:
            self._last_led_state = target
            status = 'ON  (robot moving)' if target else 'OFF (robot stopped)'
            self.get_logger().info(f'LED -> {status}')
            self._send(f'LED:{target}\n', log=True)

    # ── Serial helpers ───────────────────────────────────────────────────────

    def _open_serial(self, port: str, baud: int) -> None:
        try:
            self._serial = serial.Serial(port, baud, timeout=1.0)
            self.get_logger().info(f'Serial port {port} opened @ {baud} baud.')
        except Exception as exc:
            self.get_logger().warn(
                f'Cannot open {port}: {exc}. '
                'Running in CONSOLE-ONLY mode (no hardware required).'
            )
            self._serial = None

    def _send(self, payload: str, log: bool = True) -> None:
        if self._serial is not None and self._serial.is_open:
            try:
                self._serial.write(payload.encode('utf-8'))
            except Exception as exc:
                self.get_logger().error(f'Serial write failed: {exc}')
                self._serial = None
        else:
            if log:
                self.get_logger().info(f'[SERIAL DISABLED] -> {payload.strip()}')

    def _read_serial_cb(self) -> None:
        """
        Read lines from ESP32.
        - Parse structured ESP: feedback packets and log cleanly.
        - Suppress repeated startup banner lines (=====, etc.).
        """
        if self._serial is None or not self._serial.is_open:
            return
        try:
            while self._serial.in_waiting > 0:
                raw = self._serial.readline().decode('utf-8', errors='replace').strip()
                if not raw:
                    continue

                # Suppress startup banner noise after first occurrence
                if any(p in raw for p in _SUPPRESS_PATTERNS):
                    if raw not in self._suppressed_lines:
                        self._suppressed_lines.add(raw)
                        self.get_logger().info(f'[ESP32 startup] {raw}')
                    # silently drop subsequent identical lines
                    continue

                # Structured feedback packet
                if raw.startswith('ESP:'):
                    self._parse_esp_feedback(raw)
                else:
                    self.get_logger().info(f'[ESP32] {raw}')

        except Exception as exc:
            self.get_logger().error(f'Serial read failed: {exc}')

    def _parse_esp_feedback(self, line: str) -> None:
        """Parse 'ESP:L:x,A:x,STATE:s,PWML:i,PWMR:i,LED:i' and log it cleanly."""
        try:
            parts = line[4:].split(',')
            data = {}
            for p in parts:
                if ':' in p:
                    k, v = p.split(':', 1)
                    data[k] = v

            led_val   = data.get('LED', '?')
            state_str = data.get('STATE', '?')
            pwml      = data.get('PWML', '?')
            pwmr      = data.get('PWMR', '?')
            lin       = data.get('L', '?')
            ang       = data.get('A', '?')

            led_label = 'ON' if led_val == '1' else 'OFF' if led_val == '0' else led_val
            self.get_logger().info(
                f'[ESP32] STATE={state_str} | LED={led_label} | '
                f'L={lin} A={ang} | PWML={pwml} PWMR={pwmr}'
            )
        except Exception as exc:
            self.get_logger().warn(f'[ESP32] Could not parse feedback: {line} ({exc})')

    def destroy_node(self) -> None:
        if self._serial is not None and self._serial.is_open:
            self._send('LED:0\n', log=True)   # ensure LED OFF on shutdown
            self._serial.close()
            self.get_logger().info('Serial port closed.')
        super().destroy_node()


# ── Entry-point ──────────────────────────────────────────────────────────────

def main(args=None) -> None:
    rclpy.init(args=args)
    node = Esp32LedBridgeNode()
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
