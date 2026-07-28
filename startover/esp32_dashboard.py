#!/usr/bin/env python3
"""
esp32_dashboard.py
==================
A PyQt6 visualisation dashboard for the ESP32 LED bridge.
Runs alongside esp32_led_bridge.py — does NOT replace it.

What it shows:
  - Live LED state  (ON / OFF indicator)
  - Robot motion state (MOVING / STOPPED)
  - Linear & angular velocity from /cmd_vel
  - Odometry (x, y, yaw)
  - ESP32 serial feedback log
  - Command-flow event timeline

Usage
-----
    ros2 run startover esp32_dashboard \\
        --ros-args -p port:=/dev/ttyUSB0 -p baud:=115200

Parameters
----------
    port            Serial device     (default: /dev/ttyUSB0)
    baud            Baud rate          (default: 115200)
    move_threshold  Min speed (m/s)    (default: 0.001)
"""

import sys
import math
import threading
import os

from PyQt6.QtWidgets import (
    QApplication, QMainWindow, QWidget,
    QHBoxLayout, QVBoxLayout, QGridLayout,
    QFrame, QLabel, QTextEdit, QSplitter,
    QScrollArea,
)
from PyQt6.QtCore import pyqtSignal, QObject, QTimer, Qt
from PyQt6.QtGui import QFont, QColor

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import TwistStamped, Twist
from nav_msgs.msg import Odometry

try:
    import serial
    SERIAL_AVAILABLE = True
except ImportError:
    SERIAL_AVAILABLE = False

_SUPPRESS_PATTERNS = ('===', 'Waiting for commands', 'Format: L:')


# ── ROS Worker ────────────────────────────────────────────────────────────────

class RosWorker(Node, QObject):
    """Runs in a background thread; emits Qt signals for the GUI."""
    cmd_vel_signal = pyqtSignal(float, float)       # linear_x, angular_z
    odom_signal    = pyqtSignal(float, float, float) # x, y, yaw_deg
    esp_signal     = pyqtSignal(str)                 # raw ESP32 line

    def __init__(self, port: str, baud: int, eps: float) -> None:
        Node.__init__(self, 'esp32_dashboard_node')
        QObject.__init__(self)
        self._eps = eps
        self._suppressed: set = set()

        # ── Serial (read-only — bridge node owns the writes) ────────────────
        self._serial = None
        if SERIAL_AVAILABLE:
            try:
                self._serial = serial.Serial(port, baud, timeout=0.05)
                self.get_logger().info(f'Dashboard serial: {port} @ {baud}')
            except Exception as exc:
                self.get_logger().warn(f'Dashboard serial open failed: {exc}')

        # ── ROS subscriptions ────────────────────────────────────────────────
        ros_distro = os.environ.get('ROS_DISTRO', 'jazzy')
        if ros_distro == 'humble':
            self.create_subscription(Twist, '/cmd_vel', self._cmd_cb, 10)
        else:
            self.create_subscription(TwistStamped, '/cmd_vel', self._cmd_stamped_cb, 10)

        self.create_subscription(Odometry, '/odom', self._odom_cb, 10)

        # serial read timer (20 Hz)
        self.create_timer(0.05, self._read_serial)

    # callbacks
    def _cmd_stamped_cb(self, msg: TwistStamped) -> None:
        self.cmd_vel_signal.emit(msg.twist.linear.x, msg.twist.angular.z)

    def _cmd_cb(self, msg: Twist) -> None:
        self.cmd_vel_signal.emit(msg.linear.x, msg.angular.z)

    def _odom_cb(self, msg: Odometry) -> None:
        x = msg.pose.pose.position.x
        y = msg.pose.pose.position.y
        q = msg.pose.pose.orientation
        yaw = math.degrees(math.atan2(
            2.0 * (q.w * q.z + q.x * q.y),
            1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        ))
        self.odom_signal.emit(x, y, yaw)

    def _read_serial(self) -> None:
        if self._serial is None or not self._serial.is_open:
            return
        try:
            while self._serial.in_waiting > 0:
                raw = self._serial.readline().decode('utf-8', errors='replace').strip()
                if not raw:
                    continue
                if any(p in raw for p in _SUPPRESS_PATTERNS):
                    if raw not in self._suppressed:
                        self._suppressed.add(raw)
                        self.esp_signal.emit(f'[startup] {raw}')
                    continue
                self.esp_signal.emit(raw)
        except Exception:
            pass

    def destroy_node(self) -> None:
        if self._serial and self._serial.is_open:
            self._serial.close()
        super().destroy_node()


# ── GUI ───────────────────────────────────────────────────────────────────────

DARK   = '#0f0f13'
CARD   = '#1a1a22'
BORDER = '#2a2a36'
CYAN   = '#00d2ff'
GREEN  = '#00e676'
RED    = '#ff4444'
ORANGE = '#ff9f1c'
DIM    = '#6c6c7c'
WHITE  = '#f0f0f5'


def _card(parent=None) -> QFrame:
    f = QFrame(parent)
    f.setStyleSheet(f'background:{CARD}; border:1px solid {BORDER}; border-radius:10px;')
    return f


def _label(text: str, size: int = 13, bold: bool = False,
           color: str = WHITE, parent=None) -> QLabel:
    lbl = QLabel(text, parent)
    w = 'bold' if bold else 'normal'
    lbl.setStyleSheet(f'color:{color}; font-size:{size}px; font-weight:{w}; border:none;')
    return lbl


class Dashboard(QMainWindow):

    def __init__(self, worker: RosWorker) -> None:
        super().__init__()
        self.worker = worker
        self.setWindowTitle('ESP32 LED Bridge — Live Dashboard')
        self.resize(1000, 680)
        self.setStyleSheet(f'background:{DARK}; color:{WHITE};')

        # ── State ────────────────────────────────────────────────────────────
        self._linear  = 0.0
        self._angular = 0.0
        self._led     = 0
        self._eps     = worker._eps

        self._build_ui()

        # Connect signals
        worker.cmd_vel_signal.connect(self._on_cmd_vel)
        worker.odom_signal.connect(self._on_odom)
        worker.esp_signal.connect(self._on_esp)

        # Heartbeat blink for LED indicator
        self._blink_on = False
        self._blink_timer = QTimer()
        self._blink_timer.timeout.connect(self._blink_led)
        self._blink_timer.start(400)

        self._append_log('Dashboard started. Waiting for /cmd_vel …')

    # ── UI construction ───────────────────────────────────────────────────────

    def _build_ui(self) -> None:
        root = QWidget()
        self.setCentralWidget(root)
        outer = QVBoxLayout(root)
        outer.setContentsMargins(16, 16, 16, 16)
        outer.setSpacing(12)

        # Title bar
        title = _label('🤖  Warehouse Robot · ESP32 LED Dashboard',
                        size=18, bold=True, color=CYAN)
        title.setAlignment(Qt.AlignmentFlag.AlignCenter)
        outer.addWidget(title)

        # Top row: 3 cards
        top = QHBoxLayout()
        top.setSpacing(12)
        top.addWidget(self._build_led_card(),    stretch=1)
        top.addWidget(self._build_motion_card(), stretch=2)
        top.addWidget(self._build_odom_card(),   stretch=2)
        outer.addLayout(top)

        # Bottom: ESP32 log + event timeline
        splitter = QSplitter(Qt.Orientation.Horizontal)
        splitter.setStyleSheet('QSplitter::handle { background: ' + BORDER + '; }')
        splitter.addWidget(self._build_esp_log_card())
        splitter.addWidget(self._build_timeline_card())
        splitter.setSizes([480, 480])
        outer.addWidget(splitter, stretch=1)

    # ── LED indicator card ────────────────────────────────────────────────────

    def _build_led_card(self) -> QFrame:
        card = _card()
        v = QVBoxLayout(card)
        v.setContentsMargins(18, 18, 18, 18)
        v.setSpacing(10)

        v.addWidget(_label('LED STATE', size=11, bold=True, color=DIM))

        self._led_dot = QLabel('●')
        self._led_dot.setAlignment(Qt.AlignmentFlag.AlignCenter)
        self._led_dot.setStyleSheet(
            f'color:{RED}; font-size:60px; border:none;'
        )
        v.addWidget(self._led_dot)

        self._led_text = _label('OFF', size=22, bold=True, color=RED)
        self._led_text.setAlignment(Qt.AlignmentFlag.AlignCenter)
        v.addWidget(self._led_text)

        v.addStretch()
        return card

    # ── Motion card ───────────────────────────────────────────────────────────

    def _build_motion_card(self) -> QFrame:
        card = _card()
        v = QVBoxLayout(card)
        v.setContentsMargins(18, 18, 18, 18)
        v.setSpacing(8)

        v.addWidget(_label('ROBOT MOTION', size=11, bold=True, color=DIM))

        self._motion_state = _label('STOPPED', size=28, bold=True, color=ORANGE)
        self._motion_state.setAlignment(Qt.AlignmentFlag.AlignCenter)
        v.addWidget(self._motion_state)

        grid = QGridLayout()
        grid.setSpacing(6)

        grid.addWidget(_label('Linear X', color=DIM), 0, 0)
        self._val_linear = _label('0.0000 m/s', bold=True)
        grid.addWidget(self._val_linear, 0, 1)

        grid.addWidget(_label('Angular Z', color=DIM), 1, 0)
        self._val_angular = _label('0.0000 rad/s', bold=True)
        grid.addWidget(self._val_angular, 1, 1)

        grid.addWidget(_label('Speed', color=DIM), 2, 0)
        self._val_speed = _label('0.0000 m/s', bold=True, color=CYAN)
        grid.addWidget(self._val_speed, 2, 1)

        v.addLayout(grid)
        v.addStretch()
        return card

    # ── Odometry card ─────────────────────────────────────────────────────────

    def _build_odom_card(self) -> QFrame:
        card = _card()
        v = QVBoxLayout(card)
        v.setContentsMargins(18, 18, 18, 18)
        v.setSpacing(8)

        v.addWidget(_label('ODOMETRY', size=11, bold=True, color=DIM))

        grid = QGridLayout()
        grid.setSpacing(6)

        grid.addWidget(_label('X', color=DIM), 0, 0)
        self._val_x = _label('0.000 m', bold=True)
        grid.addWidget(self._val_x, 0, 1)

        grid.addWidget(_label('Y', color=DIM), 1, 0)
        self._val_y = _label('0.000 m', bold=True)
        grid.addWidget(self._val_y, 1, 1)

        grid.addWidget(_label('Yaw', color=DIM), 2, 0)
        self._val_yaw = _label('0.0°', bold=True)
        grid.addWidget(self._val_yaw, 2, 1)

        v.addLayout(grid)
        v.addStretch()
        return card

    # ── ESP32 log card ────────────────────────────────────────────────────────

    def _build_esp_log_card(self) -> QFrame:
        card = _card()
        v = QVBoxLayout(card)
        v.setContentsMargins(14, 14, 14, 14)
        v.setSpacing(6)

        v.addWidget(_label('ESP32 SERIAL FEEDBACK', size=11, bold=True, color=DIM))

        self._esp_log = QTextEdit()
        self._esp_log.setReadOnly(True)
        self._esp_log.setStyleSheet(
            f'background:#12121a; color:{GREEN}; '
            f'border:1px solid {BORDER}; border-radius:6px; '
            'font-family: "Fira Code", "Courier New", monospace; font-size:12px;'
        )
        v.addWidget(self._esp_log)
        return card

    # ── Event timeline card ───────────────────────────────────────────────────

    def _build_timeline_card(self) -> QFrame:
        card = _card()
        v = QVBoxLayout(card)
        v.setContentsMargins(14, 14, 14, 14)
        v.setSpacing(6)

        v.addWidget(_label('EVENT TIMELINE', size=11, bold=True, color=DIM))

        self._timeline = QTextEdit()
        self._timeline.setReadOnly(True)
        self._timeline.setStyleSheet(
            f'background:#12121a; color:{CYAN}; '
            f'border:1px solid {BORDER}; border-radius:6px; '
            'font-family: "Fira Code", "Courier New", monospace; font-size:12px;'
        )
        v.addWidget(self._timeline)
        return card

    # ── Signal handlers ───────────────────────────────────────────────────────

    def _on_cmd_vel(self, linear_x: float, angular_z: float) -> None:
        self._linear  = linear_x
        self._angular = angular_z

        speed = math.hypot(linear_x, angular_z)
        self._val_linear.setText(f'{linear_x:.4f} m/s')
        self._val_angular.setText(f'{angular_z:.4f} rad/s')
        self._val_speed.setText(f'{abs(linear_x):.4f} m/s')

        is_moving = abs(linear_x) > self._eps or abs(angular_z) > self._eps
        target = 1 if is_moving else 0

        if target != self._led:
            self._led = target
            self._update_led_ui()
            action = 'LED ON  → robot moving' if target else 'LED OFF → robot stopped'
            self._append_event(action)

        if is_moving:
            self._motion_state.setText('MOVING')
            self._motion_state.setStyleSheet(
                f'color:{GREEN}; font-size:28px; font-weight:bold; border:none;'
            )
        else:
            self._motion_state.setText('STOPPED')
            self._motion_state.setStyleSheet(
                f'color:{ORANGE}; font-size:28px; font-weight:bold; border:none;'
            )

    def _on_odom(self, x: float, y: float, yaw: float) -> None:
        self._val_x.setText(f'{x:.3f} m')
        self._val_y.setText(f'{y:.3f} m')
        self._val_yaw.setText(f'{yaw:.1f}°')

    def _on_esp(self, line: str) -> None:
        if line.startswith('ESP:'):
            # parse and display nicely
            try:
                parts = line[4:].split(',')
                data = {}
                for p in parts:
                    if ':' in p:
                        k, v = p.split(':', 1)
                        data[k] = v
                state = data.get('STATE', '?')
                led   = data.get('LED', '?')
                pwml  = data.get('PWML', '?')
                pwmr  = data.get('PWMR', '?')
                msg   = f'STATE={state} | LED={"ON" if led=="1" else "OFF"} | PWML={pwml} PWMR={pwmr}'
                self._append_esp(msg)
            except Exception:
                self._append_esp(line)
        else:
            self._append_esp(line)

    # ── LED animation ─────────────────────────────────────────────────────────

    def _update_led_ui(self) -> None:
        if self._led:
            self._led_dot.setStyleSheet(f'color:{GREEN}; font-size:60px; border:none;')
            self._led_text.setText('ON')
            self._led_text.setStyleSheet(
                f'color:{GREEN}; font-size:22px; font-weight:bold; border:none;'
            )
        else:
            self._led_dot.setStyleSheet(f'color:{RED}; font-size:60px; border:none;')
            self._led_text.setText('OFF')
            self._led_text.setStyleSheet(
                f'color:{RED}; font-size:22px; font-weight:bold; border:none;'
            )

    def _blink_led(self) -> None:
        """Pulse the LED dot when active."""
        if self._led:
            self._blink_on = not self._blink_on
            color = GREEN if self._blink_on else '#007a3d'
            self._led_dot.setStyleSheet(f'color:{color}; font-size:60px; border:none;')

    # ── Log helpers ───────────────────────────────────────────────────────────

    def _append_esp(self, text: str) -> None:
        self._esp_log.append(text)
        self._esp_log.verticalScrollBar().setValue(
            self._esp_log.verticalScrollBar().maximum()
        )

    def _append_event(self, text: str) -> None:
        from datetime import datetime
        ts = datetime.now().strftime('%H:%M:%S')
        self._timeline.append(f'[{ts}]  {text}')
        self._timeline.verticalScrollBar().setValue(
            self._timeline.verticalScrollBar().maximum()
        )

    def _append_log(self, text: str) -> None:
        self._append_event(text)


# ── Entry point ───────────────────────────────────────────────────────────────

def main(args=None) -> None:
    rclpy.init(args=args)

    # Parse port/baud from ROS params before spinning
    node_tmp = rclpy.create_node('_esp32_dashboard_param_reader')
    node_tmp.declare_parameter('port',           '/dev/ttyUSB0')
    node_tmp.declare_parameter('baud',           115200)
    node_tmp.declare_parameter('move_threshold', 0.001)
    port = node_tmp.get_parameter('port').get_parameter_value().string_value
    baud = node_tmp.get_parameter('baud').get_parameter_value().integer_value
    eps  = node_tmp.get_parameter('move_threshold').get_parameter_value().double_value
    node_tmp.destroy_node()

    worker = RosWorker(port, baud, eps)

    # Spin ROS in a background thread
    spin_thread = threading.Thread(target=rclpy.spin, args=(worker,), daemon=True)
    spin_thread.start()

    app = QApplication(sys.argv)
    app.setFont(QFont('Segoe UI', 10))
    win = Dashboard(worker)
    win.show()

    exit_code = app.exec()

    worker.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()

    sys.exit(exit_code)


if __name__ == '__main__':
    main()
