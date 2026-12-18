"""
live_view_server.py

Live window for the real robot. Runs ON THE ROBOT and serves a web page that a
browser on the laptop opens (http://<robot-ip>:8082). It shows, live:

  * the LiDAR scan (/scan)
  * the map being built or used (/map)
  * the robot pose (TF map->base_footprint, or odom->base_footprint if no map yet)
  * the planned path (/plan)

The page can also set the start pose (/initialpose) and send a navigation goal
(/goal_pose). It never drives the robot directly: use the keyboard teleop for that.

Plain JSON over a WebSocket, so the laptop needs no ROS (the PC runs Jazzy and the
robot runs Humble; they never talk over ROS).
"""

import asyncio
import base64
import functools
import http.server
import json
import math
import os
import threading

import rclpy
from rclpy.executors import ExternalShutdownException
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from nav_msgs.msg import OccupancyGrid, Path
from rclpy.node import Node
from rclpy.qos import (DurabilityPolicy, QoSProfile, ReliabilityPolicy,
                       qos_profile_sensor_data)
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformListener

from startover.venv_utils import ensure_venv_site_packages

ensure_venv_site_packages()
import websockets  # noqa: E402

HTTP_PORT = 8082
WS_PORT = 8083
SEND_HZ = 5.0


def yaw_of(q) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def quat_of(yaw: float):
    return 0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0)


def encode_map(msg: OccupancyGrid) -> dict:
    """Occupancy grid -> JSON: one byte per cell (0 free, 100 occupied, 255 unknown)."""
    raw = bytes(255 if v < 0 else min(int(v), 100) for v in msg.data)
    return {
        'type': 'map', 'w': msg.info.width, 'h': msg.info.height,
        'res': msg.info.resolution,
        'ox': msg.info.origin.position.x, 'oy': msg.info.origin.position.y,
        'oyaw': yaw_of(msg.info.origin.orientation),
        'data': base64.b64encode(raw).decode('ascii'),
    }


def encode_scan(msg: LaserScan) -> dict:
    ranges = [round(r, 2) if msg.range_min <= r <= msg.range_max else 0.0
              for r in msg.ranges]
    return {'a0': msg.angle_min, 'da': msg.angle_increment, 'r': ranges}


class _QuietHandler(http.server.SimpleHTTPRequestHandler):
    def log_message(self, format, *args):  # noqa: A002
        return


class _Server(http.server.ThreadingHTTPServer):
    allow_reuse_address = True
    daemon_threads = True


class LiveView(Node):
    def __init__(self):
        super().__init__('live_view')
        self.lock = threading.Lock()
        self.scan = None
        self.scan_count = 0
        self.map_json = None
        self.path = []
        self.viewers = set()
        self.loop = None
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.create_subscription(LaserScan, '/scan', self.scan_cb, qos_profile_sensor_data)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(OccupancyGrid, '/map', self.map_cb, latched)
        self.create_subscription(Path, '/plan', self.path_cb, 5)
        self.pose_pub = self.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)
        self.goal_pub = self.create_publisher(PoseStamped, '/goal_pose', 10)

        self.web_dir = self._web_dir()
        threading.Thread(target=self._run_http, daemon=True).start()
        threading.Thread(target=self._run_ws, daemon=True).start()
        self.get_logger().info(
            f'Live view: open http://<robot-ip>:{HTTP_PORT} (serving {self.web_dir})')

    @staticmethod
    def _web_dir() -> str:
        local = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'web_ui')
        if os.path.isfile(os.path.join(local, 'live_view.html')):
            return local
        from ament_index_python.packages import get_package_share_directory
        return os.path.join(get_package_share_directory('startover'), 'web_ui')

    # ── ROS callbacks ──────────────────────────────────────────────────
    def scan_cb(self, msg: LaserScan):
        with self.lock:
            self.scan = encode_scan(msg)
            self.scan_count += 1

    def map_cb(self, msg: OccupancyGrid):
        encoded = json.dumps(encode_map(msg))
        with self.lock:
            self.map_json = encoded
        self._send_all(encoded)

    def path_cb(self, msg: Path):
        with self.lock:
            self.path = [[round(p.pose.position.x, 2), round(p.pose.position.y, 2)]
                         for p in msg.poses[::3]]

    # ── Pose from TF ───────────────────────────────────────────────────
    def pose(self):
        for frame in ('map', 'odom'):
            try:
                t = self.tf_buffer.lookup_transform(frame, 'base_footprint', rclpy.time.Time())
            except Exception:  # noqa: BLE001  (no transform yet)
                continue
            tr = t.transform
            return {'frame': frame, 'x': tr.translation.x, 'y': tr.translation.y,
                    'yaw': yaw_of(tr.rotation)}
        return None

    # ── Frames to the browser ──────────────────────────────────────────
    def frame(self) -> str:
        with self.lock:
            msg = {'type': 'frame', 'scan': self.scan, 'path': self.path,
                   'scan_count': self.scan_count}
        msg['pose'] = self.pose()
        return json.dumps(msg)

    def _send_all(self, text: str):
        if self.loop and self.loop.is_running() and self.viewers:
            asyncio.run_coroutine_threadsafe(self._broadcast(text), self.loop)

    async def _broadcast(self, text: str):
        await asyncio.gather(*[c.send(text) for c in list(self.viewers)],
                             return_exceptions=True)

    # ── Commands from the browser ──────────────────────────────────────
    def on_command(self, raw: str):
        try:
            cmd = json.loads(raw)
            x, y, yaw = float(cmd['x']), float(cmd['y']), float(cmd['yaw'])
        except (ValueError, KeyError, TypeError):
            return
        qx, qy, qz, qw = quat_of(yaw)
        if cmd.get('type') == 'initialpose':
            msg = PoseWithCovarianceStamped()
            msg.header.frame_id = 'map'
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.pose.pose.position.x, msg.pose.pose.position.y = x, y
            msg.pose.pose.orientation.z, msg.pose.pose.orientation.w = qz, qw
            msg.pose.covariance[0] = msg.pose.covariance[7] = 0.25
            msg.pose.covariance[35] = 0.07
            self.pose_pub.publish(msg)
            self.get_logger().info(f'Start pose set: ({x:.2f}, {y:.2f}, {yaw:.2f})')
        elif cmd.get('type') == 'goal':
            msg = PoseStamped()
            msg.header.frame_id = 'map'
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.pose.position.x, msg.pose.position.y = x, y
            msg.pose.orientation.z, msg.pose.orientation.w = qz, qw
            self.goal_pub.publish(msg)
            self.get_logger().info(f'Goal sent: ({x:.2f}, {y:.2f}, {yaw:.2f})')

    # ── Servers ────────────────────────────────────────────────────────
    def _run_http(self):
        handler = functools.partial(_QuietHandler, directory=self.web_dir)
        with _Server(('', HTTP_PORT), handler) as httpd:
            httpd.serve_forever()

    def _run_ws(self):
        self.loop = asyncio.new_event_loop()
        asyncio.set_event_loop(self.loop)

        async def handler(websocket, path=None):
            self.viewers.add(websocket)
            try:
                with self.lock:
                    current_map = self.map_json
                if current_map:
                    await websocket.send(current_map)
                async for raw in websocket:
                    self.on_command(raw)
            except Exception:  # noqa: BLE001
                pass
            finally:
                self.viewers.discard(websocket)

        async def ticker():
            while True:
                await asyncio.sleep(1.0 / SEND_HZ)
                if self.viewers:
                    await self._broadcast(self.frame())

        async def main_ws():
            async with websockets.serve(handler, '0.0.0.0', WS_PORT):
                await ticker()

        self.loop.run_until_complete(main_ws())


def main(args=None):
    rclpy.init(args=args)
    node = LiveView()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
