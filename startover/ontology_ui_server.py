#!/usr/bin/env python3
"""HTTP + WebSocket telemetry server for live ontology monitoring.

Serves static files from `startover/web_ui/` on HTTP port 8080 and streams
real-time ROS 2 & ontology reasoning state frames over WebSocket on port 8081.
Start explicitly via `make ontology-ui`.

The only inbound messages accepted are the demo controls (ROADMAP Phase 11):
  {"type": "sim_event", "data": "<event>"}  -> /sim_events (whitelisted events)
  {"type": "ask", "data": "why?"}          -> /ontology/ask
"""

import asyncio
import functools
import http.server
import json
import math
import os
import threading

import rclpy
from geometry_msgs.msg import Twist, TwistStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from nav2_msgs.msg import SpeedLimit
from std_msgs.msg import Bool, String

from startover.venv_utils import ensure_venv_site_packages

ensure_venv_site_packages()
import websockets  # noqa: E402

HTTP_PORT = 8080
WS_PORT = 8081
MAX_EXPLANATIONS = 12
ALLOWED_EVENTS = {
    "human_appears", "human_leaves", "maintenance_start", "maintenance_end",
    "urgent_order", "urgent_cleared", "emergency_override:Supervisor_A",
    "emergency_override:Human_Worker_A", "emergency_end",
}


class StateBuffer:
    """Thread-safe snapshot of the latest ROS 2 and ontology telemetry state."""

    def __init__(self):
        self.lock = threading.Lock()
        self.telemetry = {}
        self.active_situation = "None"
        self.speed_limit = 0.22
        self.ontology_veto = False
        self.odom = {
            "x": 0.0,
            "y": 0.0,
            "yaw": 0.0,
            "linear_speed": 0.0,
            "angular_speed": 0.0,
        }
        self.cmd_vel = {"linear_x": 0.0, "angular_z": 0.0}
        self.explanations = []   # newest last, from /ontology/explanation
        self.requests = []       # requests to humans, from /ontology/requests
        self.connected_clients = set()

    def get_full_state(self) -> dict:
        with self.lock:
            return {
                "type": "state_update",
                "telemetry": self.telemetry,
                "active_situation": self.active_situation,
                "speed_limit": self.speed_limit,
                "ontology_veto": self.ontology_veto,
                "odom": dict(self.odom),
                "cmd_vel": dict(self.cmd_vel),
                "explanations": list(self.explanations),
                "requests": list(self.requests),
            }


STATE = StateBuffer()


class _QuietHandler(http.server.SimpleHTTPRequestHandler):
    """Serve read-only dashboard assets without noisy access logs."""

    def log_message(self, format, *args):  # noqa: A002
        return


class _ReusableThreadingHTTPServer(http.server.ThreadingHTTPServer):
    allow_reuse_address = True
    daemon_threads = True


class OntologyUIServer(Node):
    """Read-only ROS 2 node bridging ontology & motion topics to HTTP/WebSocket."""

    def __init__(self):
        super().__init__("ontology_ui_server")

        self.create_subscription(
            String, "/ontology/decision_telemetry", self.telemetry_cb, 10
        )
        self.create_subscription(String, "/active_situation", self.situation_cb, 10)
        self.create_subscription(Odometry, "/odom", self.odom_cb, 10)
        if self.declare_parameter("cmd_vel_stamped", False).value:
            self.create_subscription(
                TwistStamped, "/cmd_vel", lambda m: self.cmd_vel_cb(m.twist), 10)
        else:
            self.create_subscription(Twist, "/cmd_vel", self.cmd_vel_cb, 10)
        self.create_subscription(SpeedLimit, "/speed_limit", self.speed_limit_cb, 10)
        self.create_subscription(Bool, "/ontology_veto", self.veto_cb, 10)
        self.create_subscription(String, "/ontology/explanation", self.explanation_cb, 10)
        self.create_subscription(String, "/ontology/requests", self.request_cb, 10)
        self.sim_event_pub = self.create_publisher(String, "/sim_events", 10)
        self.ask_pub = self.create_publisher(String, "/ontology/ask", 10)

        self.web_dir = self._resolve_web_dir()
        self.loop = None
        self.get_logger().info(f"[UI Server] Serving read-only UI from: {self.web_dir}")

        self.http_thread = threading.Thread(target=self._run_http_server, daemon=True)
        self.http_thread.start()

        self.ws_thread = threading.Thread(target=self._run_ws_server, daemon=True)
        self.ws_thread.start()

    @staticmethod
    def _resolve_web_dir() -> str:
        local_dir = os.path.join(os.path.dirname(os.path.abspath(__file__)), "web_ui")
        if os.path.isdir(local_dir):
            return local_dir
        try:
            from ament_index_python.packages import get_package_share_directory

            share_dir = os.path.join(get_package_share_directory("startover"), "web_ui")
            if os.path.isdir(share_dir):
                return share_dir
        except Exception:
            pass
        return local_dir

    def telemetry_cb(self, msg: String):
        try:
            data = json.loads(msg.data)
        except Exception:
            return
        with STATE.lock:
            STATE.telemetry = data
        self.broadcast_state()

    def explanation_cb(self, msg: String):
        try:
            entry = json.loads(msg.data)
        except ValueError:
            return
        with STATE.lock:
            STATE.explanations = (STATE.explanations + [entry])[-MAX_EXPLANATIONS:]
        self.broadcast_state()

    def request_cb(self, msg: String):
        with STATE.lock:
            STATE.requests = (STATE.requests + [msg.data])[-5:]
        self.broadcast_state()

    def handle_inbound(self, raw: str):
        """Demo controls from the dashboard (whitelisted)."""
        try:
            data = json.loads(raw)
        except ValueError:
            return
        kind, text = data.get("type"), str(data.get("data", "")).strip()
        if kind == "sim_event" and text in ALLOWED_EVENTS:
            self.sim_event_pub.publish(String(data=text))
            self.get_logger().info(f"[UI Server] demo control -> /sim_events {text}")
        elif kind == "ask":
            self.ask_pub.publish(String(data=text[:200] or "why?"))

    def situation_cb(self, msg: String):
        with STATE.lock:
            STATE.active_situation = msg.data.strip() or "None"
        self.broadcast_state()

    def speed_limit_cb(self, msg: SpeedLimit):
        with STATE.lock:
            STATE.speed_limit = float(msg.speed_limit)
        self.broadcast_state()

    def veto_cb(self, msg: Bool):
        with STATE.lock:
            STATE.ontology_veto = bool(msg.data)
        self.broadcast_state()

    def cmd_vel_cb(self, msg: Twist):
        with STATE.lock:
            STATE.cmd_vel = {
                "linear_x": round(float(msg.linear.x), 3),
                "angular_z": round(float(msg.angular.z), 3),
            }
        self.broadcast_state()

    def odom_cb(self, msg: Odometry):
        pos = msg.pose.pose.position
        ori = msg.pose.pose.orientation
        siny_cosp = 2.0 * (ori.w * ori.z + ori.x * ori.y)
        cosy_cosp = 1.0 - 2.0 * (ori.y * ori.y + ori.z * ori.z)
        yaw = math.atan2(siny_cosp, cosy_cosp)

        lin_spd = math.hypot(msg.twist.twist.linear.x, msg.twist.twist.linear.y)
        ang_spd = msg.twist.twist.angular.z
        with STATE.lock:
            STATE.odom = {
                "x": round(pos.x, 3),
                "y": round(pos.y, 3),
                "yaw": round(yaw, 3),
                "linear_speed": round(lin_spd, 3),
                "angular_speed": round(ang_spd, 3),
            }
        self.broadcast_state()

    def broadcast_state(self):
        state_msg = json.dumps(STATE.get_full_state())
        if self.loop and self.loop.is_running():
            asyncio.run_coroutine_threadsafe(self._async_broadcast(state_msg), self.loop)

    async def _async_broadcast(self, msg: str):
        if STATE.connected_clients:
            await asyncio.gather(
                *[client.send(msg) for client in list(STATE.connected_clients)],
                return_exceptions=True,
            )

    def _run_http_server(self):
        handler = functools.partial(_QuietHandler, directory=self.web_dir)
        with _ReusableThreadingHTTPServer(("", HTTP_PORT), handler) as httpd:
            self.get_logger().info(
                f"[UI Server] Read-only dashboard at http://localhost:{HTTP_PORT}"
            )
            httpd.serve_forever()

    def _run_ws_server(self):
        self.loop = asyncio.new_event_loop()
        asyncio.set_event_loop(self.loop)

        async def handler(websocket, path=None):
            STATE.connected_clients.add(websocket)
            try:
                await websocket.send(json.dumps(STATE.get_full_state()))
                async for raw in websocket:
                    self.handle_inbound(raw)
            except Exception:
                pass
            finally:
                STATE.connected_clients.discard(websocket)

        async def main_ws():
            async with websockets.serve(handler, "0.0.0.0", WS_PORT):
                self.get_logger().info(
                    f"[UI Server] WebSocket telemetry live on ws://localhost:{WS_PORT}"
                )
                await asyncio.Future()

        self.loop.run_until_complete(main_ws())


def main(args=None):
    rclpy.init(args=args)
    node = OntologyUIServer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
