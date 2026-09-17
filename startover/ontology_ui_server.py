#!/usr/bin/env python3
"""
ontology_ui_server.py
======================
A ROS 2 Node providing a Web Dashboard HTTP Server & WebSocket Telemetry Streamer
for 100% synchronized visualization of ontology reasoning and Gazebo simulation state.

Ports:
  - HTTP Server: http://localhost:8080 (Serves web_ui frontend)
  - WebSocket Server: ws://localhost:8081 (Streams real-time ROS & Ontology telemetry)
"""

import os
import sys
import json
import math
import asyncio
import threading
import http.server
import socketserver

import rclpy
from rclpy.node import Node
from std_msgs.msg import String, Float32, Bool
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry

try:
    import websockets
except ImportError:
    print("[ontology_ui_server] Error: 'websockets' library required.")
    sys.exit(1)

HTTP_PORT = 8080
WS_PORT = 8081

def build_dynamic_ontology_graph():
    try:
        from startover.load_ontology import load_ewhr_world
        world = load_ewhr_world()

        ewhr_ns = world.get_ontology("file://ewhr#")
        nep_ns = world.get_ontology("file://nep#")

        nodes = []
        edges = []
        node_ids = set()

        def add_node(ind, category):
            if not hasattr(ind, 'name') or ind.name in node_ids:
                return
            node_ids.add(ind.name)
            nodes.append({
                "id": ind.name,
                "label": ind.name,
                "category": category
            })

        # 1. Situations — annotate with transition metadata from OWL
        for s in world.search(type=ewhr_ns.Situation):
            if not hasattr(s, 'name') or s.name in node_ids:
                continue
            node_ids.add(s.name)
            # Read OWL-declared transition properties for visualizer badges
            timeout_val = getattr(s, 'timeout_sec', None)
            if isinstance(timeout_val, list): timeout_val = timeout_val[0] if timeout_val else None
            req_fact = getattr(s, 'requires_fact', None)
            if isinstance(req_fact, list): req_fact = req_fact[0] if req_fact else None
            maintains_cap = getattr(s, 'maintains_speed_cap', None)
            if isinstance(maintains_cap, list): maintains_cap = maintains_cap[0] if maintains_cap else None
            nodes.append({
                "id": s.name,
                "label": s.name,
                "category": "sit",
                "timeout_sec": float(timeout_val) if timeout_val is not None else None,
                "requires_fact": str(req_fact) if req_fact else None,
                "maintains_speed_cap": bool(maintains_cap) if maintains_cap else False
            })

        # 2. AgentActions — annotate with is_one_shot flag
        for a in world.search(type=ewhr_ns.AgentAction):
            if not hasattr(a, 'name') or a.name in node_ids:
                continue
            node_ids.add(a.name)
            one_shot_val = getattr(a, 'is_one_shot', None)
            if isinstance(one_shot_val, list): one_shot_val = one_shot_val[0] if one_shot_val else None
            nodes.append({
                "id": a.name,
                "label": a.name,
                "category": "act",
                "is_one_shot": bool(one_shot_val) if one_shot_val is not None else False
            })
            preconditions = getattr(a, "has_precondition", [])
            if not isinstance(preconditions, list):
                preconditions = [preconditions]
            for p in preconditions:
                if hasattr(p, 'name'):
                    edges.append({
                        "source": p.name,
                        "target": a.name,
                        "label": "has_precondition⁻¹"
                    })

        # 3. PlanActions
        for pa in world.search(type=ewhr_ns.PlanAction):
            add_node(pa, "planact")
            impls = getattr(pa, "is_implemented_by", [])
            if not isinstance(impls, list):
                impls = [impls]
            for i in impls:
                if hasattr(i, 'name'):
                    add_node(i, "act")
                    edges.append({
                        "source": i.name,
                        "target": pa.name,
                        "label": "is_implemented_by⁻¹"
                    })

        # 4. AgentPlans
        for pl in world.search(type=ewhr_ns.AgentPlan):
            add_node(pl, "plan")
            contains = getattr(pl, "contains", [])
            if not isinstance(contains, list):
                contains = [contains]
            for c in contains:
                if hasattr(c, 'name'):
                    add_node(c, "planact")
                    edges.append({
                        "source": c.name,
                        "target": pl.name,
                        "label": "contains⁻¹"
                    })
            satisfies = getattr(pl, "satisfies", [])
            if not isinstance(satisfies, list):
                satisfies = [satisfies]
            for n in satisfies:
                if hasattr(n, 'name'):
                    add_node(n, "norm")
                    edges.append({
                        "source": pl.name,
                        "target": n.name,
                        "label": "satisfies"
                    })

        # 5. Norms
        for n in world.search(type=ewhr_ns.Norm) + world.search(type=nep_ns.Norm):
            add_node(n, "norm")

        # 6. Situation Transitions (nep:succeeds) — OWL-modelled escalation arcs
        for s in world.search(type=ewhr_ns.Situation):
            if not hasattr(s, 'name'):
                continue
            successors = getattr(s, 'succeeds', None)
            if not successors:
                continue
            if not isinstance(successors, list):
                successors = [successors]
            for succ in successors:
                if not hasattr(succ, 'name'):
                    continue
                # Determine trigger type from OWL properties
                req_fact = getattr(s, 'requires_fact', None)
                if isinstance(req_fact, list): req_fact = req_fact[0] if req_fact else None
                timeout_val = getattr(s, 'timeout_sec', None)
                if isinstance(timeout_val, list): timeout_val = timeout_val[0] if timeout_val else None

                if req_fact:
                    edge_label = f"succeeds (fact: {req_fact})"
                    trigger = "fact"
                elif timeout_val is not None:
                    edge_label = f"succeeds ({float(timeout_val):.0f}s timeout)"
                    trigger = "timeout"
                else:
                    edge_label = "nep:succeeds"
                    trigger = "generic"

                edges.append({
                    "source": s.name,
                    "target": succ.name,
                    "label": edge_label,
                    "edge_class": "transition",
                    "trigger": trigger
                })

        return {"nodes": nodes, "edges": edges}
    except Exception as e:
        print(f"[ontology_ui_server] Error loading dynamic graph: {e}")
        return {"nodes": [], "edges": []}

class StateBuffer:
    def __init__(self):
        self.lock = threading.Lock()
        self.telemetry = {}
        self.active_situation = "None"
        self.speed_limit = 1.5
        self.ontology_veto = False
        self.odom = {"x": 0.0, "y": 0.0, "yaw": 0.0, "linear_speed": 0.0, "angular_speed": 0.0}
        self.cmd_vel = {"linear_x": 0.0, "angular_z": 0.0}
        self.ontology_graph = build_dynamic_ontology_graph()
        self.connected_clients = set()

    def get_full_state(self):
        with self.lock:
            return {
                "type": "state_update",
                "telemetry": self.telemetry,
                "active_situation": self.active_situation,
                "speed_limit": self.speed_limit,
                "ontology_veto": self.ontology_veto,
                "odom": self.odom,
                "cmd_vel": self.cmd_vel,
                "ontology_graph": self.ontology_graph
            }

STATE = StateBuffer()

class CustomHTTPRequestHandler(http.server.SimpleHTTPRequestHandler):
    def __init__(self, *args, directory=None, ros_node=None, **kwargs):
        self.ros_node = ros_node
        super().__init__(*args, directory=directory, **kwargs)

    def do_POST(self):
        if self.path == "/api/trigger_situation":
            content_length = int(self.headers.get('Content-Length', 0))
            body = self.rfile.read(content_length).decode('utf-8')
            try:
                data = json.loads(body)
                sit_name = data.get("situation", "").strip()
                if sit_name and self.ros_node:
                    msg = String()
                    msg.data = sit_name
                    self.ros_node.situation_pub.publish(msg)
                    response = {"status": "success", "triggered": sit_name}
                else:
                    response = {"status": "error", "message": "Invalid situation name"}
            except Exception as e:
                response = {"status": "error", "message": str(e)}

            self.send_response(200)
            self.send_header("Content-Type", "application/json")
            self.send_header("Access-Control-Allow-Origin", "*")
            self.end_headers()
            self.wfile.write(json.dumps(response).encode('utf-8'))
        elif self.path == "/api/teleop":
            content_length = int(self.headers.get('Content-Length', 0))
            body = self.rfile.read(content_length).decode('utf-8')
            try:
                data = json.loads(body)
                lin_x = float(data.get("linear_x", 0.0))
                ang_z = float(data.get("angular_z", 0.0))
                if self.ros_node:
                    self.ros_node.publish_teleop(lin_x, ang_z)
                response = {"status": "success", "linear_x": lin_x, "angular_z": ang_z}
            except Exception as e:
                response = {"status": "error", "message": str(e)}

            self.send_response(200)
            self.send_header("Content-Type", "application/json")
            self.send_header("Access-Control-Allow-Origin", "*")
            self.end_headers()
            self.wfile.write(json.dumps(response).encode('utf-8'))
        else:
            self.send_error(404, "Endpoint not found")

    def end_headers(self):
        self.send_header("Access-Control-Allow-Origin", "*")
        super().end_headers()

class OntologyUIServer(Node):
    def __init__(self):
        super().__init__('ontology_ui_server')

        # Subscriptions
        self.telemetry_sub = self.create_subscription(
            String, '/ontology/decision_telemetry', self.telemetry_cb, 10
        )
        self.situation_sub = self.create_subscription(
            String, '/active_situation', self.situation_cb, 10
        )
        self.odom_sub = self.create_subscription(
            Odometry, '/odom', self.odom_cb, 10
        )
        self.cmd_vel_sub = self.create_subscription(
            Twist, '/cmd_vel', self.cmd_vel_cb, 10
        )
        self.speed_limit_sub = self.create_subscription(
            Float32, '/speed_limit', self.speed_limit_cb, 10
        )
        self.veto_sub = self.create_subscription(
            Bool, '/ontology_veto', self.veto_cb, 10
        )

        # Publishers
        self.situation_pub = self.create_publisher(String, '/active_situation', 10)
        self.teleop_pub = self.create_publisher(Twist, '/cmd_vel_teleop', 10)

        # Determine web_ui root folder
        try:
            from ament_index_python.packages import get_package_share_directory
            self.web_dir = os.path.join(get_package_share_directory('startover'), 'web_ui')
        except Exception:
            self.web_dir = ""

        if not self.web_dir or not os.path.exists(self.web_dir):
            pkg_dir = os.path.dirname(os.path.abspath(__file__))
            self.web_dir = os.path.join(pkg_dir, 'web_ui')
            if not os.path.exists(self.web_dir):
                workspace_dir = os.path.dirname(os.path.dirname(os.path.dirname(pkg_dir)))
                self.web_dir = os.path.join(workspace_dir, 'startover', 'web_ui')

        self.loop = None
        self.get_logger().info(f"[UI Server] Serving Static UI from: {self.web_dir}")

        # Start HTTP static server in background thread
        self.http_thread = threading.Thread(target=self._run_http_server, daemon=True)
        self.http_thread.start()

        # Start WebSocket server in background thread
        self.ws_thread = threading.Thread(target=self._run_ws_server, daemon=True)
        self.ws_thread.start()

    def telemetry_cb(self, msg):
        try:
            data = json.loads(msg.data)
            with STATE.lock:
                STATE.telemetry = data
            self.broadcast_state()
        except Exception:
            pass

    def situation_cb(self, msg):
        with STATE.lock:
            STATE.active_situation = msg.data.strip()
        self.broadcast_state()

    def speed_limit_cb(self, msg):
        with STATE.lock:
            STATE.speed_limit = float(msg.data)
        self.broadcast_state()

    def veto_cb(self, msg):
        with STATE.lock:
            STATE.ontology_veto = bool(msg.data)
        self.broadcast_state()

    def cmd_vel_cb(self, msg):
        with STATE.lock:
            STATE.cmd_vel = {
                "linear_x": msg.linear.x,
                "angular_z": msg.angular.z
            }
        self.broadcast_state()

    def odom_cb(self, msg):
        p = msg.pose.pose.position
        o = msg.pose.pose.orientation

        # Quaternion to Yaw calculation
        siny_cosp = 2.0 * (o.w * o.z + o.x * o.y)
        cosy_cosp = 1.0 - 2.0 * (o.y * o.y + o.z * o.z)
        yaw = math.atan2(siny_cosp, cosy_cosp)

        lin_spd = math.hypot(msg.twist.twist.linear.x, msg.twist.twist.linear.y)
        ang_spd = msg.twist.twist.angular.z

        with STATE.lock:
            STATE.odom = {
                "x": round(p.x, 3),
                "y": round(p.y, 3),
                "yaw": round(yaw, 3),
                "linear_speed": round(lin_spd, 3),
                "angular_speed": round(ang_spd, 3)
            }
        self.broadcast_state()

    def publish_teleop(self, linear_x, angular_z):
        twist = Twist()
        twist.linear.x = float(linear_x)
        twist.angular.z = float(angular_z)
        self.teleop_pub.publish(twist)
        self.get_logger().info(f"[UI Server] Teleop command dispatched: linear={linear_x}, angular={angular_z}")

    def broadcast_state(self):
        state_msg = json.dumps(STATE.get_full_state())
        if self.loop and self.loop.is_running():
            asyncio.run_coroutine_threadsafe(self._async_broadcast(state_msg), self.loop)

    async def _async_broadcast(self, msg):
        if STATE.connected_clients:
            await asyncio.gather(
                *[client.send(msg) for client in list(STATE.connected_clients)],
                return_exceptions=True
            )

    def _run_http_server(self):
        handler_factory = lambda *args, **kwargs: CustomHTTPRequestHandler(
            *args, directory=self.web_dir, ros_node=self, **kwargs
        )
        socketserver.TCPServer.allow_reuse_address = True
        with socketserver.TCPServer(("", HTTP_PORT), handler_factory) as httpd:
            self.get_logger().info(f"[UI Server] HTTP Dashboard ready at http://localhost:{HTTP_PORT}")
            httpd.serve_forever()

    def _run_ws_server(self):
        self.loop = asyncio.new_event_loop()
        asyncio.set_event_loop(self.loop)

        async def handler(websocket):
            STATE.connected_clients.add(websocket)
            try:
                await websocket.send(json.dumps(STATE.get_full_state()))
                async for message in websocket:
                    try:
                        data = json.loads(message)
                        if data.get("type") == "teleop":
                            lin_x = float(data.get("linear_x", 0.0))
                            ang_z = float(data.get("angular_z", 0.0))
                            self.publish_teleop(lin_x, ang_z)
                    except Exception:
                        pass
            except Exception:
                pass
            finally:
                STATE.connected_clients.remove(websocket)

        async def main_ws():
            async with websockets.serve(handler, "0.0.0.0", WS_PORT):
                self.get_logger().info(f"[UI Server] WebSocket Telemetry server live on ws://localhost:{WS_PORT}")
                await asyncio.Future()

        self.loop.run_until_complete(main_ws())

def main(args=None):
    rclpy.init(args=args)
    node = OntologyUIServer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()

if __name__ == '__main__':
    main()
