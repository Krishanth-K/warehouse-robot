import json
import math
import os
import sys

import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from nav_msgs.msg import Odometry, Path
from rclpy.node import Node
from std_msgs.msg import String

# owlready2 import with fallback paths for ROS environments
try:
    import owlready2  # noqa: F401
except ImportError:
    home = os.path.expanduser("~")
    possible_paths = [
        os.path.join(home, ".pyenv/versions/3.11.0/envs/ros-venv/lib/python3.11/site-packages"),
        os.path.join(home, ".pyenv/versions/webots-venv/lib/python3.11/site-packages"),
    ]
    for path in possible_paths:
        if os.path.exists(path):
            sys.path.append(path)
            break
    import owlready2  # noqa: F401

from startover.load_ontology import load_ewhr_world


class SituationNode(Node):
    """
    Situation Recognition Node — Ontology-Driven.

    Responsibility: detect physical world states from raw sensor data and
    publish the set of all currently-active Situation individuals as a
    comma-separated string on /active_situation.

    Design principles:
    - Detection rules are loaded from the OWL ontology at startup.
      Each ewhr:Situation individual with a ewhr:detection_condition
      data property becomes an evaluable rule.
    - Each situation is evaluated INDEPENDENTLY against its own detection condition.
    - Multiple situations can be simultaneously true and are all published.
    - NO priority ordering happens here — the ontology (via deontic norms) decides
      what to do when multiple situations are active at once.
    - ROS subscriptions are created dynamically based on which topics
      the loaded rules reference.
    """

    def __init__(self):
        super().__init__("situation_node")

        # 1. Load coordinates configuration (waypoint names → {x, y})
        self.coords = {
            "base_station": {"x": 0.0, "y": 0.0},
            "shelf": {"x": 4.0, "y": 1.5},
            "assembly_line": {"x": -3.0, "y": 2.0},
            "restricted_zone": {"polygon": [[1.0, 3.0], [3.0, 3.0], [3.0, 5.0], [1.0, 5.0]]},
            "proximity_threshold_m": 1.0,
        }
        self._load_coords_yaml()

        # 2. Load ontology and extract detection rules
        self.get_logger().info("Loading ontology for situation detection rules...")
        try:
            self.world = load_ewhr_world()
            self.ewhr_ns = self.world.get_ontology("file://ewhr#")
            self.get_logger().info("Ontology loaded successfully.")
        except Exception as e:
            self.get_logger().error(f"Failed to load ontology: {e}")
            self.get_logger().warn("Falling back to empty rule set — no situations will fire.")
            self.world = None
            self.ewhr_ns = None

        self.rules = []
        self._load_detection_rules()

        # 3. Internal sensor state
        self.current_x = 0.0
        self.current_y = 0.0
        self.human_near = False
        self.path_crosses_restricted = False
        self.start_time = self.get_clock().now()
        self.last_plan_time = self.get_clock().now()

        # Last-published set, used to suppress repeated identical log output
        self._last_published: frozenset = frozenset()

        # 4. Dynamic ROS subscriptions based on loaded rules
        self._create_dynamic_subscriptions()

        # 5. ROS Publishers
        self.situation_pub = self.create_publisher(String, "/active_situation", 10)

        # Simulated humans publisher (for demo / testing)
        self.humans_pub = self.create_publisher(String, "/humans", 10)

        # 6. Evaluation timer (every 0.5 s)
        self.pub_timer = self.create_timer(0.5, self.evaluate_and_publish)
        self.get_logger().info("Situation Recognition Node initialized.")

    # -- Configuration loading -----------------------------------------------

    def _load_coords_yaml(self):
        """Load spatial waypoint coordinates from robot_coords.yaml."""
        pkg_dir = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
        yaml_path = os.path.join(pkg_dir, "config", "robot_coords.yaml")
        if not os.path.exists(yaml_path):
            try:
                yaml_path = os.path.join(
                    get_package_share_directory("startover"), "config", "robot_coords.yaml"
                )
            except Exception:
                pass

        if os.path.exists(yaml_path):
            self.get_logger().info(f"Loading spatial config from: {yaml_path}")
            try:
                with open(yaml_path, "r") as f:
                    loaded_coords = yaml.safe_load(f)
                    if loaded_coords:
                        self.coords.update(loaded_coords)
            except Exception as e:
                self.get_logger().error(f"Failed to parse robot_coords.yaml: {e}")
        else:
            self.get_logger().warn(f"robot_coords.yaml not found at {yaml_path}. Using defaults.")

    # -- Ontology rule loading -----------------------------------------------

    def _load_detection_rules(self):
        """
        Query the ontology for all ewhr:Situation individuals that have a
        detection_condition data property. Parse each JSON condition into
        a Python dict and store in self.rules.
        """
        if self.ewhr_ns is None:
            self.get_logger().warn("No ontology loaded — skipping rule loading.")
            return

        for sit in self.ewhr_ns.Situation.instances():
            cond_values = getattr(sit, "detection_condition", None)
            if not cond_values:
                continue

            cond_json = cond_values[0] if isinstance(cond_values, list) else cond_values
            try:
                rule = json.loads(cond_json)
            except (json.JSONDecodeError, TypeError) as e:
                self.get_logger().error(
                    f"Invalid detection_condition JSON on {sit.name}: {e}"
                )
                continue

            # Attach the situation IRI local name
            rule["situation_name"] = sit.name

            # Attach the detection source (topic / "clock")
            source_values = getattr(sit, "detection_source", None)
            if source_values:
                rule["source"] = source_values[0] if isinstance(source_values, list) else source_values
            else:
                rule["source"] = None

            self.rules.append(rule)
            self.get_logger().debug(
                f"Loaded rule: {rule['situation_name']} → type={rule['type']}"
            )

        self.get_logger().info(
            f"Loaded {len(self.rules)} detection rules from ontology: "
            f"{[r['situation_name'] for r in self.rules]}"
        )

    # -- Dynamic subscription creation ---------------------------------------

    def _create_dynamic_subscriptions(self):
        """Create ROS subscriptions for each unique data source referenced by rules."""
        sources = {r.get("source") for r in self.rules}
        rule_types = {r.get("type") for r in self.rules}

        # /odom is needed for proximity rules
        if "/odom" in sources or "proximity" in rule_types:
            self.create_subscription(Odometry, "/odom", self.odom_callback, 10)
            self.get_logger().debug("Subscribed to /odom (proximity rules)")

        # /humans is needed for topic_match rules
        if "/humans" in sources:
            self.create_subscription(String, "/humans", self.humans_callback, 10)
            self.get_logger().debug("Subscribed to /humans (topic_match rules)")

        # /plan is needed for path_polygon rules
        if "/plan" in sources:
            self.create_subscription(Path, "/plan", self.plan_callback, 10)
            self.get_logger().debug("Subscribed to /plan (path_polygon rules)")

    # -- Sensor callbacks ----------------------------------------------------

    def odom_callback(self, msg):
        self.current_x = msg.pose.pose.position.x
        self.current_y = msg.pose.pose.position.y

    def humans_callback(self, msg):
        data = msg.data.lower().strip()
        self.human_near = data not in ["far", "none", "false", "clear", ""]

    def plan_callback(self, msg):
        self.last_plan_time = self.get_clock().now()
        # Find the polygon from the path_polygon rule(s)
        for rule in self.rules:
            if rule["type"] == "path_polygon":
                poly = rule.get("polygon")
                if poly:
                    self.path_crosses_restricted = any(
                        self.is_point_in_polygon(
                            ps.pose.position.x, ps.pose.position.y, poly
                        )
                        for ps in msg.poses
                    )
                    return
        # Fallback: check coords config if no rule has a polygon
        poly = self.coords.get("restricted_zone", {}).get("polygon")
        if poly:
            self.path_crosses_restricted = any(
                self.is_point_in_polygon(ps.pose.position.x, ps.pose.position.y, poly)
                for ps in msg.poses
            )
        else:
            self.path_crosses_restricted = False

    # -- Geometry helpers ----------------------------------------------------

    def _dist(self, x1, y1, x2, y2) -> float:
        return math.sqrt((x1 - x2) ** 2 + (y1 - y2) ** 2)

    def is_point_in_polygon(self, x, y, poly) -> bool:
        n = len(poly)
        inside = False
        p1x, p1y = poly[0]
        for i in range(n + 1):
            p2x, p2y = poly[i % n]
            if y > min(p1y, p2y):
                if y <= max(p1y, p2y):
                    if x <= max(p1x, p2x):
                        if p1y != p2y:
                            xinters = (y - p1y) * (p2x - p1x) / (p2y - p1y) + p1x
                        if p1x == p2x or x <= xinters:
                            inside = not inside
            p1x, p1y = p2x, p2y
        return inside

    # -- Situation evaluation ------------------------------------------------

    def _evaluate_all_situations(self) -> set:
        """
        Evaluate every detection rule loaded from the ontology and return
        the full set of currently-active Situation names.

        Each rule is evaluated independently as a pure function of sensor
        state — no priority ordering, no mutual exclusion. The caller
        receives ALL situations that are simultaneously true in the
        physical world right now.
        """
        active = set()
        for rule in self.rules:
            if self._evaluate_rule(rule):
                active.add(rule["situation_name"])
        return active

    def _evaluate_rule(self, rule: dict) -> bool:
        """Dispatch a rule to the appropriate evaluator by type."""
        rtype = rule.get("type")
        if rtype == "uptime":
            return self._eval_uptime(rule)
        elif rtype == "proximity":
            return self._eval_proximity(rule)
        elif rtype == "topic_match":
            return self._eval_topic_match(rule)
        elif rtype == "path_polygon":
            return self._eval_path_polygon(rule)
        else:
            self.get_logger().warn(
                f"Unknown rule type '{rtype}' on {rule.get('situation_name')}"
            )
            return False

    # -- Individual rule evaluators ------------------------------------------

    def _eval_uptime(self, rule: dict) -> bool:
        """Active when node uptime is below max_seconds."""
        max_s = rule.get("max_seconds", 5.0)
        uptime = (self.get_clock().now() - self.start_time).nanoseconds / 1e9
        return uptime < max_s

    def _eval_proximity(self, rule: dict) -> bool:
        """Active when robot is within threshold distance of a named waypoint."""
        waypoint_name = rule.get("waypoint")
        threshold = rule.get("threshold_m", self.coords.get("proximity_threshold_m", 1.0))
        wp = self.coords.get(waypoint_name)
        if not wp or "x" not in wp or "y" not in wp:
            self.get_logger().warn(
                f"Waypoint '{waypoint_name}' not found in coords config "
                f"for rule {rule.get('situation_name')}",
                throttle_duration_sec=10.0,
            )
            return False
        return self._dist(self.current_x, self.current_y, wp["x"], wp["y"]) < threshold

    def _eval_topic_match(self, rule: dict) -> bool:
        """Active when the /humans topic indicates a human is nearby."""
        # Currently specific to the /humans topic boolean state.
        # The absent_values list is evaluated in humans_callback();
        # here we just check the resulting boolean.
        return self.human_near

    def _eval_path_polygon(self, rule: dict) -> bool:
        """Active when the navigation path crosses a restricted polygon."""
        if not self.path_crosses_restricted:
            return False
        expiry = rule.get("expiry_s", 5.0)
        elapsed = (self.get_clock().now() - self.last_plan_time).nanoseconds / 1e9
        if elapsed > expiry:
            self.path_crosses_restricted = False
            return False
        return True

    # -- Main timer callback -------------------------------------------------

    def evaluate_and_publish(self):
        """
        Evaluate all situations, build a comma-separated payload, and publish
        to /active_situation. Logs only when the active set changes.
        """
        active = self._evaluate_all_situations()
        active_frozen = frozenset(active)

        if active_frozen != self._last_published:
            if active:
                self.get_logger().info(
                    f"[SITUATIONS] Active: {', '.join(sorted(active))}"
                )
            else:
                self.get_logger().info("[SITUATIONS] No active situation (robot in transit).")
            self._last_published = active_frozen

        msg = String()
        msg.data = ",".join(sorted(active))   # deterministic order
        self.situation_pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = SituationNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
