import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import Odometry, Path
import json
import yaml
import os
from ament_index_python.packages import get_package_share_directory

class SituationNode(Node):
    """Dummy / simulated situation recognizer (not a perception system).

    Publishes ALL situations that currently hold:
      - `/active_situations`: JSON array, mission situation first, then overlays.
      - `/active_situation`: the primary (mission) situation only.

    Mission situation: derived from asserted facts (read from
    `/ontology/decision_telemetry`) plus robot position near the shelf/line.
    Overlays: Human_Proximity_Sit, Maintenance_In_Progress_Sit, Urgent_Order_Sit,
    Emergency_Override_Sit (scripted /sim_events), Restricted_Zone_Path_Sit (Nav2
    plan crosses a restricted area) and Zone_Exited_Sit (robot just left one).
    Geometry (shelf, line, base, restricted areas) is read from the ontology's
    WarehouseArea / TaskAssignment individuals; robot_coords.yaml is a fallback.
    Obstacle avoidance belongs to Nav2 and the cmd_vel_filter e-stop.
    """

    def __init__(self):
        super().__init__('situation_node')
        
        # 1. Load coordinates configuration
        self.coords = {
            'base_station': {'x': 0.0, 'y': 0.0},
            'shelf': {'x': 4.0, 'y': 1.5},
            'assembly_line': {'x': -3.0, 'y': 2.0},
            'restricted_zone': {
                'polygon': [[1.0, 3.0], [3.0, 3.0], [3.0, 5.0], [1.0, 5.0]]
            },
            'proximity_threshold_m': 1.0
        }
        
        # Try loading coords from YAML file
        pkg_dir = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
        yaml_path = os.path.join(pkg_dir, 'config', 'robot_coords.yaml')
        if not os.path.exists(yaml_path):
            try:
                yaml_path = os.path.join(get_package_share_directory('startover'), 'config', 'robot_coords.yaml')
            except Exception:
                pass
                
        if os.path.exists(yaml_path):
            self.get_logger().info(f"Loading spatial config from: {yaml_path}")
            try:
                with open(yaml_path, 'r') as f:
                    loaded_coords = yaml.safe_load(f)
                    if loaded_coords:
                        self.coords.update(loaded_coords)
            except Exception as e:
                self.get_logger().error(f"Failed to parse robot_coords.yaml: {e}")
        else:
            self.get_logger().warn(f"robot_coords.yaml not found at {yaml_path}. Using defaults.")
        self.restricted_polygons = [self.coords['restricted_zone']['polygon']]
        self.radii = {}
        self._load_geometry_from_ontology()

        # 2. Setup internal state
        self.current_x = 0.0
        self.current_y = 0.0
        self.human_near = False
        self.maintenance_active = False
        self.urgent_order = False
        self.emergency_override = False
        self.was_in_restricted = False
        self.zone_exit_time = None
        self.zone_exit_hold_sec = 5.0
        self.path_crosses_restricted = False
        self.asserted_facts = set()
        self.line_arrival_time = None   # when the robot reached the line holding the box
        self.box_dropped = False        # dummy: set after a short dwell at the line
        self.drop_dwell_sec = 2.0
        self.start_time = self.get_clock().now()
        self.last_plan_time = self.get_clock().now()
        
        # 3. ROS Subscriptions
        # Goals and coordinates are in the map frame, so prefer AMCL's map-frame
        # pose; /odom drifts and is only a fallback until AMCL publishes.
        self.odom_sub = self.create_subscription(Odometry, '/odom', self.odom_callback, 10)
        self.amcl_sub = self.create_subscription(
            PoseWithCovarianceStamped, '/amcl_pose', self.amcl_callback, 10
        )
        self.have_amcl_pose = False
        self.humans_sub = self.create_subscription(String, '/humans', self.humans_callback, 10)
        self.plan_sub = self.create_subscription(Path, '/plan', self.plan_callback, 10)
        # Asserted facts come from ontology_node's telemetry
        self.telemetry_sub = self.create_subscription(
            String, '/ontology/decision_telemetry', self.telemetry_callback, 10
        )
        # Scripted / manual world events: human_appears, human_leaves,
        # maintenance_start, maintenance_end
        self.sim_events_sub = self.create_subscription(String, '/sim_events', self.sim_event_callback, 10)
        
        # 4. ROS Publishers
        self.authorize_pub = self.create_publisher(String, '/ontology/authorize', 10)
        self.situation_pub = self.create_publisher(String, '/active_situation', 10)
        self.situations_pub = self.create_publisher(String, '/active_situations', 10)

        # 5. Timer to publish active situation (e.g. 0.5s frequency)
        self.pub_timer = self.create_timer(0.5, self.determine_and_publish_situation)
        self.get_logger().info("Situation Recogniser Node Initialized.")

    def _load_geometry_from_ontology(self):
        """Read places and restricted areas from the ontology (single source of truth)."""
        try:
            from startover.venv_utils import ensure_venv_site_packages
            ensure_venv_site_packages()
            from startover.load_ontology import load_ewhr_world
            from startover.world_model import load_world_model
            wm = load_world_model(load_ewhr_world())
        except Exception as e:
            self.get_logger().warn(f"Ontology geometry unavailable ({e}); using robot_coords.yaml")
            return
        places, task = wm["places"], wm["task"]
        for key, role in (("base_station", "start"), ("shelf", "pickup"), ("assembly_line", "deliver")):
            place = places.get(task.get(role) or "")
            if place and "x" in place:
                self.coords[key] = {"x": place["x"], "y": place["y"]}
                self.radii[key] = place.get("radius", self.coords['proximity_threshold_m'])
        restricted = [a["boundary"] for a in wm["areas"].values() if a.get("area_type") == "restricted_area" and a.get("boundary")]
        if restricted:
            self.restricted_polygons = [[list(p) for p in poly] for poly in restricted]
        self.get_logger().info(
            f"Geometry from ontology: shelf={self.coords['shelf']} line={self.coords['assembly_line']} "
            f"restricted areas={len(self.restricted_polygons)}"
        )

    def odom_callback(self, msg):
        if self.have_amcl_pose:
            return
        self.current_x = msg.pose.pose.position.x
        self.current_y = msg.pose.pose.position.y

    def amcl_callback(self, msg):
        self.have_amcl_pose = True
        self.current_x = msg.pose.pose.position.x
        self.current_y = msg.pose.pose.position.y

    def humans_callback(self, msg):
        # Manual trigger: assert proximity if message content indicates a human is close
        data = msg.data.lower().strip()
        if data in ['near', 'proximity', 'close', 'true'] or (len(data) > 0 and data not in ['far', 'none', 'false', 'clear']):
            self.human_near = True
        else:
            self.human_near = False

    def telemetry_callback(self, msg):
        try:
            self.asserted_facts = set(json.loads(msg.data).get("asserted_facts", []))
        except (ValueError, AttributeError):
            pass

    def sim_event_callback(self, msg):
        raw = msg.data.strip()
        event, _, arg = raw.partition(':')
        event = event.strip().lower()
        arg = arg.strip()
        if event == 'urgent_order':
            self.urgent_order = True
        elif event == 'urgent_cleared':
            self.urgent_order = False
        elif event == 'emergency_override':
            # optional ':<Agent>' = who authorises the emergency (e.g. Supervisor_A)
            self.emergency_override = True
            if arg:
                self.authorize_pub.publish(String(data=arg))
        elif event == 'emergency_end':
            self.emergency_override = False
        elif event == 'human_appears':
            self.human_near = True
        elif event == 'human_leaves':
            self.human_near = False
        elif event == 'maintenance_start':
            self.maintenance_active = True
        elif event == 'maintenance_end':
            self.maintenance_active = False
        else:
            self.get_logger().warn(f"[SIM-EVENT] Unknown event '{msg.data}'.")
            return
        self.get_logger().info(f"[SIM-EVENT] {event}")

    def plan_callback(self, msg):
        self.last_plan_time = self.get_clock().now()
        # Check if the Nav2 plan path crosses a restricted area polygon
        crosses = False
        for pose_stamped in msg.poses:
            px = pose_stamped.pose.position.x
            py = pose_stamped.pose.position.y
            if any(self.is_point_in_polygon(px, py, poly) for poly in self.restricted_polygons):
                crosses = True
                break
        self.path_crosses_restricted = crosses

    def is_point_in_polygon(self, x, y, poly):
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

    def _dist(self, key):
        return ((self.current_x - self.coords[key]['x'])**2 +
                (self.current_y - self.coords[key]['y'])**2)**0.5

    def mission_situation(self):
        """Primary mission situation from asserted facts + position (dummy logic)."""
        default_th = self.coords['proximity_threshold_m']
        facts = self.asserted_facts

        if "Mission_Logged_Fact" in facts or self.box_dropped:
            return "Mission_Complete_Sit"

        if "Box_X_Is_Held_Fact" in facts:
            if self._dist('assembly_line') < self.radii.get('assembly_line', default_th):
                now = self.get_clock().now()
                if self.line_arrival_time is None:
                    self.line_arrival_time = now
                elif (now - self.line_arrival_time).nanoseconds / 1e9 >= self.drop_dwell_sec:
                    self.box_dropped = True  # dummy: dwell at the line == box released
                    return "Mission_Complete_Sit"
                return "At_Assembly_Line_Sit"
            self.line_arrival_time = None
            return "Holding_Box_Sit"

        if "System_Healthy_Fact" not in facts:
            # Startup: ontology's fact-driven nep:succeeds chain advances
            # Authorization_Required -> System_Startup -> At_Base_Station.
            return "Authorization_Required_Sit"

        if self._dist('shelf') < self.radii.get('shelf', default_th):
            return "Box_Lift_Ready_Sit"

        # Healthy, box not yet held, not at the shelf: heading to the shelf.
        return "At_Base_Station_Sit"

    def determine_and_publish_situation(self):
        mission = self.mission_situation()
        active = [mission]

        if self.human_near:
            active.append("Human_Proximity_Sit")

        if self.maintenance_active:
            active.append("Maintenance_In_Progress_Sit")

        if self.urgent_order:
            active.append("Urgent_Order_Sit")

        if self.emergency_override:
            active.append("Emergency_Override_Sit")

        # Zone_Exited_Sit: the robot was inside a restricted area and just left it
        inside = any(self.is_point_in_polygon(self.current_x, self.current_y, p) for p in self.restricted_polygons)
        now = self.get_clock().now()
        if self.was_in_restricted and not inside:
            self.zone_exit_time = now
        self.was_in_restricted = inside
        if self.zone_exit_time is not None:
            if (now - self.zone_exit_time).nanoseconds / 1e9 <= self.zone_exit_hold_sec:
                active.append("Zone_Exited_Sit")
            else:
                self.zone_exit_time = None

        if self.path_crosses_restricted:
            if (self.get_clock().now() - self.last_plan_time).nanoseconds / 1e9 > 5.0:
                self.path_crosses_restricted = False  # stale plan
            else:
                active.append("Restricted_Zone_Path_Sit")

        msg = String()
        msg.data = mission
        self.situation_pub.publish(msg)
        lst = String()
        lst.data = json.dumps(active)
        self.situations_pub.publish(lst)

def main(args=None):
    rclpy.init(args=args)
    node = SituationNode()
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
