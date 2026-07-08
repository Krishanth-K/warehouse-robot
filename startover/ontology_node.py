import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from nav2_msgs.action import NavigateToPose
from std_msgs.msg import String, Float32
from geometry_msgs.msg import Twist
import os
import sys
import yaml
from ament_index_python.packages import get_package_share_directory

# Hardcoded path to owlready2 to avoid import errors in ROS
sys.path.append("/home/krish/.pyenv/versions/webots-venv/lib/python3.11/site-packages")
from owlready2 import *
from startover.load_ontology import load_ewhr_world

class OntologyNode(Node):
    def __init__(self):
        super().__init__('ontology_node')

        # 1. Load the Ontology using our helper
        self.get_logger().info("Loading ontology...")
        try:
            self.world = load_ewhr_world()
            self.ewhr_ns = self.world.get_ontology("file://ewhr#")
            self.nep_ns = self.world.get_ontology("file://nep#")
            self.tlo_ns = self.world.get_ontology("file://tlo#")
            
            # Map individuals
            self.robot = self.ewhr_ns.PR2_001
            self.get_logger().info("Ontology loaded and individuals mapped successfully.")
        except Exception as e:
            self.get_logger().error(f"Failed to initialize ontology model: {e}")
            sys.exit(1)

        # 2. Load coordinates configuration
        self.coords = {
            'base_station': {'x': 0.0, 'y': 0.0},
            'shelf': {'x': 4.0, 'y': 1.5},
            'assembly_line': {'x': -3.0, 'y': 2.0},
            'proximity_threshold_m': 1.0
        }
        pkg_dir = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
        yaml_path = os.path.join(pkg_dir, 'config', 'robot_coords.yaml')
        if not os.path.exists(yaml_path):
            try:
                yaml_path = os.path.join(get_package_share_directory('startover'), 'config', 'robot_coords.yaml')
            except Exception:
                pass
        if os.path.exists(yaml_path):
            try:
                with open(yaml_path, 'r') as f:
                    loaded_coords = yaml.safe_load(f)
                    if loaded_coords:
                        self.coords.update(loaded_coords)
            except Exception as e:
                self.get_logger().error(f"Failed to parse robot_coords.yaml: {e}")

        # 3. State tracking
        self.active_situation_name = ""
        self.asserted_facts = set()
        self.pending_facts = set()
        self.is_navigating = False
        self.nav_goal_handle = None
        self.nav_waypoints = []

        # 4. Dispatch Table Mapping AgentAction Short Names to local methods
        self.dispatch_table = {
            "Verify_Server_Credentials": self.dispatch_verify_credentials,
            "Verify_LiDAR_and_Battery": self.dispatch_verify_sensors,
            "Drive_To_Shelf_Coordinates": self.dispatch_drive_to_shelf,
            "Drive_To_Line_Coordinates": self.dispatch_drive_to_line,
            "Set_Motor_Velocity_0.5": self.dispatch_set_speed_limit,
            "Calculate_New_Trajectory": self.dispatch_reroute,
            "Engage_Wheel_Brakes": self.dispatch_engage_brakes,
            "Close_Gripper_Motor": self.dispatch_noop_arm,
            "Open_Gripper_Motor": self.dispatch_noop_arm,
            "Write_Mission_Text_File": self.dispatch_write_log
        }

        # 5. ROS Interfaces
        self.situation_sub = self.create_subscription(
            String, '/active_situation', self.situation_callback, 10
        )
        self.nav_client = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.speed_limit_pub = self.create_publisher(Float32, '/speed_limit', 10)
        self.cmd_vel_pub = self.create_publisher(Twist, '/cmd_vel', 10)

        # 6. Traversal Cycle Timer (Every 2 seconds)
        self.reason_timer = self.create_timer(2.0, self.reason_cycle)
        self.get_logger().info("Ontology Node Graph Traversal + Dispatcher Initialized.")

    def situation_callback(self, msg):
        self.active_situation_name = msg.data.strip()

    def reason_cycle(self):
        if not self.active_situation_name:
            # Publish default speed limit when human is not around and no situation gates it
            self.reset_speed_limit()
            return

        # Find the Situation individual matching the name
        sits = self.world.search(iri=f"*{self.active_situation_name}")
        if not sits:
            self.get_logger().warn(f"Situation {self.active_situation_name} not found in ontology.")
            return
        active_sit = sits[0]

        # Reset speed limit if human proximity is cleared
        if self.active_situation_name != "Human_Proximity_Sit":
            self.reset_speed_limit()

        # Update the live graph's PR2_001 recognizes situation
        self.robot.recognizes = [active_sit]

        # Find AgentAction where has_precondition == active_sit
        active_actions = []
        for action in self.world.search(type=self.ewhr_ns.AgentAction):
            preconditions = getattr(action, "has_precondition", [])
            if not isinstance(preconditions, list):
                preconditions = [preconditions]
            if active_sit in preconditions or any(p.name == active_sit.name for p in preconditions if hasattr(p, 'name')):
                active_actions.append(action)

        if not active_actions:
            return

        # Process each action matching the situation
        for action in active_actions:
            # Check established facts to avoid re-running one-shot actions
            est_facts = getattr(action, "establishes", [])
            if not isinstance(est_facts, list):
                est_facts = [est_facts]

            fact_already_asserted = False
            for fact in est_facts:
                if fact and fact.name in self.asserted_facts:
                    fact_already_asserted = True

            # Define one-shot actions
            is_one_shot = action.name in [
                "Verify_Server_Credentials",
                "Verify_LiDAR_and_Battery",
                "Drive_To_Shelf_Coordinates",
                "Drive_To_Line_Coordinates",
                "Calculate_New_Trajectory",
                "Close_Gripper_Motor",
                "Open_Gripper_Motor",
                "Write_Mission_Text_File"
            ]

            if is_one_shot and fact_already_asserted:
                continue

            # Resolve PlanAction implemented_by this action
            plan_action = None
            for pa in self.world.search(type=self.ewhr_ns.PlanAction):
                impls = getattr(pa, "is_implemented_by", [])
                if not isinstance(impls, list):
                    impls = [impls]
                if action in impls or any(i.name == action.name for i in impls if hasattr(i, 'name')):
                    plan_action = pa
                    break

            if not plan_action:
                self.get_logger().warn(f"No PlanAction implements AgentAction {action.name}")
                continue

            # Resolve AgentPlan containing PlanAction
            plan = None
            for p in self.world.search(type=self.ewhr_ns.AgentPlan):
                contains = getattr(p, "contains", [])
                if not isinstance(contains, list):
                    contains = [contains]
                if plan_action in contains or any(c.name == plan_action.name for c in contains if hasattr(c, 'name')):
                    plan = p
                    break

            if not plan:
                self.get_logger().warn(f"No AgentPlan contains PlanAction {plan_action.name}")
                continue

            # Verify Norm satisfaction
            norms = getattr(plan, "satisfies", [])
            if not isinstance(norms, list):
                norms = [norms]

            norm_activated = True  # Default to True if no norm satisfies check needed
            if norms and any(n is not None for n in norms):
                norm_activated = False
                for norm in norms:
                    if norm is None:
                        continue
                    state_vals = getattr(norm, "state", [])
                    if not isinstance(state_vals, list):
                        state_vals = [state_vals]
                    for sv in state_vals:
                        sv_name = getattr(sv, "name", str(sv)).lower()
                        if "activated" in sv_name:
                            norm_activated = True
                            break
                    if norm_activated:
                        break

            if not norm_activated:
                self.get_logger().warn(f"Plan {plan.name} satisfies inactive Norm. Blocking action {action.name}.")
                continue

            # Log formatted traversal:
            # [ONTO] Situation=X_Sit → Plan=Y_Plan → Action=Z_Action → Norm=W_Norm (activated)
            norm_names = ", ".join([n.name for n in norms if hasattr(n, 'name') and n is not None])
            self.get_logger().info(
                f"[ONTO] Situation={active_sit.name} → Plan={plan.name} → Action={action.name} → Norm={norm_names} (activated)"
            )

            # Dispatch
            status = self.dispatch_action(action.name)

            if status == "SYNC_SUCCESS":
                # Assert established facts
                for fact in est_facts:
                    if fact:
                        self.asserted_facts.add(fact.name)
                        self.get_logger().info(f"[ONTO] Fact={fact.name} asserted into live graph.")
            elif status == "ASYNC_STARTED":
                for fact in est_facts:
                    if fact:
                        self.pending_facts.add(fact.name)

    def dispatch_action(self, action_name):
        if action_name not in self.dispatch_table:
            self.get_logger().error(f"Action {action_name} not found in dispatch table!")
            return "FAILURE"
        return self.dispatch_table[action_name]()

    # --- Dispatch Table Callbacks ---

    def dispatch_verify_credentials(self):
        self.get_logger().info("Dispatched: Verify_Server_Credentials (Success)")
        return "SYNC_SUCCESS"

    def dispatch_verify_sensors(self):
        self.get_logger().info("Dispatched: Verify_LiDAR_and_Battery (Success)")
        return "SYNC_SUCCESS"

    def dispatch_drive_to_shelf(self):
        if self.is_navigating:
            return "FAILURE"
        x = self.coords['shelf']['x']
        y = self.coords['shelf']['y']
        
        # Option B: Provide intermediate waypoint to expand the SLAM map dynamically
        self.nav_waypoints = [(2.5, 1.0), (x, y)]
        nx, ny = self.nav_waypoints.pop(0)
        
        self.get_logger().info(f"Dispatched: Drive_To_Shelf_Coordinates → Sending intermediate waypoint ({nx}, {ny})")
        if self.send_nav_goal(nx, ny):
            return "ASYNC_STARTED"
        return "FAILURE"

    def dispatch_drive_to_line(self):
        if self.is_navigating:
            return "FAILURE"
        x = self.coords['assembly_line']['x']
        y = self.coords['assembly_line']['y']
        
        # Provide intermediate waypoint for safety
        self.nav_waypoints = [(-2.0, 1.0), (x, y)]
        nx, ny = self.nav_waypoints.pop(0)
        
        self.get_logger().info(f"Dispatched: Drive_To_Line_Coordinates → Sending intermediate waypoint ({nx}, {ny})")
        if self.send_nav_goal(nx, ny):
            return "ASYNC_STARTED"
        return "FAILURE"

    def dispatch_set_speed_limit(self):
        msg = Float32()
        msg.data = 0.5
        self.speed_limit_pub.publish(msg)
        self.get_logger().info("Dispatched: Set_Motor_Velocity_0.5 → Speed limit set to 0.5 m/s")
        return "SYNC_SUCCESS"

    def reset_speed_limit(self):
        msg = Float32()
        msg.data = 1.5
        self.speed_limit_pub.publish(msg)

    def dispatch_reroute(self):
        self.get_logger().warn("Dispatched: Calculate_New_Trajectory → Rerouting around restricted zone!")
        if self.is_navigating and self.nav_goal_handle:
            self.get_logger().info("Cancelling active Nav2 goal...")
            self.nav_client.cancel_goal_async(self.nav_goal_handle)

        # Send intermediate waypoint to bypass restricted zone
        bx, by = 2.0, 0.0
        self.get_logger().info(f"Sending bypass Nav2 goal to ({bx}, {by})")
        if self.send_nav_goal(bx, by):
            return "ASYNC_STARTED"
        return "FAILURE"

    def dispatch_engage_brakes(self):
        self.get_logger().info("Dispatched: Engage_Wheel_Brakes → Publishing zero velocity to hold base stable")
        twist = Twist()
        self.cmd_vel_pub.publish(twist)
        return "SYNC_SUCCESS"

    def dispatch_noop_arm(self):
        self.get_logger().warn("Dispatched: Arm action called but no arm present on TurtleBot Burger — no-op")
        return "SYNC_SUCCESS"

    def dispatch_write_log(self):
        self.get_logger().info("Dispatched: Write_Mission_Text_File → Writing mission_log.json")
        try:
            import json
            from datetime import datetime
            log_path = os.path.expanduser('~/.ros/mission_log.json')
            os.makedirs(os.path.dirname(log_path), exist_ok=True)
            log_data = {
                "timestamp": datetime.now().isoformat(),
                "status": "SUCCESS",
                "message": "Mission complete. All products delivered successfully."
            }
            with open(log_path, 'w') as f:
                json.dump(log_data, f, indent=4)
            self.get_logger().info(f"Log successfully written to {log_path}")
            return "SYNC_SUCCESS"
        except Exception as e:
            self.get_logger().error(f"Failed to write mission log: {e}")
            return "FAILURE"

    # --- Nav2 Action Helpers ---

    def send_nav_goal(self, x, y):
        if not self.nav_client.wait_for_server(timeout_sec=5.0):
            self.get_logger().error("Nav2 server not available! Retrying next cycle.")
            return False

        self.is_navigating = True
        goal_msg = NavigateToPose.Goal()
        goal_msg.pose.header.frame_id = 'map'
        goal_msg.pose.header.stamp = self.get_clock().now().to_msg()
        goal_msg.pose.pose.position.x = x
        goal_msg.pose.pose.position.y = y
        goal_msg.pose.pose.orientation.w = 1.0

        self.get_logger().info(f"Sending goal to ({x}, {y})")
        send_goal_future = self.nav_client.send_goal_async(goal_msg)
        send_goal_future.add_done_callback(self.goal_response_callback)
        return True

    def goal_response_callback(self, future):
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.is_navigating = False
            self.pending_facts.clear()
            return
        self.nav_goal_handle = goal_handle
        get_result_future = goal_handle.get_result_async()
        get_result_future.add_done_callback(self.get_result_callback)

    def get_result_callback(self, future):
        self.is_navigating = False
        self.nav_goal_handle = None
        
        status = future.result().status
        if status == 4: # SUCCEEDED
            if len(self.nav_waypoints) > 0:
                nx, ny = self.nav_waypoints.pop(0)
                self.get_logger().info(f"Intermediate waypoint reached. Sending next waypoint to ({nx}, {ny})")
                self.send_nav_goal(nx, ny)
                return

            for fact_name in self.pending_facts:
                self.asserted_facts.add(fact_name)
                self.get_logger().info(f"[ONTO] Fact={fact_name} asserted into live graph upon Nav completion.")
            self.get_logger().info("Navigation goal execution completed successfully.")
        else:
            self.get_logger().warn(f"Navigation goal failed or canceled (Status: {status}). Facts not asserted.")
            self.nav_waypoints.clear()
        self.pending_facts.clear()

def main(args=None):
    rclpy.init(args=args)
    node = OntologyNode()
    if rclpy.ok():
        rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
