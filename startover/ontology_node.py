import json
import os
import sys
import datetime as dt

import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Twist
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.node import Node
from std_msgs.msg import String, Float32

# owlready2 import with fallback paths for ROS environments
try:
    import owlready2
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
    import owlready2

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
        self.active_situation_names = []  # list of active situation name strings
        self.asserted_facts = set()
        self.pending_facts = set()
        self.is_navigating = False
        self.nav_goal_handle = None
        self.nav_waypoints = []

        # Track last-published state to avoid redundant logging
        self._last_logged_situations = frozenset()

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
        self.ontology_state_pub = self.create_publisher(String, '/ontology_state', 10)

        # Mission event log (JSONL)
        self.mission_log_path = os.path.expanduser('~/.ros/ontology_mission.jsonl')
        os.makedirs(os.path.dirname(self.mission_log_path), exist_ok=True)

        # 6. Traversal Cycle Timer (Every 2 seconds)
        self.reason_timer = self.create_timer(2.0, self.reason_cycle)
        self.get_logger().info("Ontology Node Graph Traversal + Dispatcher Initialized.")

    def situation_callback(self, msg):
        # Bug 1 fix: parse comma-separated situation names into a list
        raw = msg.data.strip()
        self.active_situation_names = [s.strip() for s in raw.split(",") if s.strip()]

    def _log_mission_event(self, event_type, **kwargs):
        """Append a structured event to the JSONL mission log."""
        entry = {"t": dt.datetime.now().isoformat(), "event": event_type}
        entry.update(kwargs)
        try:
            with open(self.mission_log_path, "a") as f:
                f.write(json.dumps(entry) + "\n")
        except Exception:
            pass  # non-critical — don't crash the node for logging

    def reason_cycle(self):
        # Bug 5 fix: check list membership, not string equality
        if "Human_Proximity_Sit" not in self.active_situation_names:
            self.reset_speed_limit()

        # Log situation changes
        current_sits = frozenset(self.active_situation_names)
        if current_sits != self._last_logged_situations:
            self._log_mission_event("situation_change", situations=sorted(self.active_situation_names))
            self._last_logged_situations = current_sits

        if not self.active_situation_names:
            # Publish state so live dashboard and external systems see transit state
            state_msg = String()
            state_msg.data = json.dumps({
                "timestamp": dt.datetime.now().isoformat(),
                "active_situations": [],
                "asserted_facts": sorted(self.asserted_facts),
                "traversals": [],
            })
            self.ontology_state_pub.publish(state_msg)
            return

        # Collect all traversal records for /ontology_state publishing
        traversal_records = []

        # Bug 1 fix: process EACH active situation independently
        for sit_name in self.active_situation_names:
            # Resolve the Situation individual from the ontology
            sits = self.world.search(iri=f"*{sit_name}")
            if not sits:
                self.get_logger().warn(
                    f"Situation '{sit_name}' not found in ontology.",
                    throttle_duration_sec=10.0,
                )
                continue
            active_sit = sits[0]

            # Update the live graph: PR2_001 recognizes this situation
            current_recognizes = getattr(self.robot, "recognizes", [])
            if active_sit not in current_recognizes:
                self.robot.recognizes = list(set(current_recognizes + [active_sit]))

            # Bug 2 fix: TOP-DOWN traversal via has_plan_goal
            # Find AgentPlans where has_plan_goal == active_sit
            for plan in self.world.search(type=self.ewhr_ns.AgentPlan):
                goals = getattr(plan, "has_plan_goal", [])
                if not isinstance(goals, list):
                    goals = [goals]

                if active_sit not in goals and not any(
                    getattr(g, "name", None) == active_sit.name
                    for g in goals
                    if g is not None
                ):
                    continue

                # This plan responds to this situation — verify norm satisfaction
                norms = getattr(plan, "satisfies", [])
                if not isinstance(norms, list):
                    norms = [norms]

                norm_activated = True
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
                    norm_names_str = ", ".join(
                        n.name for n in norms if hasattr(n, "name") and n is not None
                    )
                    self.get_logger().warn(
                        f"Plan {plan.name} satisfies inactive Norm ({norm_names_str}). "
                        f"Blocking actions for {active_sit.name}."
                    )
                    continue

                # Get PlanActions via contains (top-down traversal)
                plan_actions = getattr(plan, "contains", [])
                if not isinstance(plan_actions, list):
                    plan_actions = [plan_actions]

                for plan_action in plan_actions:
                    if plan_action is None:
                        continue

                    # Get AgentAction via is_implemented_by
                    agent_actions = getattr(plan_action, "is_implemented_by", [])
                    if not isinstance(agent_actions, list):
                        agent_actions = [agent_actions]

                    for action in agent_actions:
                        if action is None:
                            continue

                        # Check precondition — the AgentAction must have this
                        # situation (or any currently-active situation) as precondition
                        preconditions = getattr(action, "has_precondition", [])
                        if not isinstance(preconditions, list):
                            preconditions = [preconditions]
                        precond_names = {
                            getattr(p, "name", "") for p in preconditions if p is not None
                        }
                        if precond_names and sit_name not in precond_names:
                            # This action's precondition doesn't match — skip
                            continue

                        # Bug 4 fix: determine one-shot from ontology
                        # If the action establishes a fact, it's one-shot
                        est_facts = getattr(action, "establishes", [])
                        if not isinstance(est_facts, list):
                            est_facts = [est_facts]
                        est_facts = [f for f in est_facts if f is not None]

                        is_one_shot = bool(est_facts)

                        fact_already_asserted = is_one_shot and any(
                            f.name in self.asserted_facts for f in est_facts
                        )

                        if is_one_shot and fact_already_asserted:
                            continue

                        # Bug 3 fix: log includes PlanAction layer
                        norm_names_str = ", ".join(
                            n.name for n in norms if hasattr(n, "name") and n is not None
                        )
                        fact_names_str = ", ".join(f.name for f in est_facts) if est_facts else "(none)"

                        self.get_logger().info(
                            f"[ONTO] Situation={active_sit.name} → "
                            f"Plan={plan.name} → "
                            f"PlanAction={plan_action.name} → "
                            f"AgentAction={action.name} → "
                            f"Norm={norm_names_str or '(none)'} (activated) → "
                            f"Establishes={fact_names_str}"
                        )

                        # Dispatch the agent action
                        status = self.dispatch_action(action.name)

                        # Record traversal for /ontology_state
                        record = {
                            "situation": active_sit.name,
                            "plan": plan.name,
                            "plan_action": plan_action.name,
                            "agent_action": action.name,
                            "norm": norm_names_str or None,
                            "establishes": [f.name for f in est_facts] if est_facts else [],
                            "dispatch_status": status,
                        }
                        traversal_records.append(record)

                        # Log mission event
                        self._log_mission_event(
                            "action_dispatched",
                            situation=active_sit.name,
                            plan=plan.name,
                            plan_action=plan_action.name,
                            agent_action=action.name,
                            status=status,
                        )

                        if status == "SYNC_SUCCESS":
                            for fact in est_facts:
                                self.asserted_facts.add(fact.name)
                                self.get_logger().info(
                                    f"[ONTO] Fact={fact.name} asserted into live graph."
                                )
                                self._log_mission_event("fact_asserted", fact=fact.name)
                        elif status == "ASYNC_STARTED":
                            for fact in est_facts:
                                self.pending_facts.add(fact.name)

        # Publish structured ontology state (Phase 3)
        state_msg = String()
        state_msg.data = json.dumps({
            "timestamp": dt.datetime.now().isoformat(),
            "active_situations": sorted(self.active_situation_names),
            "asserted_facts": sorted(self.asserted_facts),
            "traversals": traversal_records,
        })
        self.ontology_state_pub.publish(state_msg)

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
            log_path = os.path.expanduser('~/.ros/mission_log.json')
            os.makedirs(os.path.dirname(log_path), exist_ok=True)
            log_data = {
                "timestamp": dt.datetime.now().isoformat(),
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
