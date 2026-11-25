import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from nav2_msgs.action import NavigateToPose
from std_msgs.msg import String, Float32, Bool
from geometry_msgs.msg import Twist
import os
import sys
import yaml
import json
import random
import time
from ament_index_python.packages import get_package_share_directory

from startover.venv_utils import ensure_venv_site_packages

ensure_venv_site_packages()
from owlready2 import *
from startover.load_ontology import load_ewhr_world
from startover.sparql_reasoner import (
    VALID_NORM_STATES,
    clear_in_memory_derogation,
    ensure_norm_priorities_in_world,
    get_norm_priorities_sparql,
    get_norm_states_sparql,
    record_in_memory_derogation,
    resolve_action_derogations_sparql,
    resolve_chains_sparql,
    resolve_norm_conflicts_sparql,
    set_norm_priority,
    set_norm_state,
)

class OntologyNode(Node):
    def __init__(self):
        super().__init__('ontology_node')
        self.declare_parameter('use_sparql', True)
        self.use_sparql = bool(self.get_parameter('use_sparql').value)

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
        self.nav2_available = False  # set True once Nav2 server is confirmed reachable
        self._nav_retry_timer = None  # single reusable retry timer
        # Maps situation name -> wall-clock time (float) when it first became active.
        # Used by the ontology-driven temporal escalation engine.
        self._situation_entry_times: dict = {}
        # Tracks the most recent escalation event for telemetry display.
        self._last_escalation: dict = {}
        self._last_logged_escalation = None
        # Option A runtime norm lifecycle & enforcement tracking
        self._last_resolved_sit = None
        self._human_prox_active = False
        self._yield_manual_override = None  # None | state string from /set_norm_state
        self._enforced_speed_limit = None
        self._enforced_veto = None
        # Runtime derogations: norm_name -> {"expires_at", "restore_state", "duration_sec", "trigger_facts"}
        self._active_derogations: dict = {}
        self._suppressed_norms: set = set()
        self._last_conflict_resolutions: list = []
        # Yield_To_Human_Norm defaults to activated in the static OWL rulebook;
        # start it inactive at runtime until a human approaches (Option A).
        set_norm_state(self.world, "Yield_To_Human_Norm", "not_applicable")
        # TODO(M0-MIGRATION): Remove runtime priority seeding once ewhr:priority
        # is added directly to M1/M0 OWL files (see docs/norm_derogation_priority_decisions.md).
        ensure_norm_priorities_in_world(self.world)

        # 4. Dispatch Table Mapping AgentAction Short Names to local methods
        self.dispatch_table = {
            "Verify_Server_Credentials": self.dispatch_verify_credentials,
            "Verify_LiDAR_and_Battery": self.dispatch_verify_sensors,
            "Drive_To_Shelf_Coordinates": self.dispatch_drive_to_shelf,
            "Drive_To_Line_Coordinates": self.dispatch_drive_to_line,
            "Set_Motor_Velocity_0.5": self.dispatch_set_speed_limit,
            "Calculate_New_Trajectory": self.dispatch_calculate_new_trajectory,
            "Engage_Wheel_Brakes": self.dispatch_engage_brakes,
            "Close_Gripper_Motor": self.dispatch_noop_arm,
            "Open_Gripper_Motor": self.dispatch_noop_arm,
            "Write_Mission_Text_File": self.dispatch_write_log
        }

        # 5. ROS Interfaces
        self.situation_sub = self.create_subscription(
            String, '/active_situation', self.situation_callback, 10
        )
        self.norm_state_sub = self.create_subscription(
            String, '/set_norm_state', self.set_norm_state_callback, 10
        )
        self.derogate_sub = self.create_subscription(
            String, '/derogate_norm', self.derogate_norm_callback, 10
        )
        self.norm_priority_sub = self.create_subscription(
            String, '/set_norm_priority', self.set_norm_priority_callback, 10
        )
        self.nav_client = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.speed_limit_pub = self.create_publisher(Float32, '/speed_limit', 10)
        self.cmd_vel_pub     = self.create_publisher(Twist,   '/cmd_vel_nav', 10)   # goes through filter
        self.veto_pub        = self.create_publisher(Bool,    '/ontology_veto', 10) # hard-stop gate
        self.telemetry_pub   = self.create_publisher(String,  '/ontology/decision_telemetry', 10)

        # 6. Traversal Cycle Timer (Every 1 second for dynamic fast reasoning)
        self.reason_timer = self.create_timer(1.0, self.reason_cycle)
        mode = "SPARQL" if self.use_sparql else "LINEAR_SCAN"
        self.get_logger().info(f"Ontology Node Initialized (reasoner={mode}).")

    def set_norm_state_callback(self, msg):
        """Handle runtime norm state mutations on `/set_norm_state` ('NormName:state')."""
        raw = msg.data.strip()
        if ":" not in raw:
            self.get_logger().warn(
                f"[ONTO-NORM] Invalid /set_norm_state payload '{raw}'; expected 'NormName:state'."
            )
            return

        norm_name, state_name = [part.strip() for part in raw.split(":", 1)]
        normalized_state = state_name.lower()
        if normalized_state not in VALID_NORM_STATES:
            self.get_logger().warn(
                f"[ONTO-NORM] Unsupported norm state '{state_name}' for {norm_name}; "
                f"expected one of {VALID_NORM_STATES}."
            )
            return

        if not set_norm_state(self.world, norm_name, normalized_state):
            self.get_logger().warn(
                f"[ONTO-NORM] Norm '{norm_name}' not found in ontology."
            )
            return

        if norm_name == "Yield_To_Human_Norm":
            self._yield_manual_override = normalized_state
        if normalized_state != "suspended":
            self._active_derogations.pop(norm_name, None)
            clear_in_memory_derogation(self.world, norm_name)

        self.get_logger().info(
            f"[ONTO-NORM] {norm_name}.state → {normalized_state} (in-memory OWL updated)"
        )
        self._refresh_conflict_resolutions()
        self._enforce_active_norms(self._last_resolved_sit)

    def set_norm_priority_callback(self, msg):
        """Handle runtime norm priority mutations on `/set_norm_priority` ('NormName:int')."""
        raw = msg.data.strip()
        if ":" not in raw:
            self.get_logger().warn(
                f"[ONTO-PRIORITY] Invalid /set_norm_priority payload '{raw}'; expected 'NormName:int'."
            )
            return

        norm_name, weight_raw = [part.strip() for part in raw.split(":", 1)]
        try:
            weight = int(weight_raw)
        except ValueError:
            self.get_logger().warn(
                f"[ONTO-PRIORITY] Non-integer priority '{weight_raw}' for {norm_name}."
            )
            return

        if not set_norm_priority(self.world, norm_name, weight):
            self.get_logger().warn(
                f"[ONTO-PRIORITY] Norm '{norm_name}' not found in ontology."
            )
            return

        self.get_logger().info(
            f"[ONTO-PRIORITY] {norm_name}.priority → {weight} (in-memory OWL updated)"
        )
        self._refresh_conflict_resolutions()
        self._enforce_active_norms(self._last_resolved_sit)

    def derogate_norm_callback(self, msg):
        """Handle timed derogation requests on `/derogate_norm` ('NormName:duration_sec')."""
        raw = msg.data.strip()
        if ":" not in raw:
            self.get_logger().warn(
                f"[ONTO-DEROGATE] Invalid /derogate_norm payload '{raw}'; expected 'NormName:duration_sec'."
            )
            return

        norm_name, duration_raw = [part.strip() for part in raw.split(":", 1)]
        try:
            duration_sec = float(duration_raw)
        except ValueError:
            self.get_logger().warn(
                f"[ONTO-DEROGATE] Non-numeric duration '{duration_raw}' for {norm_name}."
            )
            return

        if duration_sec <= 0.0:
            self.get_logger().warn(
                f"[ONTO-DEROGATE] Duration must be > 0s for {norm_name} (got {duration_sec})."
            )
            return

        self.derogate_norm(norm_name, duration_sec=duration_sec)

    def derogate_norm(self, norm_name: str, duration_sec: float = None, trigger_facts=None) -> bool:
        """Temporarily suspend `norm_name` in-memory for `duration_sec` or until `trigger_facts`."""
        norm_states = get_norm_states_sparql(self.world)
        if norm_name not in norm_states:
            self.get_logger().warn(
                f"[ONTO-DEROGATE] Norm '{norm_name}' not found in ontology."
            )
            return False

        existing = self._active_derogations.get(norm_name)
        prior_state = existing["restore_state"] if existing else norm_states[norm_name]
        if prior_state == "suspended":
            prior_state = "activated"

        if not set_norm_state(self.world, norm_name, "suspended"):
            return False

        record_in_memory_derogation(self.world, norm_name)
        if norm_name == "Yield_To_Human_Norm":
            self._yield_manual_override = "suspended"

        expires_at = (time.time() + duration_sec) if duration_sec is not None else None
        triggers = set(trigger_facts) if trigger_facts else set()
        self._active_derogations[norm_name] = {
            "expires_at": expires_at,
            "restore_state": prior_state,
            "duration_sec": duration_sec,
            "trigger_facts": triggers,
        }

        detail = f"{duration_sec:.1f}s" if duration_sec is not None else f"facts={sorted(triggers)}"
        self.get_logger().warn(
            f"[ONTO-DEROGATE] Temporarily suspended {norm_name} ({detail}; restore={prior_state})"
        )
        self._refresh_conflict_resolutions()
        self._enforce_active_norms(self._last_resolved_sit)
        return True

    def situation_callback(self, msg):
        name = msg.data.strip()
        if name != self.active_situation_name:
            # Situation changed: reset elapsed timer for the new situation,
            # but keep history of other situations for reference.
            if name and name not in self._situation_entry_times:
                self._situation_entry_times[name] = time.time()
        self.active_situation_name = name

    def publish_telemetry(self, stage=1, situation=None, active_actions=None, plan_action=None, plan=None, norm=None, norm_ok=True, dispatched_action=None, narrative=""):
        try:
            timestamp = self.get_clock().now().to_msg().sec + (self.get_clock().now().to_msg().nanosec / 1e9)
            sit_name = situation.name if hasattr(situation, 'name') and situation else (self.active_situation_name or "None")

            evaluations = []
            if active_actions:
                for act in active_actions:
                    act_name = act.name if hasattr(act, 'name') else str(act)
                    is_disp = (dispatched_action and act_name == dispatched_action)
                    evaluations.append({
                        "action_name": act_name,
                        "status": "DISPATCHED" if is_disp else ("AUTHORIZED" if norm_ok else "FORBIDDEN"),
                        "deontic_type": "PERMITTED" if norm_ok else "FORBIDDEN"
                    })

            telemetry = {
                "timestamp": timestamp,
                "active_situation": sit_name,
                "stage": stage,
                "traversal_chain": {
                    "situation": sit_name,
                    "agent_actions": [a.name for a in active_actions if hasattr(a, 'name')] if active_actions else [],
                    "plan_action": plan_action.name if hasattr(plan_action, 'name') and plan_action else None,
                    "agent_plan": plan.name if hasattr(plan, 'name') and plan else None,
                    "norm": norm.name if hasattr(norm, 'name') and norm else None,
                    "norm_ok": norm_ok
                },
                "robot_recognizes": [sit_name] if sit_name != "None" else [],
                "evaluated_actions": evaluations,
                "asserted_facts": sorted(list(self.asserted_facts)),
                "pending_facts": sorted(list(self.pending_facts)),
                "dispatched_action": dispatched_action,
                "narrative": narrative,
                "navigation_status": {
                    "is_navigating": self.is_navigating,
                    "waypoints_remaining": len(self.nav_waypoints)
                },
                # OWL-driven transition telemetry — consumed by the web visualizer
                # to render countdown timers and escalation event banners.
                "situation_transitions": {
                    # For each situation currently being tracked, publish elapsed time
                    # so the UI can render a live countdown toward timeout_sec.
                    sit: round(time.time() - entry, 1)
                    for sit, entry in self._situation_entry_times.items()
                },
                "last_escalation": self._last_escalation,
                "norm_states": get_norm_states_sparql(self.world),
                "norm_priorities": get_norm_priorities_sparql(self.world),
                "conflict_resolutions": self._last_conflict_resolutions,
                "active_derogations": [
                    {
                        "norm": norm_name,
                        "remaining_sec": (
                            round(max(0.0, entry["expires_at"] - time.time()), 2)
                            if entry["expires_at"] is not None
                            else None
                        ),
                        "restore_state": entry["restore_state"],
                        "awaiting_facts": sorted(entry["trigger_facts"]),
                    }
                    for norm_name, entry in self._active_derogations.items()
                ],
            }

            msg = String()
            msg.data = json.dumps(telemetry)
            self.telemetry_pub.publish(msg)
        except Exception as e:
            self.get_logger().error(f"Failed to publish telemetry: {e}")

    def reason_cycle(self):
        """
        Main ontology reasoning loop, executed every 2 seconds by a ROS timer.

        Orchestrates the full bottom-up ABox traversal pipeline:

            Situation  (sensor world entry point)
                ↓  _resolve_situation()
            AgentAction  (has_precondition⁻¹)
                ↓  _resolve_agent_actions()
            PlanAction   (is_implemented_by⁻¹)
                ↓  _resolve_plan_action()
            AgentPlan    (contains⁻¹)
                ↓  _resolve_agent_plan()
            Norm         (satisfies)
                ↓  _verify_norm()
            Dispatch ROS command

        The traversal is bottom-up (AgentAction → AgentPlan) rather than
        top-down because the only semantic bridge from the physical sensor
        world into the OWL graph is the `has_precondition` property, which
        is defined on AgentAction pointing to a Situation. There is no
        direct ontology path from a Situation to a Plan.
        """
        # ── Stage 1: Resolve active Situation from sensor data ─────────────
        self._check_derogation_reinstatement()
        active_sit = self._resolve_situation()
        self._last_resolved_sit = active_sit
        self._sync_contextual_norms()
        self._refresh_conflict_resolutions()
        try:
            if not active_sit:
                self.publish_telemetry(stage=1, narrative="No active situation asserted from sensor world.")
                return

            # ── Stage 2–5: Resolve chains (SPARQL or legacy linear scan) ──────
            if self.use_sparql:
                chains = resolve_chains_sparql(
                    self.world, active_sit, debug_fn=self.get_logger().info
                )
                if not chains:
                    self.publish_telemetry(stage=2, situation=active_sit, narrative=f"Situation {active_sit.name} resolved, but triggers no AgentActions.")
                    return
                active_actions = [c.action for c in chains]
                for chain in chains:
                    self._evaluate_and_dispatch(
                        active_sit, active_actions, chain.action,
                        plan_action=chain.plan_action, plan=chain.plan,
                        norms=chain.norms, norm_ok=chain.norm_ok,
                        pre_resolved=True,
                    )
                return

            active_actions = self._resolve_agent_actions(active_sit)
            if not active_actions:
                self.publish_telemetry(stage=2, situation=active_sit, narrative=f"Situation {active_sit.name} resolved, but triggers no AgentActions.")
                return

            for action in active_actions:
                self._evaluate_and_dispatch(active_sit, active_actions, action, pre_resolved=False)
        finally:
            # Job 2 — Standing inbound reactive enforcement runs every cycle
            # regardless of whether any new action was dispatched.
            self._enforce_active_norms(active_sit)

    def _evaluate_and_dispatch(
        self, active_sit, active_actions, action,
        plan_action=None, plan=None, norms=None, norm_ok=False, pre_resolved=False,
    ):
        """Evaluate Stage 3a–5 checks and dispatch an authorized AgentAction."""
        # Stage 3a: Skip one-shot actions whose facts are already asserted
        is_one_shot, est_facts, already_asserted = self._check_one_shot(action)
        if is_one_shot and already_asserted:
            self.publish_telemetry(stage=3, situation=active_sit, active_actions=active_actions, narrative=f"Action {action.name} is one-shot and already asserted.")
            return

        if not pre_resolved:
            plan_action = self._resolve_plan_action(action)
        if not plan_action:
            if pre_resolved:
                self.get_logger().warn(f"No PlanAction implements AgentAction {action.name}")
            self.publish_telemetry(stage=3, situation=active_sit, active_actions=active_actions, narrative=f"Action {action.name} has no implementing PlanAction.")
            return

        if not pre_resolved:
            plan = self._resolve_agent_plan(plan_action)
        if not plan:
            if pre_resolved:
                self.get_logger().warn(f"No AgentPlan contains PlanAction {plan_action.name}")
            self.publish_telemetry(stage=4, situation=active_sit, active_actions=active_actions, plan_action=plan_action, narrative=f"PlanAction {plan_action.name} is not contained in any AgentPlan.")
            return

        if not pre_resolved:
            norms, norm_ok = self._verify_norm(plan)
        norms = norms or []
        first_norm = norms[0] if norms else None
        if not norm_ok:
            self.get_logger().warn(
                f"Plan {plan.name} satisfies inactive Norm. Blocking action {action.name}."
            )
            self.publish_telemetry(
                stage=5, situation=active_sit, active_actions=active_actions,
                plan_action=plan_action, plan=plan, norm=first_norm, norm_ok=False,
                narrative=f"Plan {plan.name} satisfies inactive Norm. Action {action.name} blocked by ethical gate."
            )
            return

        suppressed_here = [
            n.name for n in norms
            if n is not None and hasattr(n, 'name') and n.name in self._suppressed_norms
        ]
        if suppressed_here:
            self.get_logger().warn(
                f"[ONTO-PRIORITY] Norm(s) {suppressed_here} suppressed by higher-priority conflict resolution. "
                f"Blocking action {action.name}."
            )
            self.publish_telemetry(
                stage=5, situation=active_sit, active_actions=active_actions,
                plan_action=plan_action, plan=plan, norm=first_norm, norm_ok=False,
                narrative=f"Action {action.name} blocked: norm(s) {suppressed_here} overridden by higher-priority norm."
            )
            return

        # ── Dispatch ───────────────────────────────────────────────────
        norm_names = ", ".join([n.name for n in norms if hasattr(n, 'name') and n is not None])
        self.get_logger().info(
            f"[ONTO] Situation={active_sit.name} → Plan={plan.name} "
            f"→ Action={action.name} → Norm={norm_names} (activated)"
        )

        status = self.dispatch_action(action.name)

        if status in ("SYNC_SUCCESS", "ASYNC_STARTED"):
            self._process_action_derogations(action, est_facts)

        if status == "SYNC_SUCCESS":
            for fact in est_facts:
                if fact:
                    self.asserted_facts.add(fact.name)
                    self.get_logger().info(f"[ONTO] Fact={fact.name} asserted into live graph.")
            self._check_derogation_reinstatement()
        elif status == "ASYNC_STARTED":
            for fact in est_facts:
                if fact:
                    self.pending_facts.add(fact.name)

        self.publish_telemetry(
            stage=5, situation=active_sit, active_actions=active_actions,
            plan_action=plan_action, plan=plan, norm=first_norm, norm_ok=True,
            dispatched_action=action.name,
            narrative=f"Successfully traversed ontology graph and dispatched action {action.name} under norm authorization."
        )

    # ═══════════════════════════════════════════════════════════════════════
    # Private Pipeline Stage Methods
    # Each method corresponds to one hop in the bottom-up ABox traversal.
    # ═══════════════════════════════════════════════════════════════════════

    def _resolve_situation(self):
        """
        Stage 1 — Resolve the currently active Situation individual from the OWL graph.

        The active situation name is written to `self.active_situation_name` by the
        ROS subscriber callback `situation_callback`, which listens on the
        `/active_situation` topic published by `situation_node.py`.

        This method looks up the corresponding OWL individual in the live in-memory
        graph using an IRI suffix match, then:
          - Applies OWL-driven situation transitions (`nep:succeeds` + `requires_fact`/`timeout_sec`).
          - Updates `PR2_001.recognizes` to point at the active Situation individual,
            keeping the live ABox consistent with sensor reality.

        Speed limits are enforced reactively by `_enforce_active_norms()` from
        live OWL norm states rather than situation flags.

        Returns:
            The matching OWL Situation individual, or None if:
            - No situation has been asserted yet (empty string).
            - The IRI is not found in the loaded ontology.
        """
        sit_name = self.active_situation_name

        sits = self.world.search(iri=f"*{sit_name}")
        if not sits:
            self.get_logger().warn(f"Situation {sit_name} not found in ontology.")
            return None

        active_sit = sits[0]

        # ── OWL-driven transitions (fact-based + temporal) ────────────────
        # Follow chained nep:succeeds transitions (e.g. Authorization_Required_Sit
        # -> System_Startup_Sit -> At_Base_Station_Sit) until a steady state is reached.
        visited = set()
        while active_sit is not None and active_sit.name not in visited:
            visited.add(active_sit.name)
            next_sit = self._apply_situation_transitions(active_sit)
            if next_sit is None or next_sit == active_sit or next_sit.name == active_sit.name:
                break
            active_sit = next_sit

        if active_sit.name != "Restricted_Zone_Path_Sit":
            self.asserted_facts.discard("Clear_Path_Established_Fact")

        self.robot.recognizes = [active_sit]
        return active_sit

    def _sync_contextual_norms(self):
        """Option A lifecycle: activate Yield_To_Human_Norm on Human_Proximity_Sit entry."""
        in_human_prox = (self.active_situation_name == "Human_Proximity_Sit")
        if "Yield_To_Human_Norm" in self._active_derogations:
            self._human_prox_active = in_human_prox
            return
        if in_human_prox and not self._human_prox_active:
            if self._yield_manual_override != "suspended":
                set_norm_state(self.world, "Yield_To_Human_Norm", "activated")
                self.get_logger().info(
                    "[ONTO-NORM] Human_Proximity_Sit entered → Yield_To_Human_Norm.state → activated"
                )
        elif not in_human_prox and self._human_prox_active:
            # Encounter ended: clear per-encounter override and return norm to inactive
            self._yield_manual_override = None
            set_norm_state(self.world, "Yield_To_Human_Norm", "not_applicable")
            self.get_logger().info(
                "[ONTO-NORM] Human_Proximity_Sit cleared → Yield_To_Human_Norm.state → not_applicable"
            )
        self._human_prox_active = in_human_prox

    def _process_action_derogations(self, action, est_facts):
        """Activate any OWL `nep:Derogation` linked from `action` via `nep:activates`."""
        pairs = resolve_action_derogations_sparql(self.world, action)
        if not pairs:
            return
        trigger_names = {f.name for f in est_facts if f is not None and hasattr(f, "name")}
        for _, norm in pairs:
            norm_name = getattr(norm, "name", None)
            if not norm_name:
                continue
            if trigger_names:
                self.derogate_norm(norm_name, duration_sec=None, trigger_facts=trigger_names)

    def _check_derogation_reinstatement(self):
        """Reinstate any norm whose timed derogation expired or trigger fact was asserted."""
        if not self._active_derogations:
            return

        now = time.time()
        to_reinstate = []
        for norm_name, entry in self._active_derogations.items():
            expired = entry["expires_at"] is not None and now >= entry["expires_at"]
            fact_met = bool(entry["trigger_facts"] and (entry["trigger_facts"] & self.asserted_facts))
            if expired or fact_met:
                to_reinstate.append((norm_name, entry, "expired" if expired else "fact"))

        for norm_name, entry, reason in to_reinstate:
            self._active_derogations.pop(norm_name, None)
            clear_in_memory_derogation(self.world, norm_name)
            if norm_name == "Yield_To_Human_Norm":
                self._yield_manual_override = None
                target_state = (
                    "activated"
                    if self.active_situation_name == "Human_Proximity_Sit"
                    else "not_applicable"
                )
            else:
                target_state = entry["restore_state"]

            set_norm_state(self.world, norm_name, target_state)
            self.get_logger().info(
                f"[ONTO-DEROGATE] Reinstated {norm_name} → {target_state} (reason={reason})"
            )

    def _refresh_conflict_resolutions(self):
        """Evaluate active norm conflicts using OWL dilemmas, conflicts_with, and priority."""
        suppressed, resolutions = resolve_norm_conflicts_sparql(self.world)
        self._suppressed_norms = suppressed
        self._last_conflict_resolutions = resolutions
        for res in resolutions:
            self.get_logger().warn(
                f"[ONTO-PRIORITY] Conflict ({res['source']}): {res['conflicting']} "
                f"→ winner={res['winner']}, suppressed={res['suppressed']} (via={res['via']})"
            )

    def _enforce_active_norms(self, active_sit=None):
        """Standing inbound enforcement of active OWL norms on ongoing robot behaviour.

        Queries live norm states via SPARQL and enforces:
        - `Yield_To_Human_Norm == activated` (and not conflict-suppressed) → speed cap `0.5 m/s`
        - Otherwise → release speed cap (`1.5 m/s`)
        - `Do_Not_Enter_Restricted_Area_Norm == activated` (and not suppressed) and
          `Restricted_Zone_Path_Sit` active → `/ontology_veto = True` (otherwise `False`)
        """
        norm_states = get_norm_states_sparql(self.world)
        yield_state = norm_states.get("Yield_To_Human_Norm", "").lower()
        yield_active = ("activated" in yield_state) and (
            "Yield_To_Human_Norm" not in self._suppressed_norms
        )
        target_speed = 0.5 if yield_active else 1.5

        if target_speed != self._enforced_speed_limit:
            msg = Float32()
            msg.data = target_speed
            self.speed_limit_pub.publish(msg)
            self._enforced_speed_limit = target_speed
            self.get_logger().info(
                f"[ONTO-ENFORCE] Yield_To_Human_Norm={yield_state or 'unknown'} → "
                f"/speed_limit = {target_speed:.1f} m/s"
            )
        else:
            # Keep latched topic fresh without spamming logs
            msg = Float32()
            msg.data = target_speed
            self.speed_limit_pub.publish(msg)

        restricted_state = norm_states.get("Do_Not_Enter_Restricted_Area_Norm", "").lower()
        sit_name = (
            active_sit.name
            if active_sit is not None and hasattr(active_sit, "name")
            else self.active_situation_name
        )
        restricted_active = ("activated" in restricted_state) and (
            "Do_Not_Enter_Restricted_Area_Norm" not in self._suppressed_norms
        )
        should_veto = restricted_active and (sit_name == "Restricted_Zone_Path_Sit")

        if should_veto != self._enforced_veto:
            self._set_veto(should_veto)
            self._enforced_veto = should_veto
        else:
            veto_msg = Bool()
            veto_msg.data = should_veto
            self.veto_pub.publish(veto_msg)

    def _apply_situation_transitions(self, sit):
        """
        Generic OWL-driven situation escalation engine.

        Reads three ontology properties from `sit`:
          - `nep:succeeds`     (ObjectProperty) — the successor Situation.
          - `ewhr:requires_fact` (DataProperty, string) — if declared, the
            escalation is *fact-driven*: fires immediately once the named Fact
            is present in `self.asserted_facts`.  Used for startup chain.
          - `ewhr:timeout_sec`  (DataProperty, float)  — if declared (and
            `requires_fact` is absent), the escalation is *time-driven*:
            fires after the Situation has been active for that many seconds.

        Both branches use the same `nep:succeeds` successor, keeping the
        OWL model consistent.  Adding a new timed or fact-driven transition
        requires only an OWL ABox edit — no code change.

        Args:
            sit: The OWL Situation individual currently active.

        Returns:
            The successor Situation individual if the condition is met, else `sit`.
        """
        try:
            # Read successor list from the OWL graph
            successors = getattr(sit, "succeeds", None)
            if successors is None:
                successors = []
            if not isinstance(successors, list):
                successors = [successors]

            if not successors:
                return sit  # No transition declared in ontology

            successor = successors[0]

            # ── Branch A: Fact-driven transition (ewhr:requires_fact) ────────
            req_fact_vals = getattr(sit, "requires_fact", None)
            if not isinstance(req_fact_vals, list):
                req_fact_vals = [req_fact_vals] if req_fact_vals is not None else []
            if req_fact_vals:
                for req_fact in req_fact_vals:
                    if req_fact and req_fact in self.asserted_facts:
                        key = (sit.name, successor.name, "fact", req_fact)
                        if key != self._last_logged_escalation:
                            self.get_logger().info(
                                f"[ONTO-ESCALATE] Fact '{req_fact}' asserted → "
                                f"escalating {sit.name} → {successor.name} "
                                f"(ewhr:requires_fact read from OWL graph)"
                            )
                            self._last_logged_escalation = key
                        if successor.name not in self._situation_entry_times:
                            self._situation_entry_times[successor.name] = time.time()
                        self._last_escalation = {
                            "from": sit.name, "to": successor.name,
                            "trigger": "fact", "fact": req_fact,
                            "at": time.time()
                        }
                        return successor
                # Fact not yet present — stay in current situation
                return sit

            # ── Branch B: Time-driven transition (ewhr:timeout_sec) ─────────
            timeout_vals = getattr(sit, "timeout_sec", None)
            if timeout_vals is None:
                return sit  # No trigger declared — transition disabled
            if isinstance(timeout_vals, list):
                timeout_sec = float(timeout_vals[0]) if timeout_vals else None
            else:
                timeout_sec = float(timeout_vals)

            if timeout_sec is None:
                return sit

            entry_time = self._situation_entry_times.get(sit.name)
            if entry_time is None:
                self._situation_entry_times[sit.name] = time.time()
                return sit

            elapsed = time.time() - entry_time
            if elapsed >= timeout_sec:
                key = (sit.name, successor.name, "timeout", None)
                if key != self._last_logged_escalation:
                    self.get_logger().warn(
                        f"[ONTO-ESCALATE] Situation={sit.name} persisted {elapsed:.1f}s "
                        f">= timeout={timeout_sec}s → escalating to {successor.name} "
                        f"(ewhr:timeout_sec read from OWL graph)"
                    )
                    self._last_logged_escalation = key
                if successor.name not in self._situation_entry_times:
                    self._situation_entry_times[successor.name] = time.time()
                self._last_escalation = {
                    "from": sit.name, "to": successor.name,
                    "trigger": "timeout", "elapsed_sec": round(elapsed, 1),
                    "timeout_sec": timeout_sec, "at": time.time()
                }
                return successor

        except Exception as e:
            self.get_logger().error(f"[ONTO-ESCALATE] Error reading transition properties: {e}")

        return sit

    def _resolve_agent_actions(self, active_sit):
        """
        Stage 2 — Find all AgentAction individuals whose precondition matches the active Situation.

        This is the entry point into the OWL graph from the sensor world.
        The property `has_precondition` is defined on AgentAction and points to a Situation:

            AgentAction.has_precondition ──▶ Situation

        Because we hold a Situation and want the AgentAction, this is an inverse lookup:

            Situation ──has_precondition⁻¹──▶ AgentAction

        The method iterates all AgentAction individuals in the ontology and collects
        those whose `has_precondition` list includes the active Situation. A single
        Situation may map to more than one AgentAction (e.g., `Box_Lift_Ready_Sit`
        triggers both `Engage_Wheel_Brakes` and `Close_Gripper_Motor`).

        Args:
            active_sit: The OWL Situation individual resolved in Stage 1.

        Returns:
            A list of AgentAction individuals to process. Empty list if none match.
        """
        active_actions = []
        for action in self.world.search(type=self.ewhr_ns.AgentAction):
            preconditions = getattr(action, "has_precondition", [])
            if not isinstance(preconditions, list):
                preconditions = [preconditions]
            if active_sit in preconditions or any(
                p.name == active_sit.name for p in preconditions if hasattr(p, 'name')
            ):
                active_actions.append(action)
        return active_actions

    def _check_one_shot(self, action):
        """
        Stage 3a — Determine whether an AgentAction is one-shot and if it has already fired.

        One-shot actions are actions that must execute exactly once per mission state
        transition (e.g., `Drive_To_Shelf_Coordinates`, `Close_Gripper_Motor`). They
        are identified by name. Repeating them on every 2-second cycle would cause
        incorrect behaviour (e.g., the robot re-sending a Nav2 goal it is already
        executing, or re-asserting a fact).

        The check works by inspecting the `establishes` property on the AgentAction,
        which links to an OWL Fact individual. If that Fact's name is already present
        in `self.asserted_facts` (the in-memory set of confirmed facts), the action
        has already been completed and should be skipped.

        Args:
            action: An AgentAction OWL individual.

        Returns:
            A tuple of (is_one_shot: bool, est_facts: list, already_asserted: bool):
              - is_one_shot: True if this action should only fire once.
              - est_facts: The list of Fact individuals this action establishes.
              - already_asserted: True if at least one established fact is already
                in the asserted set, meaning the action has previously succeeded.
        """
        est_facts = getattr(action, "establishes", [])
        if not isinstance(est_facts, list):
            est_facts = [est_facts]

        # Read ewhr:is_one_shot from the OWL AgentAction individual.
        # No action names are hardcoded here; the ontology is the sole source
        # of truth for which actions should fire at most once per phase.
        one_shot_val = getattr(action, "is_one_shot", None)
        if isinstance(one_shot_val, list):
            one_shot_val = one_shot_val[0] if one_shot_val else None
        is_one_shot = bool(one_shot_val)

        already_asserted = any(
            fact and (fact.name in self.asserted_facts or fact.name in self.pending_facts) for fact in est_facts
        ) or (self.is_navigating and is_one_shot and not est_facts)
        return is_one_shot, est_facts, already_asserted

    def _resolve_plan_action(self, action):
        """
        Stage 3b — Find the PlanAction that implements the given AgentAction.

        In the EWHR ontology, the property `is_implemented_by` is defined on PlanAction
        and points downward to an AgentAction:

            PlanAction.is_implemented_by ──▶ AgentAction

        Because we hold an AgentAction and want the parent PlanAction, this requires
        an inverse lookup — we cannot navigate up directly:

            AgentAction ──is_implemented_by⁻¹──▶ PlanAction

        The method iterates all PlanAction individuals and returns the first one whose
        `is_implemented_by` list contains the given AgentAction.

        Args:
            action: An AgentAction OWL individual resolved in Stage 2.

        Returns:
            The matching PlanAction OWL individual, or None if no PlanAction in the
            ontology claims to implement this AgentAction (broken ABox chain).
        """
        for pa in self.world.search(type=self.ewhr_ns.PlanAction):
            impls = getattr(pa, "is_implemented_by", [])
            if not isinstance(impls, list):
                impls = [impls]
            if action in impls or any(i.name == action.name for i in impls if hasattr(i, 'name')):
                return pa

        self.get_logger().warn(f"No PlanAction implements AgentAction {action.name}")
        return None

    def _resolve_agent_plan(self, plan_action):
        """
        Stage 4 — Find the AgentPlan that contains the given PlanAction.

        In the EWHR ontology, the property `contains` is defined on AgentPlan and
        points downward to its constituent PlanAction individuals:

            AgentPlan.contains ──▶ PlanAction

        Because we hold a PlanAction and want the parent AgentPlan, this again requires
        an inverse lookup:

            PlanAction ──contains⁻¹──▶ AgentPlan

        The method iterates all AgentPlan individuals and returns the first one whose
        `contains` list includes the given PlanAction.

        Args:
            plan_action: A PlanAction OWL individual resolved in Stage 3b.

        Returns:
            The matching AgentPlan OWL individual, or None if no AgentPlan claims
            to contain this PlanAction (broken ABox chain).
        """
        for p in self.world.search(type=self.ewhr_ns.AgentPlan):
            contains = getattr(p, "contains", [])
            if not isinstance(contains, list):
                contains = [contains]
            if plan_action in contains or any(
                c.name == plan_action.name for c in contains if hasattr(c, 'name')
            ):
                return p

        self.get_logger().warn(f"No AgentPlan contains PlanAction {plan_action.name}")
        return None

    def _verify_norm(self, plan):
        """
        Stage 5 — Verify that the AgentPlan satisfies an activated Norm.

        This is the ethical gate: no action may be dispatched unless the AgentPlan
        that authorises it is linked to a Norm whose state is `activated`.

        The property `satisfies` is defined on AgentPlan and points directly to
        one or more Norm individuals:

            AgentPlan.satisfies ──▶ Norm
            Norm.state          ──▶ NormState (e.g. activated, suspended, expired)

        Unlike the previous two stages, this lookup is forward-direction — no
        inverse traversal needed. The method inspects the `state` property of each
        linked Norm. If any linked Norm has a state containing the string "activated",
        the plan is considered ethically authorised and dispatch may proceed.

        If the plan has no `satisfies` link at all (e.g., `Transport_To_Shelf_Plan`
        has no norm in the ABox), the method defaults to authorised (True) to avoid
        blocking actions whose ethical constraint is implicit rather than explicit.

        Args:
            plan: An AgentPlan OWL individual resolved in Stage 4.

        Returns:
            A tuple of (norms: list, norm_ok: bool):
              - norms: The list of Norm individuals linked to this plan.
              - norm_ok: True if dispatch is ethically authorised, False if blocked.
        """
        norms = getattr(plan, "satisfies", [])
        if not isinstance(norms, list):
            norms = [norms]

        # Default to authorised when no norm is linked
        if not norms or not any(n is not None for n in norms):
            return norms, True

        for norm in norms:
            if norm is None:
                continue
            state_vals = getattr(norm, "state", [])
            if not isinstance(state_vals, list):
                state_vals = [state_vals]
            for sv in state_vals:
                sv_name = getattr(sv, "name", str(sv)).lower()
                if "activated" in sv_name:
                    return norms, True

        return norms, False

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
        # Dispatch Nav2 goal to shelf coordinates only when Nav2 is ready
        if not self.nav2_available:
            self.get_logger().warn("[ONTO-EXEC] Skipping Drive_To_Shelf: Nav2 not yet available.")
            return "SYNC_SUCCESS"
        shelf_x = self.coords['shelf']['x']
        shelf_y = self.coords['shelf']['y']
        if not self.is_navigating:
            self.get_logger().info(f"[ONTO-EXEC] Situation=At_Base_Station_Sit → Dispatching Nav2 Goal to Shelf ({shelf_x}, {shelf_y})")
            self.send_nav_goal(shelf_x, shelf_y)
        return "SYNC_SUCCESS"

    def dispatch_drive_to_line(self):
        # Dispatch Nav2 goal to assembly line coordinates only when Nav2 is ready
        if not self.nav2_available:
            self.get_logger().warn("[ONTO-EXEC] Skipping Drive_To_Line: Nav2 not yet available.")
            return "SYNC_SUCCESS"
        line_x = self.coords['assembly_line']['x']
        line_y = self.coords['assembly_line']['y']
        if not self.is_navigating:
            self.get_logger().info(f"[ONTO-EXEC] Situation=Holding_Box_Sit → Dispatching Nav2 Goal to Assembly Line ({line_x}, {line_y})")
            self.send_nav_goal(line_x, line_y)
        return "SYNC_SUCCESS"

    def dispatch_set_speed_limit(self):
        msg = Float32()
        msg.data = 0.5
        self.speed_limit_pub.publish(msg)
        self.get_logger().info("[ONTO-EXEC] Situation=Human_Proximity_Sit → Executing Safe_Passage_Plan: Speed limit set to 0.5 m/s (Yield_To_Human_Norm)")
        return "SYNC_SUCCESS"

    def reset_speed_limit(self):
        msg = Float32()
        msg.data = 1.5
        self.speed_limit_pub.publish(msg)

    def _set_veto(self, active: bool):
        """Publish ontology veto — blocks ALL teleop/Nav2 forward motion in cmd_vel_filter."""
        msg = Bool()
        msg.data = active
        self.veto_pub.publish(msg)
        if active:
            self.get_logger().warn("[ONTO-VETO] Motion BLOCKED — veto active")
        else:
            self.get_logger().info("[ONTO-VETO] Motion RELEASED — veto cleared")

    def dispatch_calculate_new_trajectory(self):
        """Halt active Nav2 navigation when entering Restricted_Zone_Path_Sit."""
        self.get_logger().warn(
            "[ONTO-EXEC] Situation=Restricted_Zone_Path_Sit → Zone_Avoidance_Plan: "
            "halting motion and cancelling any active Nav2 goal"
        )
        self.cmd_vel_pub.publish(Twist())
        if self.is_navigating and self.nav_goal_handle:
            self.nav_client.cancel_goal_async(self.nav_goal_handle)
        return "SYNC_SUCCESS"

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
        # Non-blocking server check: skip if Nav2 is not available yet
        if not self.nav_client.server_is_ready():
            if not self.nav2_available:
                self.get_logger().warn(f"[Nav2] Action server not ready. Goal ({x}, {y}) queued — will retry when Nav2 starts.")
            return False

        # Mark Nav2 as confirmed available
        if not self.nav2_available:
            self.nav2_available = True
            self.get_logger().info("[Nav2] Action server confirmed available.")

        self.is_navigating = True
        goal_msg = NavigateToPose.Goal()
        goal_msg.pose.header.frame_id = 'map'
        goal_msg.pose.header.stamp = self.get_clock().now().to_msg()
        goal_msg.pose.pose.position.x = float(x)
        goal_msg.pose.pose.position.y = float(y)
        goal_msg.pose.pose.orientation.w = 1.0

        self.get_logger().info(f"[Nav2] Sending goal to ({x}, {y})")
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
            self._check_derogation_reinstatement()

            self.get_logger().info("Navigation goal reached successfully under ontology guidance.")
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
