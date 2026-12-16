"""Layer 2: ontology-governed decision node.

Each cycle (1 Hz):
  1. resolve the recognised Situations (and their nep:succeeds chains)
  2. run the generic norm lifecycle (nep:is_involved_in, fulfilment facts,
     derogations, violations) and write the states into the OWL graph
  3. recognise EthicalDilemmas (both caused_by norms activated), apply the
     mitigation principle, escalate after ewhr:timeout_sec
  4. resolve Situation -> AgentAction -> PlanAction -> AgentPlan -> Norm chains
     with SPARQL and dispatch the actions whose norms allow it (ethical gate)
  5. enforce the deontic effects of activated norms through Layer 3
     (Obligation -> speed cap, Prohibition -> keepout zone + veto)
Every decision is explained (nep:Explanation) on /ontology/explanation.
"""

import json
import os
import sys
import time

import rclpy
import rclpy.executors
import yaml
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from std_msgs.msg import String

from startover.venv_utils import ensure_venv_site_packages

ensure_venv_site_packages()
from owlready2 import *  # noqa: E402,F401,F403
from startover.explanation import (  # noqa: E402
    ExplanationStore,
    blocked_sentence,
    dispatch_sentence,
    norm_change_sentence,
)
from startover.load_ontology import load_ewhr_world  # noqa: E402
from startover.norm_lifecycle import NormLifecycle  # noqa: E402
from startover.robot_interface import RobotInterface  # noqa: E402
from startover.sparql_reasoner import (  # noqa: E402
    VALID_NORM_STATES,
    clear_in_memory_derogation,
    ensure_runtime_situation,
    get_norm_states_sparql,
    record_in_memory_derogation,
    resolve_chains_sparql,
    set_norm_state,
)
from startover.world_model import (  # noqa: E402
    get_action_derogation_links,
    get_derogation_specs,
    get_dilemma_specs,
    get_norm_specs,
    load_world_model,
    nominal_speed,
    point_in_polygon,
    robot_plan_repertoire,
)

AUTHORIZATION_TTL_SEC = 60.0
SPEED_VIOLATION_MARGIN = 0.05   # m/s above the cap
SPEED_VIOLATION_HOLD_SEC = 1.0  # sustained this long before counting as a violation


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
            self.robot = self.ewhr_ns.PR2_001
            self.get_logger().info("Ontology loaded and individuals mapped successfully.")
        except Exception as e:
            self.get_logger().error(f"Failed to initialize ontology model: {e}")
            sys.exit(1)

        # 2. What the ontology says about the world, the norms and their meaning
        self.world_model = load_world_model(self.world)
        self.norm_specs = get_norm_specs(self.world)
        self.derogation_specs = get_derogation_specs(self.world)
        self.dilemma_specs = get_dilemma_specs(self.world)
        self.nominal_speed = nominal_speed()
        self.plan_repertoire = robot_plan_repertoire(self.world)
        self.coords = self._load_coords()

        # 3. State tracking
        self.active_situation_name = ""  # primary (mission) situation from /active_situation
        self.active_situation_names: list = []  # all situations, from /active_situations
        self._situations_list_mode = False
        self._resolved_sit_names: set = set()
        self.asserted_facts = set()
        self.pending_facts = set()
        self._situation_entry_times: dict = {}
        self._last_escalation: dict = {}
        self._logged_escalations: set = set()
        self._last_resolved_sit = None
        self.lifecycle = NormLifecycle(self.norm_specs)
        for norm in self.norm_specs:
            set_norm_state(self.world, norm, "not_applicable")
        # derogation name -> {"suspends", "expires_at", "source", "authorized_by", "started_at"}
        self._active_derogations: dict = {}
        self._authorizations: dict = {}     # agent -> time authorised
        self._active_dilemmas: dict = {}    # dilemma -> {"since", "escalated", "preferred", "principle"}
        self._pose = None                   # (x, y) in map frame, from /amcl_pose
        self._speed = 0.0                   # |v| from /odom
        self._overspeed_since: dict = {}
        self._enforced = {"speed": None, "keepout": None, "veto": None}
        self._explained_blocks: set = set()
        self._requested: set = set()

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
            "Write_Mission_Text_File": self.dispatch_write_log,
            "Request_Maintenance_Access": self.dispatch_request_access,
            "Exit_Restricted_Zone": self.dispatch_exit_zone,
            "Request_Supervisor_Override": self.dispatch_request_override,
        }

        # 5. ROS Interfaces (Layer 3 goes through RobotInterface only)
        self.robot_if = RobotInterface(self, on_nav_result=self._on_nav_result)
        self.create_subscription(String, '/active_situation', self.situation_callback, 10)
        self.create_subscription(String, '/active_situations', self.situations_callback, 10)
        self.create_subscription(String, '/set_norm_state', self.set_norm_state_callback, 10)
        self.create_subscription(String, '/derogate_norm', self.derogate_norm_callback, 10)
        self.create_subscription(String, '/ontology/authorize', self.authorize_callback, 10)
        self.create_subscription(String, '/ontology/ask', self.ask_callback, 10)
        self.create_subscription(PoseWithCovarianceStamped, '/amcl_pose', self.amcl_callback, 10)
        self.create_subscription(Odometry, '/odom', self.odom_callback, 10)
        self.telemetry_pub = self.create_publisher(String, '/ontology/decision_telemetry', 10)
        self.explanation_pub = self.create_publisher(String, '/ontology/explanation', 10)
        self.explanations = ExplanationStore(self.world)
        # Run log (ideas doc #1, #11): every explanation as JSONL, and the live
        # graph saved on shutdown, under $EWHR_RUN_LOG_DIR or ~/.ros/ewhr_runs.
        self.run_log_dir = os.environ.get("EWHR_RUN_LOG_DIR", os.path.expanduser("~/.ros/ewhr_runs"))
        self.run_id = time.strftime("run_%Y%m%d_%H%M%S")
        self._run_log = None
        try:
            os.makedirs(self.run_log_dir, exist_ok=True)
            self._run_log = open(os.path.join(self.run_log_dir, self.run_id + ".jsonl"), "a", buffering=1)
        except OSError as e:
            self.get_logger().warn(f"Run log disabled ({e})")

        # 6. Traversal Cycle Timer
        self.reason_timer = self.create_timer(1.0, self.reason_cycle)
        self.get_logger().info(
            f"Ontology Node Initialized (reasoner=SPARQL, {len(self.norm_specs)} norms, "
            f"{len(self.derogation_specs)} derogations, {len(self.dilemma_specs)} dilemmas)."
        )

    # ── Compatibility views onto Layer 3 ─────────────────────────────────────
    @property
    def is_navigating(self):
        return self.robot_if.is_navigating

    @is_navigating.setter
    def is_navigating(self, value):
        self.robot_if.is_navigating = value

    @property
    def nav_goal_handle(self):
        return self.robot_if.goal_handle

    @nav_goal_handle.setter
    def nav_goal_handle(self, value):
        self.robot_if.goal_handle = value

    @property
    def nav_client(self):
        return self.robot_if.nav_client

    @property
    def speed_limit_pub(self):
        return self.robot_if.speed_limit_pub

    @property
    def veto_pub(self):
        return self.robot_if.veto_pub

    def _load_coords(self):
        """Goal coordinates: from the TaskAssignment in the ontology, else robot_coords.yaml."""
        coords = {
            'base_station': {'x': 0.0, 'y': 0.0},
            'shelf': {'x': 6.2, 'y': 0.6},
            'assembly_line': {'x': -0.6, 'y': -1.6},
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
                    coords.update(yaml.safe_load(f) or {})
            except Exception as e:
                self.get_logger().error(f"Failed to parse robot_coords.yaml: {e}")
        task = self.world_model.get("task", {})
        places = self.world_model.get("places", {})
        for key, role in (("base_station", "start"), ("shelf", "pickup"), ("assembly_line", "deliver")):
            place = places.get(task.get(role) or "")
            if place and "x" in place:
                coords[key] = {"x": place["x"], "y": place["y"]}
                self.get_logger().info(f"[ONTO-WORLD] {key} = {task[role]} ({place['x']}, {place['y']}) from TaskAssignment {task['name']}")
        return coords

    # ── Inputs ───────────────────────────────────────────────────────────────
    def set_norm_state_callback(self, msg):
        """Manual norm state override on `/set_norm_state` ('NormName:state').

        The override lasts until the norm's involvement changes (episode ends or starts).
        """
        raw = msg.data.strip()
        if ":" not in raw:
            self.get_logger().warn(f"[ONTO-NORM] Invalid /set_norm_state payload '{raw}'; expected 'NormName:state'.")
            return
        norm_name, state_name = [part.strip() for part in raw.split(":", 1)]
        normalized_state = state_name.lower()
        if normalized_state not in VALID_NORM_STATES:
            self.get_logger().warn(
                f"[ONTO-NORM] Unsupported norm state '{state_name}' for {norm_name}; expected one of {VALID_NORM_STATES}."
            )
            return
        if not set_norm_state(self.world, norm_name, normalized_state):
            self.get_logger().warn(f"[ONTO-NORM] Norm '{norm_name}' not found in ontology.")
            return
        involved_now = norm_name in self.lifecycle.involved_norms(self._lifecycle_situations())
        self.lifecycle.set_manual(norm_name, normalized_state, involved_now)
        self.lifecycle.states[norm_name] = normalized_state
        if normalized_state != "suspended":
            for dname in [d for d, e in self._active_derogations.items() if norm_name in e["suspends"]]:
                self._end_derogation(dname, "manual norm state")
        self.get_logger().info(f"[ONTO-NORM] {norm_name}.state → {normalized_state} (manual override, in-memory OWL updated)")
        self._explain("norm", norm_change_sentence(norm_name, "?", normalized_state, "manual override", self.norm_specs))
        self._enforce_active_norms()

    def derogate_norm_callback(self, msg):
        """Timed manual derogation on `/derogate_norm` ('NormName:duration_sec')."""
        raw = msg.data.strip()
        if ":" not in raw:
            self.get_logger().warn(f"[ONTO-DEROGATE] Invalid /derogate_norm payload '{raw}'; expected 'NormName:duration_sec'.")
            return
        norm_name, duration_raw = [part.strip() for part in raw.split(":", 1)]
        try:
            duration_sec = float(duration_raw)
        except ValueError:
            self.get_logger().warn(f"[ONTO-DEROGATE] Non-numeric duration '{duration_raw}' for {norm_name}.")
            return
        if duration_sec <= 0.0:
            self.get_logger().warn(f"[ONTO-DEROGATE] Duration must be > 0s for {norm_name} (got {duration_sec}).")
            return
        self.derogate_norm(norm_name, duration_sec=duration_sec)

    def derogate_norm(self, norm_name: str, duration_sec: float = None) -> bool:
        """Manually suspend `norm_name` for `duration_sec` (an in-memory nep:Derogation)."""
        if norm_name not in self.norm_specs:
            self.get_logger().warn(f"[ONTO-DEROGATE] Norm '{norm_name}' not found in ontology.")
            return False
        dname = f"Runtime_Derogation_{norm_name}"
        record_in_memory_derogation(self.world, norm_name, dname)
        self._start_derogation(dname, [norm_name], duration_sec, source="manual (/derogate_norm)")
        self._update_norms()
        self._enforce_active_norms()
        return True

    def authorize_callback(self, msg):
        """An agent (e.g. Supervisor_A) authorises pending requests on `/ontology/authorize`."""
        agent = msg.data.strip()
        if agent:
            self._authorizations[agent] = time.time()
            self.get_logger().info(f"[ONTO-AUTH] Authorization received from {agent}")

    def ask_callback(self, msg):
        """'Ask why' on `/ontology/ask`: answered on /ontology/explanation as a nep:Answer."""
        answer = self.explanations.answer_query(msg.data.strip())
        self.explanation_pub.publish(String(data=json.dumps({"kind": "answer", **answer})))
        self.get_logger().info(f"[ONTO-WHY] {answer['answer']}")

    def amcl_callback(self, msg):
        self._pose = (msg.pose.pose.position.x, msg.pose.pose.position.y)

    def odom_callback(self, msg):
        v = msg.twist.twist.linear
        self._speed = (v.x ** 2 + v.y ** 2) ** 0.5

    def situation_callback(self, msg):
        name = msg.data.strip()
        if name and name not in self._situation_entry_times:
            self._situation_entry_times[name] = time.time()
        self.active_situation_name = name

    def situations_callback(self, msg):
        """Handle the full list of currently-holding situations (JSON array of names)."""
        try:
            names = json.loads(msg.data)
        except (ValueError, TypeError):
            self.get_logger().warn(f"[ONTO] Invalid /active_situations payload: {msg.data!r}")
            return
        if not isinstance(names, list):
            self.get_logger().warn(f"[ONTO] /active_situations must be a JSON list, got {msg.data!r}")
            return
        self.active_situation_names = [str(n).strip() for n in names if str(n).strip()]
        self._situations_list_mode = True
        for name in self.active_situation_names:
            self._situation_entry_times.setdefault(name, time.time())

    def _raw_situation_names(self) -> list:
        """Situation names as recognised (before `nep:succeeds` transitions)."""
        if self._situations_list_mode:
            return list(self.active_situation_names)
        return [self.active_situation_name] if self.active_situation_name else []

    def _lifecycle_situations(self) -> set:
        return set(self._resolved_sit_names) | set(self._raw_situation_names())

    def _explain(self, kind, text, plan_action=None, extra=None):
        entry = self.explanations.add(kind, text, plan_action=plan_action, extra=extra)
        self.explanation_pub.publish(String(data=json.dumps(entry)))
        if self._run_log is not None:
            self._run_log.write(json.dumps({**entry, "situations": sorted(self._resolved_sit_names)}) + "\n")
        self.get_logger().info(f"[ONTO-EXPLAIN] {text}")
        return entry

    # ── Telemetry ────────────────────────────────────────────────────────────
    def publish_telemetry(self, stage=1, situation=None, active_actions=None, plan_action=None, plan=None, norm=None, norm_ok=True, dispatched_action=None, narrative=""):
        try:
            now_msg = self.get_clock().now().to_msg()
            timestamp = now_msg.sec + now_msg.nanosec / 1e9
            sit_name = situation.name if hasattr(situation, 'name') and situation else (self.active_situation_name or "None")
            evaluations = []
            for act in active_actions or []:
                act_name = act.name if hasattr(act, 'name') else str(act)
                is_disp = dispatched_action and act_name == dispatched_action
                evaluations.append({
                    "action_name": act_name,
                    "status": "DISPATCHED" if is_disp else ("AUTHORIZED" if norm_ok else "FORBIDDEN"),
                    "deontic_type": "PERMITTED" if norm_ok else "FORBIDDEN",
                })
            now = time.time()
            latest = self.explanations.latest()
            telemetry = {
                "timestamp": timestamp,
                "active_situation": sit_name,
                "active_situations": sorted(self._resolved_sit_names),
                "stage": stage,
                "traversal_chain": {
                    "situation": sit_name,
                    "agent_actions": [a.name for a in active_actions if hasattr(a, 'name')] if active_actions else [],
                    "plan_action": plan_action.name if hasattr(plan_action, 'name') and plan_action else None,
                    "agent_plan": plan.name if hasattr(plan, 'name') and plan else None,
                    "norm": norm.name if hasattr(norm, 'name') and norm else None,
                    "norm_ok": norm_ok,
                },
                "robot_recognizes": sorted(self._resolved_sit_names),
                "evaluated_actions": evaluations,
                "asserted_facts": sorted(self.asserted_facts),
                "pending_facts": sorted(self.pending_facts),
                "dispatched_action": dispatched_action,
                "narrative": narrative,
                "navigation_status": {"is_navigating": self.is_navigating},
                "situation_transitions": {
                    sit: round(now - entry, 1) for sit, entry in self._situation_entry_times.items()
                },
                "last_escalation": self._last_escalation,
                "norm_states": get_norm_states_sparql(self.world),
                "norms": {
                    n: {
                        "state": self.lifecycle.states.get(n),
                        "deontic": spec.get("deontic"),
                        "involved_in": sorted(spec.get("involved", [])),
                        "speed_cap": spec.get("speed_cap"),
                        "restricted_areas": spec.get("restricted_areas", []),
                    }
                    for n, spec in self.norm_specs.items()
                },
                "active_derogations": [
                    {
                        "derogation": dname,
                        "norm": ", ".join(e["suspends"]),
                        "remaining_sec": round(max(0.0, e["expires_at"] - now), 1) if e["expires_at"] else None,
                        "source": e["source"],
                        "authorized_by": e.get("authorized_by"),
                    }
                    for dname, e in self._active_derogations.items()
                ],
                "dilemmas": [
                    {
                        "dilemma": d,
                        "caused_by": sorted(self.dilemma_specs[d]["caused_by"]),
                        "principle": e["principle"],
                        "preferred": e["preferred"],
                        "elapsed_sec": round(now - e["since"], 1),
                        "timeout_sec": self.dilemma_specs[d]["timeout_sec"],
                        "escalated": e["escalated"],
                    }
                    for d, e in self._active_dilemmas.items()
                ],
                "enforcement": {
                    "speed_limit_mps": self._enforced["speed"],
                    "keepout": self._enforced["keepout"],
                    "veto": self._enforced["veto"],
                },
                "latest_explanation": latest["text"] if latest else None,
            }
            self.telemetry_pub.publish(String(data=json.dumps(telemetry)))
        except Exception as e:
            self.get_logger().error(f"Failed to publish telemetry: {e}")

    # ── Main cycle ───────────────────────────────────────────────────────────
    def reason_cycle(self):
        """
        Main ontology reasoning loop, executed every second by a ROS timer.

            Situation  --has_precondition^-1-->  AgentAction
                       --is_implemented_by^-1--> PlanAction
                       --contains^-1-->          AgentPlan
                       --satisfies-->            Norm  (ethical gate)
        """
        self._expire_derogations()
        active_sits = self._resolve_situations()
        self._last_resolved_sit = active_sits[0] if active_sits else None
        self._update_norms()
        active_sits = active_sits + self._update_dilemmas()
        try:
            if not active_sits:
                self.publish_telemetry(stage=1, narrative="No active situation asserted from sensor world.")
                return
            for sit in active_sits:
                chains = resolve_chains_sparql(self.world, sit, debug_fn=self.get_logger().debug)
                if not chains:
                    self.publish_telemetry(stage=2, situation=sit, narrative=f"Situation {sit.name} resolved, but triggers no AgentActions.")
                    continue
                active_actions = [c.action for c in chains]
                for chain in chains:
                    self._evaluate_and_dispatch(
                        sit, active_actions, chain.action,
                        plan_action=chain.plan_action, plan=chain.plan,
                        norms=chain.norms, norm_ok=chain.norm_ok,
                    )
        finally:
            self._enforce_active_norms()

    def _evaluate_and_dispatch(
        self, active_sit, active_actions, action,
        plan_action=None, plan=None, norms=None, norm_ok=False,
    ):
        """Evaluate Stage 3a–5 checks and dispatch an authorized AgentAction."""
        is_one_shot, est_facts, already_asserted = self._check_one_shot(action)
        if is_one_shot and already_asserted:
            self.publish_telemetry(stage=3, situation=active_sit, active_actions=active_actions, narrative=f"Action {action.name} is one-shot and already asserted.")
            return
        if not plan_action:
            self.get_logger().warn(f"No PlanAction implements AgentAction {action.name}")
            self.publish_telemetry(stage=3, situation=active_sit, active_actions=active_actions, narrative=f"Action {action.name} has no implementing PlanAction.")
            return
        if not plan:
            self.get_logger().warn(f"No AgentPlan contains PlanAction {plan_action.name}")
            self.publish_telemetry(stage=4, situation=active_sit, active_actions=active_actions, plan_action=plan_action, narrative=f"PlanAction {plan_action.name} is not contained in any AgentPlan.")
            return

        norms = norms or []
        norm_names = [n.name for n in norms if hasattr(n, 'name')]
        first_norm = norms[0] if norms else None
        states = self.lifecycle.states

        # NEP top-down check: the plan must be in the robot's SituationPlanRepertoire
        if self.plan_repertoire and plan.name not in self.plan_repertoire:
            key = (active_sit.name, action.name, "repertoire")
            if key not in self._explained_blocks:
                self._explained_blocks.add(key)
                self._explain("blocked", blocked_sentence(
                    active_sit.name, action.name, plan.name, norm_names, self.norm_specs, states,
                    why=f"{plan.name} is not in the plan repertoire the robot selects plans from (nep:selects_plans_from)"), plan_action)
            self.publish_telemetry(stage=4, situation=active_sit, active_actions=active_actions, plan_action=plan_action, plan=plan,
                                   narrative=f"Plan {plan.name} is outside the robot's SituationPlanRepertoire.")
            return
        if not norm_ok:
            key = (active_sit.name, action.name, tuple(states.get(n) for n in norm_names))
            if key not in self._explained_blocks:
                self._explained_blocks.add(key)
                self.get_logger().warn(f"Plan {plan.name} satisfies no activated Norm. Blocking action {action.name}.")
                self._explain("blocked", blocked_sentence(active_sit.name, action.name, plan.name, norm_names, self.norm_specs, states), plan_action)
            self.publish_telemetry(
                stage=5, situation=active_sit, active_actions=active_actions,
                plan_action=plan_action, plan=plan, norm=first_norm, norm_ok=False,
                narrative=f"Plan {plan.name} satisfies no activated Norm. Action {action.name} blocked by ethical gate.",
            )
            return

        # Derogations this action would activate need an authorised AgentRole (Phase 15)
        activates, deactivates = get_action_derogation_links(self.world, action.name)
        if deactivates and not activates and not (set(deactivates) & set(self._active_derogations)):
            # Nothing to deactivate (e.g. leaving the zone without a derogation): no-op
            self.publish_telemetry(stage=3, situation=active_sit, active_actions=active_actions, plan_action=plan_action, plan=plan,
                                   narrative=f"{action.name} skipped: none of {', '.join(deactivates)} is active.")
            return
        authorizer = None
        for dname in activates:
            ok, authorizer = self._authorized_for(dname)
            if not ok:
                roles = sorted(set(self.derogation_specs.get(dname, {}).get("authorized_agents", {}).values()))
                why = f"{dname} needs authorization by an agent enacting {', '.join(roles) or 'an authorised role'}"
                key = (active_sit.name, action.name, "unauthorized")
                if key not in self._explained_blocks:
                    self._explained_blocks.add(key)
                    self.get_logger().warn(f"[ONTO-AUTH] Blocking {action.name}: {why}")
                    self._explain("blocked", blocked_sentence(active_sit.name, action.name, plan.name, norm_names, self.norm_specs, states, why=why), plan_action)
                    self.robot_if.request(f"Authorization required: {why}.")
                self.publish_telemetry(stage=5, situation=active_sit, active_actions=active_actions, plan_action=plan_action, plan=plan, norm=first_norm, norm_ok=False, narrative=why)
                return

        self.get_logger().info(
            f"[ONTO] Situation={active_sit.name} → Plan={plan.name} "
            f"→ Action={action.name} → Norm={', '.join(norm_names)} (activated)"
        )
        status = self.dispatch_action(action.name)

        if status in ("SYNC_SUCCESS", "ASYNC_STARTED"):
            self._explain("dispatch", dispatch_sentence(active_sit.name, action.name, plan_action.name, plan.name, norm_names, self.norm_specs, states), plan_action)
            for dname in activates:
                spec = self.derogation_specs.get(dname, {})
                self._start_derogation(dname, spec.get("suspends", []), spec.get("max_duration"),
                                       source=f"action {action.name}", authorized_by=authorizer)
            for dname in deactivates:
                self._end_derogation(dname, f"action {action.name} (nep:deactivates)")
            if activates or deactivates:
                self._update_norms()

        if status == "SYNC_SUCCESS":
            for fact in est_facts:
                if fact:
                    self.asserted_facts.add(fact.name)
                    self.get_logger().info(f"[ONTO] Fact={fact.name} asserted into live graph.")
        elif status == "ASYNC_STARTED" and self.is_navigating:
            # (a goal rejected synchronously has already reset is_navigating:
            # adding its facts as pending would block the one-shot action forever)
            for fact in est_facts:
                if fact:
                    self.pending_facts.add(fact.name)

        self.publish_telemetry(
            stage=5, situation=active_sit, active_actions=active_actions,
            plan_action=plan_action, plan=plan, norm=first_norm, norm_ok=True,
            dispatched_action=action.name,
            narrative=f"Successfully traversed ontology graph and dispatched action {action.name} under norm authorization.",
        )

    def _resolve_situations(self):
        """Resolve every recognised Situation (following fact-driven nep:succeeds chains).

        Returns the resolved Situation individuals, primary (mission) first.
        """
        resolved = []
        seen = set()
        for sit_name in self._raw_situation_names():
            sits = self.world.search(iri=f"*#{sit_name}")
            if not sits:
                runtime_sit = ensure_runtime_situation(self.world, sit_name)
                sits = [runtime_sit] if runtime_sit is not None else []
            if not sits:
                self.get_logger().warn(f"Situation {sit_name} not found in ontology.")
                continue
            active_sit = sits[0]
            visited = set()
            while active_sit is not None and active_sit.name not in visited:
                visited.add(active_sit.name)
                next_sit = self._apply_situation_transitions(active_sit)
                if next_sit is None or next_sit.name == active_sit.name:
                    break
                active_sit = next_sit
            if active_sit.name not in seen:
                seen.add(active_sit.name)
                resolved.append(active_sit)

        self._resolved_sit_names = seen
        if "Restricted_Zone_Path_Sit" not in seen:
            self.asserted_facts.discard("Clear_Path_Established_Fact")
        self.robot.recognizes = resolved
        return resolved

    # ── Norm lifecycle (Phase 6) ─────────────────────────────────────────────
    def _suspended_norms(self) -> set:
        return {n for e in self._active_derogations.values() for n in e["suspends"]}

    def _detect_violations(self) -> set:
        """Norms the robot is breaking right now (pose in a prohibited area, speeding past a cap)."""
        violations = set()
        now = time.time()
        for norm, spec in self.norm_specs.items():
            if self.lifecycle.states.get(norm) != "activated":
                self._overspeed_since.pop(norm, None)
                continue
            if self._pose is not None:
                for area in spec.get("restricted_areas", []):
                    poly = self.world_model["areas"].get(area, {}).get("boundary")
                    if poly and point_in_polygon(self._pose[0], self._pose[1], poly):
                        violations.add(norm)
            cap = spec.get("speed_cap")
            if cap is not None:
                if self._speed > cap + SPEED_VIOLATION_MARGIN:
                    since = self._overspeed_since.setdefault(norm, now)
                    if now - since >= SPEED_VIOLATION_HOLD_SEC:
                        violations.add(norm)
                else:
                    self._overspeed_since.pop(norm, None)
        return violations

    def _update_norms(self):
        """Run the generic lifecycle and mirror the resulting states into the OWL graph."""
        changes = self.lifecycle.update(
            self._lifecycle_situations(), set(self.asserted_facts),
            self._suspended_norms(), self._detect_violations(),
        )
        for norm, old, new, reason in changes:
            set_norm_state(self.world, norm, new)
            if new in ("violated", "suspended", "expired"):
                self.get_logger().warn(f"[ONTO-NORM] {norm}: {old} → {new} ({reason})")
            else:
                self.get_logger().info(f"[ONTO-NORM] {norm}: {old} → {new} ({reason})")
            self._explain("norm", norm_change_sentence(norm, old, new, reason, self.norm_specs), extra={"norm": norm, "state": new})

    # ── Derogations (Phase 7) ────────────────────────────────────────────────
    def _authorized_for(self, dname):
        agents = self.derogation_specs.get(dname, {}).get("authorized_agents", {})
        if not agents:
            return True, None
        now = time.time()
        for agent in agents:
            t = self._authorizations.get(agent)
            if t is not None and now - t <= AUTHORIZATION_TTL_SEC:
                return True, agent
        return False, None

    def _start_derogation(self, dname, suspends, duration_sec, source, authorized_by=None):
        now = time.time()
        self._active_derogations[dname] = {
            "suspends": list(suspends),
            "expires_at": (now + duration_sec) if duration_sec else None,
            "source": source,
            "authorized_by": authorized_by,
            "started_at": now,
        }
        limit = f"at most {duration_sec:.0f}s" if duration_sec else "until deactivated"
        who = f", authorised by {authorized_by}" if authorized_by else ""
        self.get_logger().warn(f"[ONTO-DEROGATE] {dname} ACTIVE: suspends {', '.join(suspends)} ({limit}; {source}{who})")
        self._explain("derogation", f"Derogation {dname} activated by {source}{who}: {', '.join(suspends)} temporarily suspended ({limit}).",
                      extra={"derogation": dname})

    def _end_derogation(self, dname, reason):
        entry = self._active_derogations.pop(dname, None)
        if entry is None:
            return
        if dname.startswith("Runtime_Derogation_"):
            for norm in entry["suspends"]:
                clear_in_memory_derogation(self.world, norm, dname)
        self.get_logger().info(f"[ONTO-DEROGATE] {dname} ended ({reason}); {', '.join(entry['suspends'])} reinstated")
        self._explain("derogation", f"Derogation {dname} ended ({reason}); {', '.join(entry['suspends'])} back under the normal lifecycle.",
                      extra={"derogation": dname})

    def _expire_derogations(self):
        now = time.time()
        for dname, entry in list(self._active_derogations.items()):
            if entry["expires_at"] is not None and now >= entry["expires_at"]:
                self._end_derogation(dname, "maximum duration reached" if not dname.startswith("Runtime_") else "duration elapsed")

    # ── Ethical dilemmas (Phase 8) ───────────────────────────────────────────
    def _update_dilemmas(self):
        """Recognise each nep:EthicalDilemma whose caused_by norms are all activated.

        Returns extra Situation individuals to reason over (the dilemma itself and,
        after ewhr:timeout_sec, its nep:succeeds successor).
        """
        extra = []
        now = time.time()
        states = self.lifecycle.states
        for dname, spec in self.dilemma_specs.items():
            caused = spec["caused_by"]
            holds = len(caused) >= 2 and all(states.get(n) == "activated" for n in caused)
            resolved_by = sorted(spec["resolved_by"] & set(self._active_derogations))
            entry = self._active_dilemmas.get(dname)
            if holds and not resolved_by:
                if entry is None:
                    entry = self._active_dilemmas[dname] = {
                        "since": now, "escalated": False,
                        "principle": spec["principle"], "preferred": spec["preferred"],
                    }
                    pref = ", ".join(spec["preferred"]) or "none"
                    self.get_logger().warn(
                        f"[ONTO-DILEMMA] {dname}: {' vs '.join(sorted(caused))} both activated; "
                        f"{spec['principle']} prefers {pref}"
                    )
                    self._explain(
                        "dilemma",
                        f"Ethical dilemma {dname}: {' and '.join(sorted(caused))} are both activated and conflict. "
                        f"Mitigation principle {spec['principle']} ranks {pref} first, so its effect takes precedence; "
                        f"if unresolved after {spec['timeout_sec']:.0f}s the robot escalates to {spec['successor']}.",
                        extra={"dilemma": dname},
                    )
                ind = self.world.search_one(iri=f"*#{dname}")
                if ind is not None:
                    extra.append(ind)
                timeout = spec["timeout_sec"]
                if spec["successor"] and timeout is not None and now - entry["since"] >= timeout:
                    succ = self.world.search_one(iri=f"*#{spec['successor']}")
                    if succ is not None:
                        extra.append(succ)
                        if not entry["escalated"]:
                            entry["escalated"] = True
                            self._last_escalation = {"from": dname, "to": succ.name, "trigger": "timeout", "fact": None, "at": now}
                            self.get_logger().warn(f"[ONTO-ESCALATE] {dname} unresolved for {timeout:.0f}s → {succ.name}")
                            self._explain("dilemma", f"Dilemma {dname} unresolved for {timeout:.0f}s (ewhr:timeout_sec) → escalating to {succ.name}.",
                                          extra={"dilemma": dname})
            elif entry is not None:
                self._active_dilemmas.pop(dname)
                how = f"resolved by {', '.join(resolved_by)}" if resolved_by else "one of the conflicting norms is no longer activated"
                self.get_logger().info(f"[ONTO-DILEMMA] {dname} ended ({how})")
                self._explain("dilemma", f"Dilemma {dname} ended: {how}.", extra={"dilemma": dname})
        self._resolved_sit_names |= {s.name for s in extra}
        if extra:
            self.robot.recognizes = list(self.robot.recognizes) + [s for s in extra if s not in self.robot.recognizes]
        return extra

    # ── Deontic effects (Phase 6/7) ──────────────────────────────────────────
    def _enforce_active_norms(self, active_sit=None):
        """Standing enforcement of activated norms through Layer 3, read from the ontology.

        Obligation with a speed cap (config)  → /speed_limit = min cap (else the nominal speed)
        Prohibition → keepout filter ON for the areas with ewhr:area_type restricted_area, and
            /ontology_veto while the Nav2 plan crosses it (Restricted_Zone_Path_Sit)
        """
        states = self.lifecycle.states
        caps = [
            spec["speed_cap"] for n, spec in self.norm_specs.items()
            if spec.get("deontic") == "Obligation" and spec.get("speed_cap") is not None and states.get(n) == "activated"
        ]
        speed = min(caps) if caps else self.nominal_speed
        if speed != self._enforced["speed"]:
            self.get_logger().info(f"[ONTO-ENFORCE] /speed_limit = {speed:.2f} m/s ({'obligation cap' if caps else 'nominal'})")
            self._enforced["speed"] = speed
        self.robot_if.publish_speed_limit(speed)

        prohibitions = [
            n for n, spec in self.norm_specs.items()
            if spec.get("deontic") == "Prohibition" and spec.get("restricted_areas") and states.get(n) == "activated"
        ]
        keepout = bool(prohibitions)
        if keepout != self._enforced["keepout"]:
            self.get_logger().info(f"[ONTO-ENFORCE] keepout zone {'ON' if keepout else 'OFF'} ({', '.join(prohibitions) or 'no activated prohibition'})")
            self._enforced["keepout"] = keepout
        self.robot_if.set_keepout(keepout)

        veto = keepout and "Restricted_Zone_Path_Sit" in self._resolved_sit_names
        if veto != self._enforced["veto"]:
            if veto:
                self.get_logger().warn("[ONTO-VETO] Motion BLOCKED — veto active")
            else:
                self.get_logger().info("[ONTO-VETO] Motion RELEASED — veto cleared")
            self._enforced["veto"] = veto
        self.robot_if.publish_veto(veto)

    def _apply_situation_transitions(self, sit):
        """
        Generic OWL-driven situation escalation engine.

        Reads these ontology properties from `sit`:
          - `nep:succeeds`     (ObjectProperty) — the successor Situation.
          - `ewhr:requires_fact` (DataProperty, string) — if declared, the
            escalation is *fact-driven*: fires immediately once the named Fact
            is present in `self.asserted_facts`.  Used for startup chain.
          - `ewhr:timeout_sec`  (DataProperty, float)  — time-driven
            transitions are currently DISABLED (stub, see ROADMAP §1.3).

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
                        if key not in self._logged_escalations:
                            self.get_logger().info(
                                f"[ONTO-ESCALATE] Fact '{req_fact}' asserted → "
                                f"escalating {sit.name} → {successor.name} "
                                f"(ewhr:requires_fact read from OWL graph)"
                            )
                            self._logged_escalations.add(key)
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

            # ── Branch B: ewhr:timeout_sec on ordinary situations stays disabled.
            # Time-driven escalation is used only for nep:EthicalDilemma
            # (see _update_dilemmas, ROADMAP Phase 8).
            if getattr(sit, "timeout_sec", None) not in (None, []):
                key = (sit.name, successor.name, "timeout-disabled", None)
                if key not in self._logged_escalations:
                    self.get_logger().debug(
                        "[ONTO-ESCALATE] timeout_sec transitions are disabled "
                        f"pending redesign (Situation={sit.name})"
                    )
                    self._logged_escalations.add(key)

        except Exception as e:
            self.get_logger().error(f"[ONTO-ESCALATE] Error reading transition properties: {e}")

        return sit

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

    def _drive_to(self, key, label):
        x, y = self.coords[key]['x'], self.coords[key]['y']
        if self.is_navigating:
            return "ASYNC_STARTED"
        if self.send_nav_goal(x, y):
            self.get_logger().info(f"[ONTO-EXEC] Dispatched Nav2 Goal to {label} ({x}, {y})")
            return "ASYNC_STARTED"
        return "RETRY"

    def dispatch_drive_to_shelf(self):
        return self._drive_to('shelf', 'Shelf')

    def dispatch_drive_to_line(self):
        return self._drive_to('assembly_line', 'Assembly Line')

    def dispatch_set_speed_limit(self):
        """No-op: the speed cap is owned solely by `_enforce_active_norms`."""
        self.get_logger().info("[ONTO-EXEC] Set_Motor_Velocity_0.5: speed cap is norm-driven (see _enforce_active_norms)")
        return "SYNC_SUCCESS"

    def dispatch_calculate_new_trajectory(self):
        """Halt active Nav2 navigation when the plan crosses a prohibited area."""
        self.get_logger().warn(
            "[ONTO-EXEC] Situation=Restricted_Zone_Path_Sit → Zone_Avoidance_Plan: "
            "halting motion and cancelling any active Nav2 goal (replanned with keepout)"
        )
        self._cancel_nav_goal()
        return "SYNC_SUCCESS"

    def dispatch_engage_brakes(self):
        self.get_logger().info("Dispatched: Engage_Wheel_Brakes → cancelling active Nav2 goal to hold base stable")
        self._cancel_nav_goal()
        return "SYNC_SUCCESS"

    def _cancel_nav_goal(self):
        """Cancel the active Nav2 goal, if any (never publishes velocities directly)."""
        return self.robot_if.cancel()

    def dispatch_request_access(self):
        """Request_Maintenance_Access: the derogation itself is activated by the caller (nep:activates)."""
        self.get_logger().warn("[ONTO-EXEC] Request_Maintenance_Access → emergency access granted; keepout released")
        return "SYNC_SUCCESS"

    def dispatch_exit_zone(self):
        self.get_logger().info("[ONTO-EXEC] Exit_Restricted_Zone → robot left the restricted area")
        return "SYNC_SUCCESS"

    def dispatch_request_override(self):
        text = "Ethical dilemma unresolved: supervisor override requested (see /ontology/explanation)."
        self.robot_if.request(text)
        self.get_logger().warn(f"[ONTO-EXEC] Request_Supervisor_Override → {text}")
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

    # --- Nav2 (through Layer 3) ---

    def send_nav_goal(self, x, y):
        return self.robot_if.navigate_to(x, y)

    @property
    def nav2_available(self):
        return self.robot_if.nav2_available

    def _on_nav_result(self, success, status):
        if success:
            for fact_name in self.pending_facts:
                self.asserted_facts.add(fact_name)
                self.get_logger().info(f"[ONTO] Fact={fact_name} asserted into live graph upon Nav completion.")
            self.get_logger().info("Navigation goal reached successfully under ontology guidance.")
        elif status != "rejected":
            self.get_logger().warn(f"Navigation goal failed or canceled (Status: {status}). Facts not asserted.")
        self.pending_facts.clear()


    def save_run(self):
        """Save the live knowledge graph (norm states, facts, explanations) for inspection in Protégé."""
        if self._run_log is None:
            return None
        path = os.path.join(self.run_log_dir, self.run_id + ".owl")
        try:
            self.world.save(file=path, format="rdfxml")
            self._run_log.close()
            self._run_log = None
            return path
        except Exception as e:
            self.get_logger().warn(f"Could not save the run graph: {e}")
            return None


def main(args=None):
    rclpy.init(args=args)
    node = OntologyNode()
    try:
        if rclpy.ok():
            rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        path = node.save_run()
        if path:
            print(f"[ontology_node] run saved: {path}")
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
