"""Layer 3 adapter: the only place that talks to Nav2 and the velocity filter.

The ontology layer (`ontology_node`) decides *whether* and *why*; this module
decides *how*. Swapping simulation for the real TurtleBot3 Burger only changes
what runs below these topics/services, never the ontology layer.

Outputs
  navigate_to_pose (action)                      where to go
  /speed_limit  (nav2_msgs/SpeedLimit, absolute)  how fast (Nav2 controller + cmd_vel_filter)
  /ontology_veto (std_msgs/Bool)                  stop now
  <costmap>/keepout_filter/toggle_filter (std_srvs/SetBool)  Prohibition zone on/off
  /ontology/requests (std_msgs/String)            requests to humans (e.g. supervisor)
"""

import time

from nav2_msgs.action import NavigateToPose
from nav2_msgs.msg import SpeedLimit
from rclpy.action import ActionClient
from std_msgs.msg import Bool, String
from std_srvs.srv import SetBool  # Nav2 Jazzy costmap filters: <filter>/toggle_filter is std_srvs/SetBool

KEEPOUT_SERVICES = (
    "/global_costmap/keepout_filter/toggle_filter",
    "/local_costmap/keepout_filter/toggle_filter",
)
REJECT_BACKOFF_SEC = 3.0


class RobotInterface:
    def __init__(self, node, on_nav_result=None):
        self.node = node
        self.log = node.get_logger()
        self.on_nav_result = on_nav_result

        self.nav_client = ActionClient(node, NavigateToPose, "navigate_to_pose")
        self.speed_limit_pub = node.create_publisher(SpeedLimit, "/speed_limit", 10)
        self.veto_pub = node.create_publisher(Bool, "/ontology_veto", 10)
        self.request_pub = node.create_publisher(String, "/ontology/requests", 10)
        self.keepout_clients = [node.create_client(SetBool, s) for s in KEEPOUT_SERVICES]

        self.is_navigating = False
        self.goal_handle = None
        self.nav2_available = False
        self.current_goal = None
        self._reject_until = 0.0
        self.keepout_desired = None
        self._keepout_applied = {}      # service -> bool actually confirmed
        self._keepout_pending = set()

    # -- navigation ------------------------------------------------------------
    def navigate_to(self, x: float, y: float) -> bool:
        """Send a NavigateToPose goal. Returns False if Nav2 is not ready (retry later)."""
        if time.time() < self._reject_until:
            return False
        if not self.nav_client.server_is_ready():
            if not self.nav2_available:
                self.log.warn(f"[Nav2] Action server not ready. Goal ({x}, {y}) queued — will retry when Nav2 starts.")
            return False
        if not self.nav2_available:
            self.nav2_available = True
            self.log.info("[Nav2] Action server confirmed available.")

        self.is_navigating = True
        self.current_goal = (float(x), float(y))
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = "map"
        goal.pose.header.stamp = self.node.get_clock().now().to_msg()
        goal.pose.pose.position.x = float(x)
        goal.pose.pose.position.y = float(y)
        goal.pose.pose.orientation.w = 1.0
        self.log.info(f"[Nav2] Sending goal to ({x}, {y})")
        future = self.nav_client.send_goal_async(goal)
        future.add_done_callback(self._goal_response)
        return True

    def _goal_response(self, future):
        handle = future.result()
        if not handle.accepted:
            # Nav2 lifecycle not active yet: back off instead of resending every cycle
            self.is_navigating = False
            self.current_goal = None
            self._reject_until = time.time() + REJECT_BACKOFF_SEC
            self.log.warn(f"[Nav2] Goal rejected (navigator inactive); retrying in {REJECT_BACKOFF_SEC:.0f}s")
            if self.on_nav_result:
                self.on_nav_result(False, "rejected")
            return
        self.goal_handle = handle
        handle.get_result_async().add_done_callback(self._result)

    def _result(self, future):
        self.is_navigating = False
        self.goal_handle = None
        self.current_goal = None
        status = future.result().status
        if self.on_nav_result:
            self.on_nav_result(status == 4, status)  # 4 = SUCCEEDED

    def cancel(self) -> bool:
        """Cancel the active goal (cancel is a goal-handle method, not the client's)."""
        if self.is_navigating and self.goal_handle:
            self.goal_handle.cancel_goal_async()
            return True
        return False

    # -- motion constraints --------------------------------------------------
    def publish_speed_limit(self, mps: float):
        msg = SpeedLimit()
        msg.percentage = False
        msg.speed_limit = float(mps)
        self.speed_limit_pub.publish(msg)

    def publish_veto(self, active: bool):
        self.veto_pub.publish(Bool(data=bool(active)))

    def set_keepout(self, enabled: bool):
        """Ask both costmaps' keepout filters to be enabled/disabled (idempotent, retried)."""
        self.keepout_desired = bool(enabled)
        for name, client in zip(KEEPOUT_SERVICES, self.keepout_clients):
            if self._keepout_applied.get(name) == self.keepout_desired or name in self._keepout_pending:
                continue
            if not client.service_is_ready():
                continue
            req = SetBool.Request()
            req.data = self.keepout_desired
            self._keepout_pending.add(name)
            wanted = self.keepout_desired

            def _done(fut, name=name, wanted=wanted):
                self._keepout_pending.discard(name)
                try:
                    ok = fut.result().success
                except Exception:
                    ok = False
                if ok:
                    self._keepout_applied[name] = wanted
                    self.log.info(f"[ONTO-KEEPOUT] {name} -> {'ON' if wanted else 'OFF'}")

            client.call_async(req).add_done_callback(_done)

    def keepout_state(self) -> dict:
        return {"desired": self.keepout_desired, "applied": dict(self._keepout_applied)}

    def request(self, text: str):
        self.request_pub.publish(String(data=text))
