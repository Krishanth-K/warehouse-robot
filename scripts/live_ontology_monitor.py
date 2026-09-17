#!/usr/bin/env python3
"""
Live Ontology Monitor — Real-time terminal dashboard.

Subscribes to /active_situation and /ontology_state to show what
the ontology is deciding in real time. No ontology loading needed —
consumes the structured state published by ontology_node.

Usage:
    source install/setup.bash
    python3 scripts/live_ontology_monitor.py
"""
import json
import os
import sys
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import String


class LiveOntologyMonitor(Node):
    def __init__(self):
        super().__init__("live_ontology_monitor")

        self.active_situations = []
        self.ontology_state = {}
        self.last_update = None

        self.create_subscription(
            String, "/active_situation", self.situation_cb, 10
        )
        self.create_subscription(
            String, "/ontology_state", self.state_cb, 10
        )

        # Refresh the display every 2 seconds
        self.create_timer(2.0, self.render)
        self.get_logger().info("Live Ontology Monitor started. Waiting for data...")

    def situation_cb(self, msg):
        raw = msg.data.strip()
        self.active_situations = [s.strip() for s in raw.split(",") if s.strip()]

    def state_cb(self, msg):
        try:
            self.ontology_state = json.loads(msg.data)
            self.last_update = time.time()
        except (json.JSONDecodeError, TypeError):
            pass

    def render(self):
        """Render the dashboard to the terminal."""
        # Clear screen
        print("\033[2J\033[H", end="")

        now = time.strftime("%Y-%m-%d %H:%M:%S")
        w = 72

        print("┌─ EWHR Live Ontology Monitor " + "─" * (w - 31) + "─┐")
        print(f"│  {now:>{w - 4}} │")
        print("│" + " " * (w - 1) + "│")

        # Active situations
        if self.active_situations:
            sit_str = ", ".join(self.active_situations)
            self._print_field("ACTIVE SITUATIONS", sit_str, w)
        else:
            self._print_field("ACTIVE SITUATIONS", "(none — robot idle)", w)

        print("│" + " " * (w - 1) + "│")

        # Traversals from /ontology_state
        traversals = self.ontology_state.get("traversals", [])
        if traversals:
            for i, t in enumerate(traversals):
                self._print_field("ACTIVE PLAN", t.get("plan", "?"), w)
                self._print_field("  PlanAction", t.get("plan_action", "?"), w)
                self._print_field("  AgentAction", t.get("agent_action", "?"), w)
                norm = t.get("norm") or "(none)"
                self._print_field("  Norm", f"{norm}", w)
                status = t.get("dispatch_status", "?")
                marker = "✓" if status == "SYNC_SUCCESS" else "⏳" if status == "ASYNC_STARTED" else "✗"
                self._print_field("  Status", f"{marker} {status}", w)
                est = t.get("establishes", [])
                if est:
                    self._print_field("  Establishes", ", ".join(est), w)
                if i < len(traversals) - 1:
                    print("│" + " " * (w - 1) + "│")
        else:
            self._print_field("ACTIVE PLAN", "(waiting for ontology traversal)", w)

        print("│" + " " * (w - 1) + "│")

        # Asserted facts
        facts = self.ontology_state.get("asserted_facts", [])
        if facts:
            self._print_field("ASSERTED FACTS", ", ".join(facts), w)
        else:
            self._print_field("ASSERTED FACTS", "(none yet)", w)

        print("│" + " " * (w - 1) + "│")

        # Staleness indicator
        if self.last_update:
            age = time.time() - self.last_update
            if age < 5:
                freshness = f"✓ Live ({age:.1f}s ago)"
            else:
                freshness = f"⚠ Stale ({age:.0f}s since last update)"
        else:
            freshness = "⚠ No /ontology_state received yet"
        self._print_field("DATA", freshness, w)

        print("└" + "─" * (w - 1) + "┘")

    def _print_field(self, label, value, w):
        """Print a label: value line within the box."""
        line = f"  {label}: {value}"
        # Truncate if too long
        max_content = w - 3
        if len(line) > max_content:
            line = line[: max_content - 1] + "…"
        padding = w - 1 - len(line)
        print(f"│{line}{' ' * max(0, padding)}│")


def main():
    rclpy.init()
    node = LiveOntologyMonitor()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
