"""Unit tests for the read-only web UI and Rich terminal live monitor."""

import json
import os
import sys

from rich.console import Console

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from scripts.monitor import build_dashboard  # noqa: E402
from startover.ontology_ui_server import StateBuffer  # noqa: E402


def test_terminal_monitor_renders_empty_and_active_states():
    """Rich terminal monitor renders idle, active, derogated, and conflict states cleanly."""
    console = Console(record=True, width=120, height=40)

    # 1. Initial disconnected state
    console.print(build_dashboard({}, connected=False))
    idle_out = console.export_text()
    assert "EWHR Ontology Live Monitor" in idle_out
    assert "WAITING" in idle_out

    # 2. Active state with norm states, derogations, conflicts, veto, escalation
    sample = {
        "type": "state_update",
        "active_situation": "Human_Proximity_Sit",
        "speed_limit": 0.5,
        "ontology_veto": True,
        "odom": {"x": 1.23, "y": 0.84, "yaw": 0.12, "linear_speed": 0.45, "angular_speed": 0.0},
        "cmd_vel": {"linear_x": 0.45, "angular_z": 0.0},
        "telemetry": {
            "stage": 5,
            "active_situation": "Human_Proximity_Sit",
            "traversal_chain": {
                "situation": "Human_Proximity_Sit",
                "agent_actions": ["Set_Motor_Velocity_0.5"],
                "plan_action": "Reduce_Speed_Instruction",
                "agent_plan": "Safe_Passage_Plan",
                "norm": "Yield_To_Human_Norm",
                "norm_ok": True,
            },
            "asserted_facts": ["System_Healthy_Fact"],
            "pending_facts": ["Robot_At_Shelf_Fact"],
            "norm_states": {
                "Yield_To_Human_Norm": "activated",
                "Do_Not_Enter_Restricted_Area_Norm": "suspended",
            },
            "norm_priorities": {
                "Yield_To_Human_Norm": 90,
                "Do_Not_Enter_Restricted_Area_Norm": 100,
            },
            "active_derogations": [
                {"norm": "Do_Not_Enter_Restricted_Area_Norm", "remaining_sec": 4.2}
            ],
            "conflict_resolutions": [
                {
                    "source": "conflicts_with",
                    "conflicting": ["Do_Not_Enter_Restricted_Area_Norm", "Yield_To_Human_Norm"],
                    "winner": "Yield_To_Human_Norm",
                    "suppressed": ["Do_Not_Enter_Restricted_Area_Norm"],
                    "via": "priority",
                }
            ],
            "situation_transitions": {"Human_Proximity_Sit": 3.5},
            "last_escalation": {
                "from": "System_Startup_Sit",
                "to": "At_Base_Station_Sit",
                "trigger": "fact",
                "fact": "System_Healthy_Fact",
            },
            "narrative": "Action Set_Motor_Velocity_0.5 dispatched.",
        },
    }
    console.print(build_dashboard(sample, connected=True))
    active_out = console.export_text()
    assert "CONNECTED" in active_out
    assert "Human_Proximity_Sit" in active_out
    assert "Safe_Passage_Plan" in active_out
    assert "Yield_To_Human_Norm" in active_out
    assert "4.2s" in active_out
    assert "System_Healthy_Fact" in active_out
    assert "ON (BLOCKED)" in active_out


def test_state_buffer_and_read_only_web_ui():
    """StateBuffer serializes cleanly and web_ui/index.html is standalone and read-only."""
    buf = StateBuffer()
    buf.active_situation = "At_Base_Station_Sit"
    buf.speed_limit = 1.5
    buf.ontology_veto = False
    payload = json.dumps(buf.get_full_state())
    decoded = json.loads(payload)
    assert decoded["type"] == "state_update"
    assert decoded["active_situation"] == "At_Base_Station_Sit"

    pkg_root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    html_path = os.path.join(pkg_root, "startover", "web_ui", "index.html")
    with open(html_path, "r", encoding="utf-8") as f:
        html = f.read()

    assert "READ-ONLY" in html
    assert ":8081" in html
    assert "norm_states" in html
    assert "active_derogations" in html
    assert "conflict_resolutions" in html
    assert "POST" not in html
    assert "/api/" not in html
