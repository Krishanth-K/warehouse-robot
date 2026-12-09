#!/usr/bin/env python3
"""Read-only Rich terminal live monitor for the EWHR ontology WebSocket stream.

Connects to `ws://localhost:8081` (served by `ontology_ui_server`) without
requiring ROS 2 sourcing or a browser. Launch via `make monitor`.
"""

import argparse
import asyncio
import json
import os
import sys

from rich.console import Console
from rich.layout import Layout
from rich.live import Live
from rich.panel import Panel
from rich.table import Table
from rich.text import Text

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from startover.venv_utils import ensure_venv_site_packages

ensure_venv_site_packages()
import websockets  # noqa: E402


def build_dashboard(state: dict, connected: bool = True, uri: str = "ws://localhost:8081") -> Layout:
    """Build a Rich Layout representing the current ontology & robot snapshot."""
    telemetry = state.get("telemetry") or {}
    odom = state.get("odom") or {}
    cmd = state.get("cmd_vel") or {}
    chain = telemetry.get("traversal_chain") or {}
    nav = telemetry.get("navigation_status") or {}

    root = Layout()
    root.split_column(
        Layout(name="header", size=3),
        Layout(name="body"),
        Layout(name="footer", size=6),
    )
    root["body"].split_row(
        Layout(name="left", ratio=2),
        Layout(name="right", ratio=3),
    )
    root["left"].split_column(
        Layout(name="robot", size=9),
        Layout(name="norms"),
    )
    root["right"].split_column(
        Layout(name="chain", size=9),
        Layout(name="facts_esc"),
    )

    # Header
    status_str = "[bold green]● CONNECTED[/]" if connected else f"[bold yellow]○ WAITING ({uri})[/]"
    active_sit = telemetry.get("active_situation") or state.get("active_situation") or "None"
    stage = telemetry.get("stage", "-")
    header_text = Text.from_markup(
        f"[bold cyan]EWHR Ontology Live Monitor[/] [dim](read-only)[/]   "
        f"Situation: [bold yellow]{active_sit}[/]   Stage: [bold]{stage}[/]   {status_str}"
    )
    root["header"].update(Panel(header_text, border_style="cyan"))

    # Robot panel
    veto = bool(state.get("ontology_veto", False))
    veto_markup = "[bold red]ON (BLOCKED)[/]" if veto else "[bold green]OFF[/]"
    nav_markup = (
        f"[bold cyan]ACTIVE[/] ({nav.get('waypoints_remaining', 0)} wps)"
        if nav.get("is_navigating")
        else "[dim]IDLE[/]"
    )
    robot_tbl = Table.grid(padding=(0, 1))
    robot_tbl.add_column(style="dim")
    robot_tbl.add_column(style="bold")
    robot_tbl.add_row("x, y", f"{odom.get('x', 0.0):.2f}, {odom.get('y', 0.0):.2f}")
    robot_tbl.add_row("speed", f"{odom.get('linear_speed', 0.0):.2f} m/s (limit {state.get('speed_limit', 0.22):.2f})")
    robot_tbl.add_row("cmd_vel", f"{cmd.get('linear_x', 0.0):.2f} / {cmd.get('angular_z', 0.0):.2f}")
    robot_tbl.add_row("veto", Text.from_markup(veto_markup))
    robot_tbl.add_row("nav", Text.from_markup(nav_markup))
    root["robot"].update(Panel(robot_tbl, title="Robot", border_style="red" if veto else "blue"))

    # Norms & derogations panel
    norm_states = telemetry.get("norm_states") or {}
    derog_map = {d["norm"]: d for d in (telemetry.get("active_derogations") or []) if "norm" in d}

    norms_tbl = Table(show_header=True, header_style="bold dim", expand=True, box=None)
    norms_tbl.add_column("Norm", overflow="fold")
    norms_tbl.add_column("State", justify="right")

    if norm_states:
        for norm_name in sorted(norm_states):
            st = str(norm_states[norm_name])
            if "activated" in st.lower():
                st_cell = "[green]✓ activated[/]"
            elif "suspended" in st.lower():
                derog = derog_map.get(norm_name)
                if derog and derog.get("remaining_sec") is not None:
                    st_cell = f"[yellow]⏸ susp ({derog['remaining_sec']:.1f}s)[/]"
                else:
                    st_cell = "[red]✗ suspended[/]"
            else:
                st_cell = f"[dim]{st}[/]"
            norms_tbl.add_row(norm_name, Text.from_markup(st_cell))
    else:
        norms_tbl.add_row("[dim]Waiting for telemetry...[/]", "")
    root["norms"].update(Panel(norms_tbl, title="Norms", border_style="magenta"))

    # Active decision chain panel
    actions = chain.get("agent_actions") or []
    act_str = ", ".join(actions) if actions else (telemetry.get("dispatched_action") or "-")
    norm_str = chain.get("norm") or ("implicit (allowed)" if chain.get("agent_plan") else "-")
    if chain.get("agent_plan"):
        gate = "[green]✓[/]" if chain.get("norm_ok") else "[red]✗ BLOCKED[/]"
        norm_cell = f"{norm_str} {gate}"
    else:
        norm_cell = norm_str

    chain_tbl = Table.grid(padding=(0, 1))
    chain_tbl.add_column(style="dim", width=11)
    chain_tbl.add_column(style="bold")
    chain_tbl.add_row("Situation", chain.get("situation") or active_sit)
    chain_tbl.add_row("Action", act_str)
    chain_tbl.add_row("PlanAction", chain.get("plan_action") or "-")
    chain_tbl.add_row("AgentPlan", chain.get("agent_plan") or "-")
    chain_tbl.add_row("Norm", Text.from_markup(norm_cell))
    root["chain"].update(Panel(chain_tbl, title="Active Decision Chain", border_style="green"))

    # Facts & Escalation panel
    facts = telemetry.get("asserted_facts") or []
    pending = telemetry.get("pending_facts") or []
    transitions = telemetry.get("situation_transitions") or {}
    esc = telemetry.get("last_escalation") or {}

    info_lines = []
    if facts:
        info_lines.extend(f"[green]✓ {f}[/]" for f in facts)
    if pending:
        info_lines.extend(f"[yellow]… {f}[/]" for f in pending)
    if not facts and not pending:
        info_lines.append("[dim]No asserted facts yet[/]")

    if transitions:
        timer_str = ", ".join(f"{s}: {float(v):.1f}s" for s, v in transitions.items())
        info_lines.append(f"[cyan]Timers:[/] {timer_str}")
    for d in telemetry.get("dilemmas") or []:
        status = "ESCALATED" if d.get("escalated") else f"{d.get('elapsed_sec')}s/{d.get('timeout_sec')}s"
        info_lines.append(
            f"[red]Dilemma {d['dilemma']}:[/] {' vs '.join(d.get('caused_by', []))} → "
            f"{d.get('principle')} prefers {', '.join(d.get('preferred', []))} ({status})"
        )
    for d in telemetry.get("active_derogations") or []:
        who = f" by {d['authorized_by']}" if d.get("authorized_by") else ""
        info_lines.append(f"[yellow]Derogation {d.get('derogation', '')}[/] suspends {d.get('norm')}{who}")
    enf = telemetry.get("enforcement") or {}
    if enf.get("keepout") is not None:
        info_lines.append(f"[cyan]Keepout zone:[/] {'ON' if enf['keepout'] else 'off'}")
    if esc.get("from") and esc.get("to"):
        why = (
            f"timeout {esc.get('elapsed_sec')}s/{esc.get('timeout_sec')}s"
            if esc.get("trigger") == "timeout"
            else f"fact {esc.get('fact')}"
        )
        info_lines.append(f"[yellow]Last escalation:[/] {esc['from']} → {esc['to']} ({why})")

    root["facts_esc"].update(
        Panel(Text.from_markup("\n".join(info_lines)), title="Facts & Escalation", border_style="yellow")
    )

    # Footer: narrative
    narrative = telemetry.get("narrative") or "Waiting for ontology_node telemetry..."
    why = telemetry.get("latest_explanation")
    footer_text = Text(f"Narrative: {narrative}" + (f"\nWhy: {why}" if why else ""))
    root["footer"].update(Panel(footer_text, title="Narrative", border_style="white"))

    return root


async def run_monitor(uri: str):
    console = Console()
    latest_state: dict = {}
    connected = False

    with Live(build_dashboard(latest_state, connected=False, uri=uri), console=console, refresh_per_second=4, screen=True) as live:
        while True:
            try:
                async with websockets.connect(uri) as ws:
                    connected = True
                    live.update(build_dashboard(latest_state, connected=True, uri=uri))
                    async for raw in ws:
                        try:
                            data = json.loads(raw)
                            if data.get("type") == "state_update":
                                latest_state = data
                                live.update(build_dashboard(latest_state, connected=True, uri=uri))
                        except Exception:
                            pass
            except Exception:
                connected = False
                live.update(build_dashboard(latest_state, connected=False, uri=uri))
                await asyncio.sleep(1.5)


def main():
    parser = argparse.ArgumentParser(description="Read-only live terminal monitor for EWHR ontology.")
    parser.add_argument("--uri", default="ws://localhost:8081", help="WebSocket URI of ontology_ui_server.")
    args = parser.parse_args()
    try:
        asyncio.run(run_monitor(args.uri))
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
