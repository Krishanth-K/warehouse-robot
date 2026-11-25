"""Standalone tests for startover.sparql_reasoner.

Verifies differential equivalence against the legacy linear-scan traversal
across the real EWHR ontology as well as synthetic edge cases (missing hops,
inactive norms, multiple norms, and inner-join-drop debug logging).
"""

import os
import sys

import pytest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from startover.venv_utils import ensure_venv_site_packages

ensure_venv_site_packages()
import owlready2  # noqa: E402

from startover.load_ontology import load_ewhr_world  # noqa: E402
from startover.sparql_reasoner import (  # noqa: E402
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


# ---------------------------------------------------------------------------
# Reference implementation mirroring legacy OntologyNode linear-scan logic
# ---------------------------------------------------------------------------

def _as_list(val):
    if val is None:
        return []
    return val if isinstance(val, list) else [val]


def _legacy_resolve_all(world, active_sit):
    """Mirror _resolve_agent_actions -> _resolve_plan_action -> _resolve_agent_plan -> _verify_norm."""
    ewhr_ns = world.get_ontology("file://ewhr#")

    active_actions = []
    for action in world.search(type=ewhr_ns.AgentAction):
        preconditions = _as_list(getattr(action, "has_precondition", []))
        if active_sit in preconditions or any(
            getattr(p, "name", None) == active_sit.name for p in preconditions
        ):
            active_actions.append(action)

    chains = []
    for action in active_actions:
        plan_action = None
        for pa in world.search(type=ewhr_ns.PlanAction):
            impls = _as_list(getattr(pa, "is_implemented_by", []))
            if action in impls or any(getattr(i, "name", None) == action.name for i in impls):
                plan_action = pa
                break

        plan = None
        if plan_action is not None:
            for p in world.search(type=ewhr_ns.AgentPlan):
                contains = _as_list(getattr(p, "contains", []))
                if plan_action in contains or any(
                    getattr(c, "name", None) == plan_action.name for c in contains
                ):
                    plan = p
                    break

        norms = []
        norm_ok = False
        if plan is not None:
            norms = [n for n in _as_list(getattr(plan, "satisfies", [])) if n is not None]
            if not norms:
                norm_ok = True
            else:
                for norm in norms:
                    for sv in _as_list(getattr(norm, "state", [])):
                        if "activated" in getattr(sv, "name", str(sv)).lower():
                            norm_ok = True
                            break
                    if norm_ok:
                        break

        chains.append(
            (
                action.name,
                plan_action.name if plan_action else None,
                plan.name if plan else None,
                sorted(n.name for n in norms),
                norm_ok,
            )
        )
    return sorted(chains, key=lambda c: c[0])


def _normalize_sparql(chains):
    return sorted(
        [
            (
                c.action.name,
                c.plan_action.name if c.plan_action else None,
                c.plan.name if c.plan else None,
                sorted(n.name for n in c.norms),
                c.norm_ok,
            )
            for c in chains
        ],
        key=lambda c: c[0],
    )


# ---------------------------------------------------------------------------
# Differential tests against the live EWHR ontology
# ---------------------------------------------------------------------------

@pytest.fixture(scope="module")
def ewhr_world():
    return load_ewhr_world()


def test_differential_equivalence_all_situations(ewhr_world):
    """SPARQL reasoner matches legacy 4-stage linear scan on every Situation."""
    ewhr_ns = ewhr_world.get_ontology("file://ewhr#")
    situations = list(ewhr_world.search(type=ewhr_ns.Situation))
    assert len(situations) >= 9

    for sit in situations:
        legacy = _legacy_resolve_all(ewhr_world, sit)
        sparql = _normalize_sparql(resolve_chains_sparql(ewhr_world, sit, debug_fn=None))
        assert sparql == legacy, f"Mismatch for situation {sit.name}"


def test_at_base_station_normless_plan_authorized_and_debug_logged(ewhr_world, capsys):
    """At_Base_Station_Sit has no Norm on Transport_To_Shelf_Plan; must stay authorized and log debug."""
    sit = ewhr_world.search_one(iri="*At_Base_Station_Sit")
    assert sit is not None

    chains = resolve_chains_sparql(ewhr_world, sit)
    assert len(chains) == 1
    chain = chains[0]
    assert chain.action.name == "Drive_To_Shelf_Coordinates"
    assert chain.plan_action.name == "Movement_To"
    assert chain.plan.name == "Transport_To_Shelf_Plan"
    assert chain.norms == []
    assert chain.norm_ok is True

    captured = capsys.readouterr().out
    assert "[SPARQL-DEBUG]" in captured
    assert "At_Base_Station_Sit" in captured
    assert "missing nep:satisfies Norm" in captured


def test_box_lift_ready_resolves_two_actions(ewhr_world):
    """Box_Lift_Ready_Sit triggers both Engage_Wheel_Brakes and Close_Gripper_Motor."""
    sit = ewhr_world.search_one(iri="*Box_Lift_Ready_Sit")
    assert sit is not None

    chains = resolve_chains_sparql(ewhr_world, sit, debug_fn=None)
    action_names = sorted(c.action.name for c in chains)
    assert action_names == ["Close_Gripper_Motor", "Engage_Wheel_Brakes"]
    assert all(c.norm_ok and c.plan.name == "Stable_Lift_Plan" for c in chains)


def test_human_proximity_resolves_yield_norm(ewhr_world, capsys):
    """Human_Proximity_Sit resolves cleanly with no missing-hop debug line."""
    sit = ewhr_world.search_one(iri="*Human_Proximity_Sit")
    assert sit is not None

    chains = resolve_chains_sparql(ewhr_world, sit)
    assert len(chains) == 1
    c = chains[0]
    assert c.action.name == "Set_Motor_Velocity_0.5"
    assert c.plan_action.name == "Reduce_Speed_Instruction"
    assert c.plan.name == "Safe_Passage_Plan"
    assert [n.name for n in c.norms] == ["Yield_To_Human_Norm"]
    assert c.norm_ok is True
    assert capsys.readouterr().out == ""


# ---------------------------------------------------------------------------
# Synthetic isolated-world edge-case tests
# ---------------------------------------------------------------------------

def _build_synthetic_world():
    w = owlready2.World()
    ewhr = w.get_ontology("file://ewhr#")
    nep = w.get_ontology("file://nep#")

    with ewhr:
        class Situation(owlready2.Thing):
            pass

        class AgentAction(owlready2.Thing):
            pass

        class PlanAction(owlready2.Thing):
            pass

        class AgentPlan(owlready2.Thing):
            pass

        class has_precondition(owlready2.ObjectProperty):
            domain = [AgentAction]
            range = [Situation]

    with nep:
        class Norm(owlready2.Thing):
            pass

        class NormState(owlready2.Thing):
            pass

        class is_implemented_by(owlready2.ObjectProperty):
            domain = [PlanAction]
            range = [AgentAction]

        class contains(owlready2.ObjectProperty):
            domain = [AgentPlan]
            range = [PlanAction]

        class satisfies(owlready2.ObjectProperty):
            domain = [AgentPlan]
            range = [Norm]

        class state(owlready2.ObjectProperty):
            domain = [Norm]
            range = [NormState]

    return w, ewhr, nep


def test_edge_missing_plan_action_and_missing_plan():
    w, ewhr, _ = _build_synthetic_world()
    logs = []

    with ewhr:
        sit_no_pa = ewhr.Situation("Sit_No_PA")
        act_no_pa = ewhr.AgentAction("Act_No_PA", has_precondition=[sit_no_pa])

        sit_no_plan = ewhr.Situation("Sit_No_Plan")
        act_no_plan = ewhr.AgentAction("Act_No_Plan", has_precondition=[sit_no_plan])
        pa_orphan = ewhr.PlanAction("PA_Orphan", is_implemented_by=[act_no_plan])

        sit_empty = ewhr.Situation("Sit_Empty")

    c1 = resolve_chains_sparql(w, sit_no_pa, debug_fn=logs.append)
    assert len(c1) == 1
    assert c1[0].action == act_no_pa
    assert c1[0].plan_action is None
    assert c1[0].plan is None
    assert c1[0].norm_ok is False
    assert any("missing nep:is_implemented_by PlanAction" in m for m in logs)

    logs.clear()
    c2 = resolve_chains_sparql(w, sit_no_plan, debug_fn=logs.append)
    assert len(c2) == 1
    assert c2[0].action == act_no_plan
    assert c2[0].plan_action == pa_orphan
    assert c2[0].plan is None
    assert c2[0].norm_ok is False
    assert any("missing nep:contains AgentPlan" in m for m in logs)

    assert resolve_chains_sparql(w, sit_empty, debug_fn=logs.append) == []
    assert resolve_chains_sparql(w, None, debug_fn=logs.append) == []


def test_edge_inactive_and_multi_norm_plans():
    w, ewhr, nep = _build_synthetic_world()

    with nep:
        activated = nep.NormState("activated")
        suspended = nep.NormState("suspended")
        norm_off = nep.Norm("Norm_Suspended", state=[suspended])
        norm_on = nep.Norm("Norm_Activated", state=[activated])
        norm_no_state = nep.Norm("Norm_No_State")

    with ewhr:
        sit_blocked = ewhr.Situation("Sit_Blocked")
        act_blocked = ewhr.AgentAction("Act_Blocked", has_precondition=[sit_blocked])
        pa_blocked = ewhr.PlanAction("PA_Blocked", is_implemented_by=[act_blocked])
        ewhr.AgentPlan("Plan_Blocked", contains=[pa_blocked], satisfies=[norm_off])

        sit_multi = ewhr.Situation("Sit_Multi")
        act_multi = ewhr.AgentAction("Act_Multi", has_precondition=[sit_multi])
        pa_multi = ewhr.PlanAction("PA_Multi", is_implemented_by=[act_multi])
        ewhr.AgentPlan("Plan_Multi", contains=[pa_multi], satisfies=[norm_off, norm_on])

        sit_no_state = ewhr.Situation("Sit_No_State")
        act_no_state = ewhr.AgentAction("Act_No_State", has_precondition=[sit_no_state])
        pa_no_state = ewhr.PlanAction("PA_No_State", is_implemented_by=[act_no_state])
        ewhr.AgentPlan("Plan_No_State", contains=[pa_no_state], satisfies=[norm_no_state])

    blocked = resolve_chains_sparql(w, sit_blocked, debug_fn=None)
    assert len(blocked) == 1
    assert blocked[0].norm_ok is False
    assert [n.name for n in blocked[0].norms] == ["Norm_Suspended"]

    multi = resolve_chains_sparql(w, sit_multi, debug_fn=None)
    assert len(multi) == 1
    assert multi[0].norm_ok is True
    assert sorted(n.name for n in multi[0].norms) == ["Norm_Activated", "Norm_Suspended"]

    logs = []
    no_state = resolve_chains_sparql(w, sit_no_state, debug_fn=logs.append)
    assert len(no_state) == 1
    assert no_state[0].norm_ok is False
    assert any("missing nep:state" in m for m in logs)


def test_get_and_set_norm_states_sparql(ewhr_world):
    """get_norm_states_sparql reflects runtime set_norm_state mutations immediately."""
    initial = get_norm_states_sparql(ewhr_world)
    assert initial["Yield_To_Human_Norm"] == "activated"
    assert initial["Do_Not_Enter_Restricted_Area_Norm"] == "activated"

    sit = ewhr_world.search_one(iri="*#Human_Proximity_Sit")
    assert sit is not None

    try:
        assert set_norm_state(ewhr_world, "Yield_To_Human_Norm", "suspended") is True
        updated = get_norm_states_sparql(ewhr_world)
        assert updated["Yield_To_Human_Norm"] == "suspended"

        chains = resolve_chains_sparql(ewhr_world, sit, debug_fn=None)
        assert len(chains) == 1
        assert chains[0].norm_ok is False

        assert set_norm_state(ewhr_world, "NonExistent_Norm", "suspended") is False
        assert set_norm_state(ewhr_world, "Yield_To_Human_Norm", "bogus_state") is False
    finally:
        assert set_norm_state(ewhr_world, "Yield_To_Human_Norm", "activated") is True
        assert get_norm_states_sparql(ewhr_world)["Yield_To_Human_Norm"] == "activated"


def test_resolve_action_derogations_and_in_memory_record(ewhr_world):
    """Synthetic OWL Derogation link and in-memory derogation lifecycle work cleanly."""
    w, ewhr, nep = _build_synthetic_world()
    with nep:
        class Derogation(owlready2.Thing):
            pass

        class activates(owlready2.ObjectProperty):
            domain = [ewhr.AgentAction]
            range = [Derogation]

        class temporarily_suspends(owlready2.ObjectProperty):
            domain = [Derogation]
            range = [nep.Norm]

    with ewhr:
        norm = nep.Norm("Test_Norm")
        derog = Derogation("Test_Derog", temporarily_suspends=[norm])
        act = ewhr.AgentAction("Test_Act", activates=[derog])

    pairs = resolve_action_derogations_sparql(w, act)
    assert len(pairs) == 1
    assert pairs[0] == (derog, norm)
    assert resolve_action_derogations_sparql(w, None) == []

    # Verify in-memory derogation record & cleanup on live EWHR world
    rec = record_in_memory_derogation(ewhr_world, "Yield_To_Human_Norm")
    assert rec is not None
    assert ewhr_world.search_one(iri="*#Runtime_Derogation_Yield_To_Human_Norm") is not None
    clear_in_memory_derogation(ewhr_world, "Yield_To_Human_Norm")
    assert ewhr_world.search_one(iri="*#Runtime_Derogation_Yield_To_Human_Norm") is None


def test_priority_seeding_and_conflict_resolution_sparql():
    """Verify in-memory priority seeding, dilemma mitigation, and conflicts_with resolution."""
    w, ewhr, nep = _build_synthetic_world()
    with nep:
        activated = nep.NormState("activated")
        suspended = nep.NormState("suspended")
        n_high = nep.Norm("Norm_High", state=[activated])
        n_low = nep.Norm("Norm_Low", state=[activated])
        n_idle = nep.Norm("Norm_Idle", state=[suspended])

        class EthicalDilemma(owlready2.Thing):
            pass

        class DilemmaMitigationPrinciple(owlready2.Thing):
            pass

        class caused_by(owlready2.ObjectProperty):
            domain = [EthicalDilemma]
            range = [nep.Norm]

        class ranks_preferred_norm(owlready2.ObjectProperty):
            domain = [DilemmaMitigationPrinciple]
            range = [nep.Norm]

        class conflicts_with(owlready2.ObjectProperty):
            domain = [nep.Norm]
            range = [nep.Norm]

    # Case 1: EthicalDilemma + DilemmaMitigationPrinciple picks preferred norm
    with ewhr:
        EthicalDilemma("Test_Dilemma", caused_by=[n_high, n_low])
        DilemmaMitigationPrinciple("Prefer_Low", ranks_preferred_norm=[n_low])

    suppressed, resolutions = resolve_norm_conflicts_sparql(w)
    assert suppressed == {"Norm_High"}
    assert resolutions[0]["winner"] == "Norm_Low"
    assert resolutions[0]["via"] == "mitigation_principle"

    # Case 2: Remove mitigation principle -> numeric priority breaks tie; flipping priority flips winner
    owlready2.destroy_entity(ewhr.Prefer_Low)
    with ewhr:
        class Norm(owlready2.Thing):
            pass
    # Seed priorities directly via set_norm_priority
    n_high.is_a.append(ewhr.Norm)
    n_low.is_a.append(ewhr.Norm)
    assert set_norm_priority(w, "Norm_High", 90) is True
    assert set_norm_priority(w, "Norm_Low", 50) is True
    assert get_norm_priorities_sparql(w) == {"Norm_High": 90, "Norm_Low": 50}

    suppressed, resolutions = resolve_norm_conflicts_sparql(w)
    assert suppressed == {"Norm_Low"}
    assert resolutions[0]["winner"] == "Norm_High"
    assert resolutions[0]["via"] == "priority"

    assert set_norm_priority(w, "Norm_Low", 120) is True
    suppressed, _ = resolve_norm_conflicts_sparql(w)
    assert suppressed == {"Norm_High"}

    # Case 3: conflicts_with between Norm_Low (activated) and Norm_Idle (suspended) -> no conflict
    n_low.conflicts_with = [n_idle]
    owlready2.destroy_entity(ewhr.Test_Dilemma)
    suppressed, resolutions = resolve_norm_conflicts_sparql(w)
    assert suppressed == set()
    assert resolutions == []

    # Activate Norm_Idle with higher priority -> Norm_Idle wins
    n_idle.is_a.append(ewhr.Norm)
    n_idle.state = [activated]
    assert set_norm_priority(w, "Norm_Idle", 200) is True
    suppressed, resolutions = resolve_norm_conflicts_sparql(w)
    assert suppressed == {"Norm_Low"}
    assert resolutions[0]["source"] == "conflicts_with"
    assert resolutions[0]["winner"] == "Norm_Idle"
