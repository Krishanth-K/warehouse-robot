"""Standalone tests for startover.sparql_reasoner.

Verifies chain resolution against the real EWHR ontology as well as synthetic
edge cases (missing hops, inactive norms, multiple norms, and inner-join-drop
debug logging).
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
    get_norm_states_sparql,
    record_in_memory_derogation,
    resolve_action_derogations_sparql,
    resolve_chains_sparql,
    set_norm_state,
)


# ---------------------------------------------------------------------------
# Tests against the live EWHR ontology
# ---------------------------------------------------------------------------

@pytest.fixture(scope="module")
def ewhr_world():
    return load_ewhr_world()


def test_at_base_station_plan_is_gated_by_the_mission_norm(ewhr_world):
    """Transport_To_Shelf_Plan now satisfies Complete_Task_With_Best_Effort_Norm (Phase 4):
    the gate follows that norm's runtime state."""
    sit = ewhr_world.search_one(iri="*At_Base_Station_Sit")
    assert sit is not None
    try:
        set_norm_state(ewhr_world, "Complete_Task_With_Best_Effort_Norm", "not_applicable")
        chains = resolve_chains_sparql(ewhr_world, sit, debug_fn=None)
        assert len(chains) == 1
        chain = chains[0]
        assert chain.action.name == "Drive_To_Shelf_Coordinates"
        assert chain.plan_action.name == "Movement_To"
        assert chain.plan.name == "Transport_To_Shelf_Plan"
        assert [n.name for n in chain.norms] == ["Complete_Task_With_Best_Effort_Norm"]
        assert chain.norm_ok is False

        set_norm_state(ewhr_world, "Complete_Task_With_Best_Effort_Norm", "activated")
        assert resolve_chains_sparql(ewhr_world, sit, debug_fn=None)[0].norm_ok is True
    finally:
        set_norm_state(ewhr_world, "Complete_Task_With_Best_Effort_Norm", "not_applicable")


def test_box_lift_ready_resolves_two_actions(ewhr_world):
    """Box_Lift_Ready_Sit triggers both Engage_Wheel_Brakes and Close_Gripper_Motor."""
    sit = ewhr_world.search_one(iri="*Box_Lift_Ready_Sit")
    assert sit is not None
    try:
        set_norm_state(ewhr_world, "Lock_Base_Stability_Norm", "activated")
        chains = resolve_chains_sparql(ewhr_world, sit, debug_fn=None)
        action_names = sorted(c.action.name for c in chains)
        assert action_names == ["Close_Gripper_Motor", "Engage_Wheel_Brakes"]
        assert all(c.norm_ok and c.plan.name == "Stable_Lift_Plan" for c in chains)
    finally:
        set_norm_state(ewhr_world, "Lock_Base_Stability_Norm", "not_applicable")


def test_human_proximity_resolves_yield_norm(ewhr_world, capsys):
    """Human_Proximity_Sit resolves cleanly with no missing-hop debug line."""
    sit = ewhr_world.search_one(iri="*Human_Proximity_Sit")
    assert sit is not None
    try:
        set_norm_state(ewhr_world, "Yield_To_Human_Norm", "activated")
        chains = resolve_chains_sparql(ewhr_world, sit)
        assert len(chains) == 1
        c = chains[0]
        assert c.action.name == "Set_Motor_Velocity_0.5"
        assert c.plan_action.name == "Reduce_Speed_Instruction"
        assert c.plan.name == "Safe_Passage_Plan"
        assert [n.name for n in c.norms] == ["Yield_To_Human_Norm"]
        assert c.norm_ok is True
        assert capsys.readouterr().out == ""
    finally:
        set_norm_state(ewhr_world, "Yield_To_Human_Norm", "not_applicable")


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
    assert set_norm_state(ewhr_world, "Yield_To_Human_Norm", "activated") is True
    initial = get_norm_states_sparql(ewhr_world)
    assert initial["Yield_To_Human_Norm"] == "activated"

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
        assert set_norm_state(ewhr_world, "Yield_To_Human_Norm", "not_applicable") is True
        assert get_norm_states_sparql(ewhr_world)["Yield_To_Human_Norm"] == "not_applicable"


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
