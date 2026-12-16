"""Model checks for the EWHR ontology (ideas doc #5 and #6).

- HermiT finds the integrated ontology consistent (skipped without Java).
- 'Lint' rules the runtime relies on, as SPARQL: every norm has a deontic type
  and an initial state and is involved in some situation; every derogation
  suspends a norm and has a maximum duration; every dilemma has two causes and
  a mitigation principle; every plan in the repertoire is satisfied by a norm.
"""

import os
import shutil
import sys

import pytest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from startover.venv_utils import ensure_venv_site_packages  # noqa: E402

ensure_venv_site_packages()
import owlready2  # noqa: E402

from startover.load_ontology import load_ewhr_world  # noqa: E402
from startover.world_model import (  # noqa: E402
    get_derogation_specs,
    get_dilemma_specs,
    get_norm_specs,
    robot_plan_repertoire,
)

P = "PREFIX ewhr: <file://ewhr#>\nPREFIX nep: <file://nep#>\n"


@pytest.fixture(scope="module")
def world():
    return load_ewhr_world(owlready2.World())


@pytest.mark.skipif(shutil.which("java") is None, reason="HermiT needs Java")
def test_integrated_ontology_is_consistent(world):
    owlready2.sync_reasoner_hermit(world, infer_property_values=False, debug=0)
    assert list(world.inconsistent_classes()) == []


def test_every_norm_is_usable_by_the_lifecycle(world):
    specs = get_norm_specs(world)
    assert len(specs) >= 6
    for name, spec in specs.items():
        assert spec["deontic"] in ("Obligation", "Prohibition", "Permission"), name
        assert spec["involved"], f"{name} has no nep:is_involved_in situation"
        assert spec["principles"], f"{name} accommodates no EthicalPrinciple"


def test_derogations_and_dilemmas_are_complete(world):
    for name, d in get_derogation_specs(world).items():
        assert d["suspends"], name
        assert d["max_duration"] and d["max_duration"] > 0, name
        assert d["authorized_agents"], f"{name}: no AgentRole authorizes it"
    for name, d in get_dilemma_specs(world).items():
        assert len(d["caused_by"]) == 2, name
        assert d["principle"] and d["preferred"], name
        assert set(d["preferred"]) <= d["caused_by"], name


def test_every_repertoire_plan_satisfies_a_norm(world):
    plans = robot_plan_repertoire(world)
    satisfied = {p.name for p, _ in world.sparql(P + "SELECT ?p ?n WHERE { ?p nep:satisfies ?n . }")}
    assert plans and plans <= satisfied, plans - satisfied


def test_site_overrides_calibrate_geometry_without_editing_owl(world):
    from startover.world_model import load_world_model
    wm = load_world_model(world, overrides={
        "Shelf_A": {"x": 2.5, "y": 0.4, "radius": 0.5},
        "Maintenance_1": {"boundary": "1.0,-1.5 2.0,-1.5 2.0,-0.6 1.0,-0.6"},
    })
    assert wm["places"]["Shelf_A"] == {"x": 2.5, "y": 0.4, "radius": 0.5}
    assert wm["areas"]["Maintenance_1"]["boundary"][0] == (1.0, -1.5)
    assert wm["areas"]["Maintenance_1"]["area_type"] == "restricted_area"
    assert load_world_model(world, overrides={})["places"]["Shelf_A"]["x"] == 6.2


def test_relations_derived_from_original_tbox_terms(world):
    """Relations the code derives instead of using extra ontology terms."""
    norms = get_norm_specs(world)
    assert norms["Accept_Task_Assignments_Norm"]["fulfilment_facts"] == {"Authorized_Fact", "System_Healthy_Fact"}
    assert norms["Lock_Base_Stability_Norm"]["fulfilment_facts"] == {"Box_X_Is_Held_Fact"}
    # Compliance norms: no fact to establish in their own situations.
    assert norms["Yield_To_Human_Norm"]["fulfilment_facts"] == set()
    assert norms["Do_Not_Enter_Restricted_Area_Norm"]["fulfilment_facts"] == set()
    assert norms["Deliver_Urgent_Order_Norm"]["fulfilment_facts"] == set()
    assert norms["Do_Not_Enter_Restricted_Area_Norm"]["restricted_areas"] == ["Maintenance_1"]
    assert norms["Yield_To_Human_Norm"]["restricted_areas"] == []

    der = get_derogation_specs(world)["Maintenance_Access_Derogation"]
    assert der["authorized_agents"] == {"Supervisor_A": "Supervisor_Role"}  # via nep:stipulates

    dil = get_dilemma_specs(world)["Urgent_Delivery_Dilemma"]
    assert dil["principle"] == "Double_Effect_Principle"
    assert dil["preferred"] == ["Yield_To_Human_Norm"]
    assert dil["resolved_by"] == {"Maintenance_Access_Derogation"}


def test_ontology_uses_no_terms_outside_the_original_tbox():
    """The working M0 declares no ewhr/nep/tlo term the original TBox lacks, and working/ has no TBox copy."""
    import re
    onto = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "ontology")
    decl = re.compile(r"^\s*(?:Class|ObjectProperty|DataProperty|AnnotationProperty|Datatype|DataType):\s*((?:nep|ewhr|tlo):\w+)", re.M)

    def declared(folder, names):
        out = set()
        for n in names:
            with open(os.path.join(folder, n), encoding="utf-8") as f:
                out |= set(decl.findall(f.read()))
        return out

    tbox = ["ERAS-TLO-owl-manchester-axioms.owl", "ERAS-NEP-owl-manchester-axioms.owl",
            "ERAS-EWHR-owl-manchester-axioms2.owl"]
    original = declared(onto, tbox)
    working = os.path.join(onto, "working")
    assert sorted(os.listdir(working)) == ["ERAS-EWHR-M0-instance-model.owl", "README.md", "catalog-v001.xml"], "working/ must hold no TBox copy"
    extra = declared(working, ["ERAS-EWHR-M0-instance-model.owl"]) - original
    assert not extra, f"terms not in the original TBox: {sorted(extra)}"

