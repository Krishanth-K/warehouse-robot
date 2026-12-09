"""Pure tests for the generic norm lifecycle rule (no ROS, no ontology)."""

import os
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from startover.norm_lifecycle import NormLifecycle  # noqa: E402

SPECS = {
    "Obl": {"involved": {"S"}, "fulfilled_by": {"F"}},
    "Pro": {"involved": {"Z"}, "fulfilled_by": set()},
}


def test_expired_when_fulfilment_fact_never_arrives():
    lc = NormLifecycle(SPECS)
    lc.update({"S"}, set(), set())
    assert lc.states["Obl"] == "activated"
    lc.update(set(), set(), set())
    assert lc.states["Obl"] == "expired"


def test_fulfilled_by_fact_during_episode():
    lc = NormLifecycle(SPECS)
    lc.update({"S"}, set(), set())
    lc.update({"S"}, {"F"}, set())
    assert lc.states["Obl"] == "fulfilled"


def test_compliance_norm_violated_then_new_episode_reactivates():
    lc = NormLifecycle(SPECS)
    lc.update({"Z"}, set(), set(), violations={"Pro"})
    assert lc.states["Pro"] == "violated"
    lc.update(set(), set(), set())
    assert lc.states["Pro"] == "violated"
    lc.update({"Z"}, set(), set())
    assert lc.states["Pro"] == "activated"


def test_suspension_wins_and_suppresses_violation():
    lc = NormLifecycle(SPECS)
    changes = lc.update({"Z"}, set(), {"Pro"}, violations={"Pro"})
    assert lc.states["Pro"] == "suspended"
    assert ("Pro", "not_applicable", "suspended", "derogation active") in changes
    lc.update({"Z"}, set(), set())
    assert lc.states["Pro"] == "activated"
