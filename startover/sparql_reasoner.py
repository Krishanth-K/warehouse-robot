"""Standalone SPARQL reasoner for the EWHR ontology.

Replaces the multi-hop linear-scan lookups (`_resolve_agent_actions`,
`_resolve_plan_action`, `_resolve_agent_plan`, `_verify_norm`) with a single
parameterized `owlready2` SPARQL query over the loaded quadstore.
"""

from dataclasses import dataclass, field
from typing import Callable, Dict, List, Optional

import owlready2

VALID_NORM_STATES = (
    "activated",
    "suspended",
    "fulfilled",
    "violated",
    "expired",
    "not_applicable",
)

DEFAULT_NORM_PRIORITIES: Dict[str, int] = {
    "Do_Not_Enter_Restricted_Area_Norm": 100,
    "Yield_To_Human_Norm": 90,
    "Lock_Base_Stability_Norm": 70,
    "Accept_Task_Assignments_Norm": 50,
    "Complete_Task_With_Best_Effort_Norm": 50,
}

_NORM_STATES_SPARQL = """
PREFIX nep: <file://nep#>
SELECT ?norm ?normState WHERE {
    ?norm nep:state ?normState .
}
"""

_NORM_PRIORITIES_SPARQL = """
PREFIX ewhr: <file://ewhr#>
SELECT ?norm ?priority WHERE {
    ?norm ewhr:priority ?priority .
}
"""

_DILEMMA_SPARQL = """
PREFIX nep: <file://nep#>
PREFIX nep0: <file://nep>
SELECT ?dilemma ?norm ?preferred WHERE {
    { ?dilemma a nep:EthicalDilemma . }
    UNION
    { ?dilemma a nep0:EthicalDilemma . }
    { ?dilemma nep:caused_by ?norm . }
    UNION
    { ?dilemma nep0:caused_by ?norm . }
    OPTIONAL {
        { ?principle a nep:DilemmaMitigationPrinciple . }
        UNION
        { ?principle a nep0:DilemmaMitigationPrinciple . }
        { ?principle nep:ranks_preferred_norm ?preferred . }
        UNION
        { ?principle nep0:ranks_preferred_norm ?preferred . }
    }
}
"""

_CONFLICTS_WITH_SPARQL = """
PREFIX nep: <file://nep#>
PREFIX nep0: <file://nep>
SELECT ?n1 ?n2 WHERE {
    { ?n1 nep:conflicts_with ?n2 . }
    UNION
    { ?n1 nep0:conflicts_with ?n2 . }
}
"""

_ACTION_DEROGATION_SPARQL_TEMPLATE = """
PREFIX nep: <file://nep#>
PREFIX nep0: <file://nep>
SELECT ?derog ?norm WHERE {{
    {{ {act_term} nep:activates ?derog . }}
    UNION
    {{ {act_term} nep0:activates ?derog . }}
    {{ ?derog nep:temporarily_suspends ?norm . }}
    UNION
    {{ ?derog nep0:temporarily_suspends ?norm . }}
}}
"""

_CHAIN_SPARQL_TEMPLATE = """
PREFIX ewhr: <file://ewhr#>
PREFIX nep: <file://nep#>
SELECT ?action ?planAction ?agentPlan ?norm ?normState WHERE {{
    ?action ewhr:has_precondition {sit_term} .
    OPTIONAL {{ ?planAction nep:is_implemented_by ?action . }}
    OPTIONAL {{ ?agentPlan nep:contains ?planAction . }}
    OPTIONAL {{ ?agentPlan nep:satisfies ?norm . }}
    OPTIONAL {{ ?norm nep:state ?normState . }}
}}
"""


@dataclass
class ResolvedChain:
    """Result of resolving an AgentAction chain from an active Situation."""

    action: object
    plan_action: Optional[object] = None
    plan: Optional[object] = None
    norms: List[object] = field(default_factory=list)
    norm_ok: bool = True


def _entity_name(entity) -> str:
    """Return an OWL entity's short name or string representation."""
    return getattr(entity, "name", str(entity))


def _state_is_activated(norm_state) -> bool:
    """Check whether a NormState individual or literal represents activation."""
    if norm_state is None:
        return False
    return "activated" in _entity_name(norm_state).lower()


def _query_chains(world, active_sit):
    """Execute the SPARQL chain query for `active_sit` without SQLite binding warnings."""
    sit_iri = getattr(active_sit, "iri", None)
    if isinstance(sit_iri, str) and sit_iri and not any(c in sit_iri for c in "<> \t\r\n"):
        query = _CHAIN_SPARQL_TEMPLATE.format(sit_term=f"<{sit_iri}>")
        return list(world.sparql(query))

    query = _CHAIN_SPARQL_TEMPLATE.format(sit_term="??")
    return list(world.sparql(query, [active_sit]))


def resolve_chains_sparql(
    world,
    active_sit,
    debug_fn: Optional[Callable[[str], None]] = print,
) -> List[ResolvedChain]:
    """Resolve all AgentAction -> PlanAction -> AgentPlan -> Norm chains for a Situation.

    Uses OPTIONAL clauses so incomplete ABox chains and norm-less plans (such as
    `Transport_To_Shelf_Plan`) are preserved rather than silently dropped, while
    emitting a debug message whenever an optional hop is missing (i.e., would
    have been dropped by a strict inner-join SPARQL query).
    """
    if active_sit is None:
        return []

    rows = _query_chains(world, active_sit)
    if not rows:
        return []

    sit_name = _entity_name(active_sit)
    grouped: dict = {}

    for action, plan_action, plan, norm, norm_state in rows:
        if action is None:
            continue

        entry = grouped.get(action)
        if entry is None:
            entry = {
                "chain": ResolvedChain(
                    action=action,
                    plan_action=plan_action,
                    plan=plan,
                    norms=[],
                    norm_ok=False,
                ),
                "has_activated_norm": False,
                "missing_state_norms": set(),
            }
            grouped[action] = entry

        chain = entry["chain"]

        # Preserve first-seen PlanAction / AgentPlan parity with legacy linear scan
        if chain.plan_action is None and plan_action is not None:
            chain.plan_action = plan_action
        if chain.plan is None and plan is not None:
            chain.plan = plan

        # Only aggregate norms belonging to the selected primary plan
        if plan is not None and plan == chain.plan and norm is not None:
            if norm not in chain.norms:
                chain.norms.append(norm)
            if _state_is_activated(norm_state):
                entry["has_activated_norm"] = True
            elif norm_state is None:
                entry["missing_state_norms"].add(norm)

    results: List[ResolvedChain] = []
    for entry in grouped.values():
        chain = entry["chain"]
        action_name = _entity_name(chain.action)

        if chain.plan_action is None:
            if debug_fn:
                debug_fn(
                    f"[SPARQL-DEBUG] Situation={sit_name} Action={action_name}: "
                    "missing nep:is_implemented_by PlanAction "
                    "(strict inner-join SPARQL would drop this row)"
                )
        elif chain.plan is None:
            if debug_fn:
                debug_fn(
                    f"[SPARQL-DEBUG] Situation={sit_name} Action={action_name} "
                    f"PlanAction={_entity_name(chain.plan_action)}: "
                    "missing nep:contains AgentPlan "
                    "(strict inner-join SPARQL would drop this row)"
                )
        elif not chain.norms:
            # Matches legacy _verify_norm(): plans without an explicit Norm default to authorized
            chain.norm_ok = True
            if debug_fn:
                debug_fn(
                    f"[SPARQL-DEBUG] Situation={sit_name} Action={action_name} "
                    f"Plan={_entity_name(chain.plan)}: "
                    "missing nep:satisfies Norm "
                    "(strict inner-join SPARQL would drop this row; defaulting to authorized)"
                )
        else:
            chain.norm_ok = entry["has_activated_norm"]
            if debug_fn and entry["missing_state_norms"]:
                for norm in sorted(entry["missing_state_norms"], key=_entity_name):
                    debug_fn(
                        f"[SPARQL-DEBUG] Situation={sit_name} Action={action_name} "
                        f"Plan={_entity_name(chain.plan)} Norm={_entity_name(norm)}: "
                        "missing nep:state "
                        "(strict inner-join SPARQL would drop this row)"
                    )

        results.append(chain)

    return results


def get_norm_states_sparql(world) -> Dict[str, str]:
    """Query `{norm_name: state_name}` across all norms in `world` via SPARQL."""
    rows = list(world.sparql(_NORM_STATES_SPARQL))
    states: Dict[str, str] = {}
    for norm, norm_state in rows:
        if norm is not None and norm_state is not None:
            states[_entity_name(norm)] = _entity_name(norm_state)
    return states


def set_norm_state(world, norm_name: str, state_name: str) -> bool:
    """Mutate a norm individual's `nep:state` in-memory to `state_name`.

    Returns True if the norm was found and updated, False if `norm_name` or
    `state_name` is invalid.
    """
    normalized_state = state_name.strip().lower()
    if normalized_state not in VALID_NORM_STATES:
        return False

    norm_name = norm_name.strip()
    if not norm_name or any(c in norm_name for c in "*? \t\r\n"):
        return False

    norm = world.search_one(iri=f"*#{norm_name}")
    if norm is None:
        return False

    ewhr_ns = world.get_ontology("file://ewhr#")
    norm_cls = getattr(ewhr_ns, "Norm", None)
    if norm_cls is not None and not isinstance(norm, norm_cls):
        return False

    nep_ns = world.get_ontology("file://nep#")
    state_ind = getattr(nep_ns, normalized_state, None)
    if state_ind is None:
        # `EWHR_integrated_new.owl` declares `file://nep#activated` while other
        # norm_states live under `file://nep` without `#`; materialize lazily.
        with nep_ns:
            state_ind = owlready2.Thing(normalized_state, namespace=nep_ns)

    norm.state = [state_ind]
    return True


def _sparql_rows(world, query: str, params=None) -> list:
    """Execute SPARQL allowing optional/dual-prefix IRIs absent from a world."""
    if params:
        return list(world.sparql(query, params, error_on_undefined_entities=False))
    return list(world.sparql(query, error_on_undefined_entities=False))


def resolve_action_derogations_sparql(world, action) -> List[tuple]:
    """Return `[(derogation, norm), ...]` activated by `action` via `nep:activates`."""
    if action is None:
        return []
    act_iri = getattr(action, "iri", None)
    if isinstance(act_iri, str) and act_iri and not any(c in act_iri for c in "<> \t\r\n"):
        query = _ACTION_DEROGATION_SPARQL_TEMPLATE.format(act_term=f"<{act_iri}>")
        rows = _sparql_rows(world, query)
    else:
        query = _ACTION_DEROGATION_SPARQL_TEMPLATE.format(act_term="??")
        rows = _sparql_rows(world, query, [action])

    seen = set()
    results = []
    for derog, norm in rows:
        if derog is not None and norm is not None and (derog, norm) not in seen:
            seen.add((derog, norm))
            results.append((derog, norm))
    return results


def record_in_memory_derogation(world, norm_name: str, derogation_name: Optional[str] = None):
    """Create/update an in-memory `nep:Derogation` individual linked to `norm_name`."""
    norm = world.search_one(iri=f"*#{norm_name}")
    if norm is None:
        return None

    ewhr_ns = world.get_ontology("file://ewhr#")
    derog_cls = (
        world.search_one(iri="file://nepDerogation")
        or world.search_one(iri="file://nep#Derogation")
    )
    if derog_cls is None:
        nep_ns = world.get_ontology("file://nep#")
        with nep_ns:
            class Derogation(owlready2.Thing):
                pass
            derog_cls = Derogation

    ind_name = derogation_name or f"Runtime_Derogation_{norm_name}"
    temp_susp = (
        world.search_one(iri="file://neptemporarily_suspends")
        or world.search_one(iri="file://nep#temporarily_suspends")
    )
    if temp_susp is None:
        nep_ns = world.get_ontology("file://nep#")
        with nep_ns:
            class temporarily_suspends(owlready2.ObjectProperty):
                pass
            temp_susp = temporarily_suspends

    with ewhr_ns:
        derog = getattr(ewhr_ns, ind_name, None) or derog_cls(ind_name, namespace=ewhr_ns)
        temp_susp[derog] = [norm]
    return derog


def clear_in_memory_derogation(world, norm_name: str, derogation_name: Optional[str] = None) -> None:
    """Remove a runtime in-memory `nep:Derogation` individual for `norm_name`."""
    ewhr_ns = world.get_ontology("file://ewhr#")
    ind_name = derogation_name or f"Runtime_Derogation_{norm_name}"
    derog = getattr(ewhr_ns, ind_name, None)
    if derog is not None:
        temp_susp = (
            world.search_one(iri="file://neptemporarily_suspends")
            or world.search_one(iri="file://nep#temporarily_suspends")
        )
        if temp_susp is not None:
            temp_susp[derog] = []
        owlready2.destroy_entity(derog)


def set_norm_conflict(world, norm_a: str, norm_b: str, active: bool = True) -> bool:
    """Add or remove an in-memory `nep:conflicts_with` RDF triple between two norms."""
    n1 = world.search_one(iri=f"*#{norm_a.strip()}")
    n2 = world.search_one(iri=f"*#{norm_b.strip()}")
    if n1 is None or n2 is None or n1 == n2:
        return False

    prop = (
        world.search_one(iri="file://nepconflicts_with")
        or world.search_one(iri="file://nep#conflicts_with")
    )
    if prop is None:
        nep_ns = world.get_ontology("file://nep#")
        with nep_ns:
            class conflicts_with(owlready2.ObjectProperty):
                pass
            prop = conflicts_with

    current = list(prop[n1])
    if active:
        if n2 not in current:
            prop[n1] = current + [n2]
    else:
        prop[n1] = [x for x in current if x != n2]
    return True


def _ensure_priority_property(world):
    """Ensure `ewhr:priority` DataProperty exists in-memory on `file://ewhr#`."""
    ewhr_ns = world.get_ontology("file://ewhr#")
    prop = getattr(ewhr_ns, "priority", None)
    if prop is None:
        norm_cls = getattr(ewhr_ns, "Norm", None)
        with ewhr_ns:
            class priority(owlready2.DataProperty):
                if norm_cls is not None:
                    domain = [norm_cls]
                range = [int]
            prop = priority
    return ewhr_ns, prop


def ensure_norm_priorities_in_world(
    world,
    default_priorities: Optional[Dict[str, int]] = None,
) -> Dict[str, int]:
    """Seed `ewhr:priority` in-memory on norms missing an explicit OWL priority.

    Returns `{norm_name: int_priority}` as currently stored in `world`.
    """
    weights = default_priorities if default_priorities is not None else DEFAULT_NORM_PRIORITIES
    _ensure_priority_property(world)

    for norm_name in get_norm_states_sparql(world):
        if norm_name not in weights:
            continue
        norm = world.search_one(iri=f"*#{norm_name}")
        if norm is not None and not getattr(norm, "priority", []):
            norm.priority = [int(weights[norm_name])]

    return get_norm_priorities_sparql(world)


def get_norm_priorities_sparql(world) -> Dict[str, int]:
    """Query `{norm_name: priority}` across all norms with `ewhr:priority` via SPARQL."""
    rows = _sparql_rows(world, _NORM_PRIORITIES_SPARQL)
    priorities: Dict[str, int] = {}
    for norm, val in rows:
        if norm is not None and val is not None:
            priorities[_entity_name(norm)] = int(val)
    return priorities


def set_norm_priority(world, norm_name: str, priority_val: int) -> bool:
    """Mutate a norm individual's `ewhr:priority` in-memory."""
    norm_name = norm_name.strip()
    if not norm_name or any(c in norm_name for c in "*? \t\r\n"):
        return False

    norm = world.search_one(iri=f"*#{norm_name}")
    if norm is None:
        return False

    ewhr_ns, _ = _ensure_priority_property(world)
    norm_cls = getattr(ewhr_ns, "Norm", None)
    if norm_cls is not None and not isinstance(norm, norm_cls):
        return False

    norm.priority = [int(priority_val)]
    return True


def _pick_winning_norm(candidates, priorities: Dict[str, int], preferred=None) -> str:
    """Select the winning norm name from `candidates` using mitigation or numeric priority."""
    if preferred:
        for cand in candidates:
            if cand in preferred:
                return cand
    return min(candidates, key=lambda name: (-priorities.get(name, 0), name))


def resolve_norm_conflicts_sparql(
    world,
    norm_states: Optional[Dict[str, str]] = None,
) -> tuple:
    """Resolve active norm conflicts via `EthicalDilemma`, `conflicts_with`, and `ewhr:priority`.

    Returns `(suppressed_norms: set[str], resolutions: list[dict])`.
    """
    states = norm_states if norm_states is not None else get_norm_states_sparql(world)
    active_norms = {
        name for name, st in states.items() if "activated" in st.lower()
    }
    if len(active_norms) < 2:
        return set(), []

    priorities = get_norm_priorities_sparql(world)
    suppressed = set()
    resolutions = []
    resolved_pairs = set()

    # 1. Explicit OWL EthicalDilemma + optional DilemmaMitigationPrinciple
    dilemmas: Dict[str, dict] = {}
    for dilemma, norm, preferred in _sparql_rows(world, _DILEMMA_SPARQL):
        if dilemma is None or norm is None:
            continue
        d_name = _entity_name(dilemma)
        entry = dilemmas.setdefault(d_name, {"causing": set(), "preferred": set()})
        entry["causing"].add(_entity_name(norm))
        if preferred is not None:
            entry["preferred"].add(_entity_name(preferred))

    for d_name in sorted(dilemmas):
        entry = dilemmas[d_name]
        active_causing = sorted(entry["causing"] & active_norms)
        if len(active_causing) < 2:
            continue
        winner = _pick_winning_norm(active_causing, priorities, entry["preferred"])
        losers = [n for n in active_causing if n != winner]
        suppressed.update(losers)
        for i, n1 in enumerate(active_causing):
            for n2 in active_causing[i + 1:]:
                resolved_pairs.add(tuple(sorted((n1, n2))))
        via = "mitigation_principle" if (entry["preferred"] & set(active_causing)) else "priority"
        resolutions.append({
            "source": d_name,
            "conflicting": active_causing,
            "winner": winner,
            "suppressed": losers,
            "via": via,
        })

    # 2. Direct nep:conflicts_with relations between activated norms
    seen_pairs = set()
    for n1, n2 in _sparql_rows(world, _CONFLICTS_WITH_SPARQL):
        if n1 is None or n2 is None:
            continue
        name1, name2 = _entity_name(n1), _entity_name(n2)
        if name1 == name2 or name1 not in active_norms or name2 not in active_norms:
            continue
        pair = tuple(sorted((name1, name2)))
        if pair in resolved_pairs or pair in seen_pairs:
            continue
        seen_pairs.add(pair)

        winner = _pick_winning_norm(list(pair), priorities)
        loser = pair[1] if winner == pair[0] else pair[0]
        suppressed.add(loser)
        resolutions.append({
            "source": "conflicts_with",
            "conflicting": list(pair),
            "winner": winner,
            "suppressed": [loser],
            "via": "priority",
        })

    return suppressed, resolutions
