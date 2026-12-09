"""Standalone SPARQL reasoner for the EWHR ontology.

Resolves the Situation -> AgentAction -> PlanAction -> AgentPlan -> Norm chain
with a single parameterized `owlready2` SPARQL query over the loaded quadstore,
and provides helpers for reading/mutating norm states and derogations.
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

_NORM_STATES_SPARQL = """
PREFIX nep: <file://nep#>
SELECT ?norm ?normState WHERE {
    ?norm nep:state ?normState .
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

        # Preserve first-seen PlanAction / AgentPlan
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
            # Plans without an explicit Norm default to authorized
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


# Situations the recognizer may publish that M0 does not (yet) define. They are
# created in memory only, so no ontology file is edited (ROADMAP rule R1).
RUNTIME_SITUATIONS = ("Maintenance_In_Progress_Sit",)


def ensure_runtime_situation(world, name: str):
    """Return the Situation individual `name`, creating it in memory if it is a known runtime situation."""
    existing = world.search_one(iri=f"*#{name}")
    if existing is not None or name not in RUNTIME_SITUATIONS:
        return existing
    ewhr_ns = world.get_ontology("file://ewhr#")
    situation_cls = getattr(ewhr_ns, "Situation", None)
    if situation_cls is None:
        return None
    with ewhr_ns:
        return situation_cls(name, namespace=ewhr_ns)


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
