"""Standalone SPARQL reasoner for the EWHR ontology.

Replaces the multi-hop linear-scan lookups (`_resolve_agent_actions`,
`_resolve_plan_action`, `_resolve_agent_plan`, `_verify_norm`) with a single
parameterized `owlready2` SPARQL query over the loaded quadstore.
"""

from dataclasses import dataclass, field
from typing import Callable, List, Optional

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
