# TBox cleanup (Phase 3) and why most of NEP stays

> **Superseded 2026-12-10:** the original TBox and M0 were restored in `ontology/`
> (only the `nep` prefix fix kept). The cleaned-up files described below live on in
> `ontology/working/` until the code is aligned with the original TBox. See
> `ontology/working/README.md`.

## Done
- **SWRL rules removed** from `ERAS-NEP-owl-manchester-axioms.owl` (7 rules plus the
  commented `sqwrl` prefix lines, also in TLO). They never ran: the code never calls
  `sync_reasoner`. The derogation rule they encoded is implemented in Python.
- **Namespace unified:** `Prefix: nep: <file://nep>` became `<file://nep#>` in the NEP,
  EWHR and TLO TBox files, matching M0. Every NEP term now has one IRI
  (`file://nep#X`). The code no longer needs the `nep0:` UNION queries or the
  `file://nepDerogation` fallbacks.
  - Side effect handled: owlready2 now sees that `nep:state` is a
    `FunctionalProperty`, so `set_norm_state` assigns a single value.
- **Unused EWHR terms removed** (no reference in M0, code or a planned phase):
  `ewhr:has_action_goal`, `ewhr:activated_by`, `ewhr:has_postcondition`,
  `ewhr:Forklift`.
- **M0-referenced EWHR terms** (`timeout_sec`, `maintains_speed_cap`, `is_active`,
  `name`, `situation_type*`) are handled together with their M0 triples in Phase 4.

## Why the NEP upper ontology is not pruned
The roadmap listed NEP candidates "to verify first". After verifying, they stay:

1. NEP is the research framework the demo is meant to *showcase* (its header says
   "40 NEP concepts / 52 relationships"). Pruning it would make the project's
   ontology diverge from the published model the research presents.
2. Several "unused" terms now have a planned use (rule 4 of Phase 3):
   - `EthicalPrinciple`, `accommodates`: explanations can cite the principle a norm
     accommodates (for example Yield accommodates *nonmaleficence*), Phases 9/15.
   - `Query`, `Answer`, `is_response_to`, `initiates`, `receives`: the "ask why"
     demo (S6) is literally a Query answered by an Explanation.
   - `EthicalTheory`, `is_prescribed_by`, `DeontologicalNorm`: let an explanation
     say which theory a norm comes from; used by the dilemma mitigation (Phase 8).
   - `AgentRole`, `stipulates`, `authorized_by`, `TaskAssignment`, `has_as_goal`:
     supervisor authorisation and mission goals (Phase 15).
3. Unused OWL terms are inert: owlready2 loads them in milliseconds and no query
   touches them. The cost of keeping them is close to zero; the cost of removing
   them is a fork of the research ontology.

Revisit only if the ontology owner wants a trimmed "demo profile" of NEP.
