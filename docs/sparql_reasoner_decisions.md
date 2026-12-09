# SPARQL Reasoner — Findings, Decisions, and Alternatives

> **STATUS (2026-12-09): UPDATED.** The legacy linear-scan path (`use_sparql=False`, `_resolve_agent_actions`, `_resolve_plan_action`, `_resolve_agent_plan`, `_verify_norm`) and the differential test against it were removed in Phase 1 of [ROADMAP.md](ROADMAP.md). The SPARQL reasoner is now the only path; the text below is kept as the historical rationale.

> **Branch:** `krish`  
> **Scope:** Replacing the multi-hop linear-scan graph traversal in `startover/ontology_node.py` (`_resolve_agent_actions`, `_resolve_plan_action`, `_resolve_agent_plan`, `_verify_norm`) with a single SPARQL query.

---

## 1. Context & Problem

In `startover/ontology_node.py`, `reason_cycle()` resolves an active `Situation` through a 5-stage bottom-up ABox walk:

```text
Situation
  ←(ewhr:has_precondition)── AgentAction
  ←(nep:is_implemented_by)── PlanAction
  ←(nep:contains)─────────── AgentPlan
  ──(nep:satisfies)────────▶ Norm ──(nep:state)──▶ NormState
```

Currently, `_resolve_agent_actions()`, `_resolve_plan_action()`, and `_resolve_agent_plan()` each perform `self.world.search(type=...)` and linearly scan individuals in Python per hop, followed by `_verify_norm()` inspecting `satisfies` / `state`.

---

## 2. Verified Codebase & Environment Findings

1. **`rdflib` is not installed in `ros-venv`**:
   - Importing `rdflib` fails with `ModuleNotFoundError: No module named 'rdflib'`.
   - `owlready2` (`0.51`) ships a built-in SQLite-backed SPARQL engine via `world.sparql(...)`, which runs directly against the loaded quadstore with no extra dependencies.
2. **`nep` namespace mismatch in `ontology/EWHR_integrated_new.owl`**:
   - `EWHR_integrated_new.owl` declares `xmlns:nep="file://nep"` (without `#`) alongside `xmlns:nep1="file://nep#"`.
   - Actual ABox triples (`is_implemented_by`, `contains`, `satisfies`, `state`, `succeeds`) use `file://nep#...`.
   - Querying with `PREFIX nep: <file://nep>` returns `None` for `?pa`, `?plan`, `?norm`, and `?normState`; querying with `PREFIX nep: <file://nep#>` resolves all 10 existing chains.
3. **Norm-less plan in the live ABox (`Transport_To_Shelf_Plan`)**:
   - In `EWHR_integrated_new.owl`, `At_Base_Station_Sit` → `Drive_To_Shelf_Coordinates` → `Movement_To` → `Transport_To_Shelf_Plan` has **no** `nep:satisfies` norm (`norm=None`, `normState=None`).
   - In `ontology_node.py`, `_verify_norm()` explicitly defaults to authorized (`True`) when an `AgentPlan` has no linked `Norm`.
   - A strict inner-join SPARQL query (without `OPTIONAL`) silently drops `At_Base_Station_Sit`.

---

## 3. Architecture Decisions & Alternatives

### Decision 1: SPARQL Engine — Use `owlready2` Native SPARQL (`world.sparql`)
- **Chosen:** Use `owlready2`'s built-in `world.sparql(...)` engine for now.
- **Why:** Zero new package dependencies in `ros-venv`, compiles directly to SQLite queries over the already-loaded `default_world`, and avoids converting/syncing an `rdflib` graph.
- **Alternative Considered (Deferred):** `rdflib` via `world.as_rdflib_graph()`. Revisit only if future queries require SPARQL 1.1 features unsupported by `owlready2`'s engine (or if `rdflib` is added to environment dependencies).

### Decision 2: `nep` Prefix — Fix Queries to `PREFIX nep: <file://nep#>`
- **Chosen:** Explicitly bind `PREFIX nep: <file://nep#>` and `PREFIX ewhr: <file://ewhr#>` in SPARQL queries (matching `self.nep_ns = self.world.get_ontology("file://nep#")` in `ontology_node.py`).
- **Alternative Considered (Deferred):** Clean up `xmlns:nep="file://nep"` in the OWL source/merged ontology headers and rebuild `EWHR_integrated_new.owl`. Deferred to keep ontology editing separate from this Python reasoner refactor.

### Decision 3: Missing Hops / Missing Norms — Option A (`OPTIONAL` + Debug Print)
- **Chosen (Option A):** Use `OPTIONAL` blocks for `?planAction`, `?agentPlan`, `?norm`, and `?normState` so neither norm-less plans (`Transport_To_Shelf_Plan`) nor partial ABox chains are silently dropped, **and** emit a debug print/log line whenever any optional hop is `None` (flagging rows that a strict inner-join SPARQL query would have dropped).
- **Why:** Preserves exact runtime parity with `At_Base_Station_Sit` and keeps stage-specific telemetry (`stage=3/4/5`) intact while making missing ABox links visible during debugging.
- **Alternatives Considered (Rejected / Deferred):**
  - *Option B (Strict Inner-Join Query)*: Omit `OPTIONAL` and warn/log when an active situation yields missing/fewer rows. Rejected for now because it blocks `At_Base_Station_Sit` unless the ontology is modified.
  - *Ontology ABox Update*: Add an explicit `Norm` to `Transport_To_Shelf_Plan` in the OWL files. Deferred as a separate ontology modeling task.

### Decision 4: Incremental Migration & Verification
- **Chosen:**
  1. Implement the SPARQL reasoner in a standalone, ROS-independent module (`startover/sparql_reasoner.py`).
  2. Validate it with `pytest` (`test/test_sparql_reasoner.py`) via differential checks against all situations in `EWHR_integrated_new.owl` plus synthetic edge cases.
  3. Only after tests pass, wire it into `startover/ontology_node.py` and verify end-to-end ROS telemetry.

---

## 4. Boundary: What Stays in `OntologyNode`

SPARQL replaces only the static/ABox graph-lookup hops (Stages 2, 3b, 4, and norm retrieval in Stage 5). The following remain in `OntologyNode` because they depend on live ROS/runtime state:
- **Stage 1 (`_resolve_situation`, `_apply_situation_transitions`)**: reads `/active_situation`, tracks `_situation_entry_times`, checks `asserted_facts`, and resets `/speed_limit`.
- **Stage 3a (`_check_one_shot`)**: checks runtime `asserted_facts`, `pending_facts`, and `is_navigating`.
- **Dispatch & Telemetry**: `dispatch_action()`, fact assertion, and `/ontology/decision_telemetry` publishing.
