# Norm Derogation & Priority — Findings, Decisions, and M0 Migration Reminder

> **STATUS (2026-12-09): PARTLY SUPERSEDED.** Runtime priorities (`ewhr:priority`, `/set_norm_priority`, `ensure_norm_priorities_in_world`) and all conflict-resolution code were removed in Phase 1 of [ROADMAP.md](ROADMAP.md) and will be redesigned in Phase 8. The **M0 migration checklist below is NOT approved** and is superseded by ROADMAP rule R1 (M0 is frozen without explicit per-change permission). The derogation parts (`/derogate_norm`, in-memory derogation, reinstatement) are still current.

> **Branch:** `krish`  
> **Scope:** Runtime & in-memory OWL support for norm derogation (`Phase 3`) and norm priority / conflict resolution (`Phase 4`) in [startover/sparql_reasoner.py](../startover/sparql_reasoner.py) and [startover/ontology_node.py](../startover/ontology_node.py).

---

> [!IMPORTANT]
> ## M0 Migration Reminder Checklist (To Do After End-to-End Verification)
>
> Currently, **priority weights and derogation/conflict instances are initialized in-memory in `default_world` at runtime** rather than stored in the static `.owl` files. Once simulation verification passes, migrate them into the ontology using these steps:
>
> - [ ] Declare `DataProperty: ewhr:priority` (`Domain: ewhr:Norm`, `Range: xsd:integer`) in [ontology/ERAS-EWHR-owl-manchester-axioms2.owl](../ontology/ERAS-EWHR-owl-manchester-axioms2.owl).
> - [ ] Add `ewhr:priority "..."^^xsd:integer` facts to each norm (`Do_Not_Enter_Restricted_Area_Norm`, `Yield_To_Human_Norm`, `Lock_Base_Stability_Norm`, `Accept_Task_Assignments_Norm`, `Complete_Task_With_Best_Effort_Norm`) in [ontology/ERAS-EWHR-M0-instance-model.owl](../ontology/ERAS-EWHR-M0-instance-model.owl).
> - [ ] Add any static `nep:Derogation` (`nep:activates`, `nep:temporarily_suspends`), `nep:conflicts_with`, `nep:EthicalDilemma`, and `nep:DilemmaMitigationPrinciple` individuals to [ontology/ERAS-EWHR-M0-instance-model.owl](../ontology/ERAS-EWHR-M0-instance-model.owl).
> - [ ] Run `make ontology` to regenerate [ontology/EWHR_integrated_new.owl](../ontology/EWHR_integrated_new.owl).
> - [ ] Remove the `TODO(M0-MIGRATION)` runtime priority bootstrap in [startover/ontology_node.py](../startover/ontology_node.py) (keep `/derogate_norm` and `/set_norm_priority` if live runtime overrides remain desired).

---

## 1. Context & Problem

1. **Missing M0 Instances & Priority Property**:
   - The M1 NEP ontology ([ERAS-NEP-owl-manchester-axioms.owl](../ontology/ERAS-NEP-owl-manchester-axioms.owl)) defines classes and properties for `Derogation` (`nep:temporarily_suspends`, `nep:activates`) and conflict resolution (`nep:EthicalDilemma`, `nep:caused_by`, `nep:conflicts_with`, `nep:DilemmaMitigationPrinciple`, `nep:ranks_preferred_norm`).
   - However, the live M0 instance file ([ERAS-EWHR-M0-instance-model.owl](../ontology/ERAS-EWHR-M0-instance-model.owl)) currently contains **zero** `Derogation`, `EthicalDilemma`, `conflicts_with`, or `DilemmaMitigationPrinciple` individuals, and **neither M1 nor M0 defines a numeric priority weight property** (e.g., `ewhr:priority`).
2. **NEP Prefix Split in `EWHR_integrated_new.owl`**:
   - TBox classes and properties imported from `ERAS-NEP` use `file://nep<Name>` (without `#`), whereas M0 instances use `file://nep#<Name>`. Any SPARQL queries covering `Derogation` or `EthicalDilemma` must support both `PREFIX nep: <file://nep#>` and `PREFIX nep0: <file://nep>`.

---

## 2. Options Considered

1. **Option 1 — Edit M1/M0 `.owl` files immediately and rebuild `EWHR_integrated_new.owl`**:
   - Cleanest long-term ontology representation, but alters the shared M0/M1 ontology before runtime derogation and priority enforcement have been validated in simulation.
2. **Option 2 — Pure Python dictionaries (bypassing OWL)**:
   - Fast to prototype, but fragments reasoning state outside the `owlready2` quadstore and would require rewriting SPARQL queries later when migrating to M0.
3. **Option 3 — Runtime + In-Memory OWL Seeding in `default_world` (Chosen)**:
   - Keep `ERAS-EWHR-M0-instance-model.owl` and M1 `.owl` files untouched for now.
   - Define `ewhr:priority` and seed initial norm weights in-memory inside `default_world` at `OntologyNode` startup (`TODO(M0-MIGRATION)`), and mutate `norm.state`, in-memory `nep:Derogation` individuals, and `ewhr:priority` at runtime via `/derogate_norm` and `/set_norm_priority`.
   - Query everything uniformly via SPARQL in `startover/sparql_reasoner.py`.

---

## 3. Decision & Reasoning

- **Chosen:** **Option 3 (Runtime + In-Memory OWL Seeding)** for both **Derogation** and **Priority Weights**.
- **Reasoning:**
  - Keeps the shared static M0/M1 ontology files clean while we validate timed derogation, reinstatement, and conflict resolution in runtime/tests.
  - Because state and weights still live inside `owlready2`'s `default_world` and are read via SPARQL, moving them into M0/M1 later is a pure ontology edit + `make ontology` + removing the startup bootstrap, with zero architectural rewrite in `sparql_reasoner.py`.
