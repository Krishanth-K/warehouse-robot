# How the robot uses the ontology (research demo view)

Written 2026-12-10 (ROADMAP Phases 4, 6, 7, 8, 9, 12, 13, 15). This page lists
every ontology term the running code reads or writes, what it means at runtime,
and where it is implemented. Adding a norm, a situation, a derogation or a
dilemma is an M0 edit plus `make ontology` and, for a new action, one entry in
`dispatch_table`.

> **Updated 2026-12-10: original TBox terms only.** The code uses only terms
> declared in the original TBox (`ontology/`). Relations the TBox has no term
> for are *derived* from original terms (see section 4), and numbers the TBox
> has no term for (coordinates, speed caps, durations, task route) are in
> `config/world_model.yaml`, keyed by ontology individual names. The test
> `test_ontology_uses_no_terms_outside_the_original_tbox` enforces this.

## 1. Reading order

| Layer | Module | Ontology role |
|---|---|---|
| L1 recognise | `situation_node.py` | reads the places of `The_Warehouse` and their `ewhr:area_type` (coordinates from `config/world_model.yaml`) and publishes Situation names |
| L2 decide | `ontology_node.py` + `world_model.py`, `norm_lifecycle.py`, `sparql_reasoner.py`, `explanation.py` | everything below |
| L3 act | `robot_interface.py`, `cmd_vel_filter_node.py`, Nav2 | no ontology access; receives goals, `/speed_limit`, keepout on/off, veto |

## 2. Terms used, and what they do

### Situations and actions (the reasoning chain)
`Situation ←has_precondition AgentAction ←is_implemented_by PlanAction ←contains AgentPlan →satisfies Norm`.
One SPARQL query per active situation (`resolve_chains_sparql`). An action is
dispatched only if one of its plan's norms is `activated` (**ethical gate**).
`ewhr:establishes` + `ewhr:is_one_shot` give action effects (Facts) and
idempotence; `nep:succeeds` + `ewhr:requires_fact` give the startup chain.

### Norm lifecycle (`nep:state`, Phase 6)
States come from a generic rule (`norm_lifecycle.py`), never hard-coded per norm:

| Input from the ontology | Effect |
|---|---|
| `Norm nep:is_involved_in Situation` | while the situation holds, the norm is `activated` (an *episode*) |
| fulfilment facts (derived, section 4) | all of them hold → `fulfilled`; episode ends without them → `expired` |
| no fulfilment facts (compliance norm) | episode ends without violation → `fulfilled` |
| robot breaks it (pose inside a restricted area, speed above its cap) | `violated` (stays visible until the next episode) |
| an active `nep:Derogation` `temporarily_suspends` it | `suspended` |
| none of the above | `not_applicable` |

The states are written back into the OWL graph (`nep:state`, functional), so the
SPARQL gate and any external query see the same truth.

### Deontic types with real effect (Phases 6 and 7)
| Type | Ontology data | Effect (L3) |
|---|---|---|
| `Obligation` + speed cap in config | `Yield_To_Human_Norm` 0.08 m/s | `/speed_limit` (`nav2_msgs/SpeedLimit`) = lowest active cap, else `nominal_speed_mps` (0.22) from config |
| `Prohibition` | `Do_Not_Enter_Restricted_Area_Norm` → every area with `ewhr:area_type ewhr:restricted_area` (`Maintenance_1`) | Nav2 **keepout filter ON** (both costmaps); `/ontology_veto` while the plan still crosses the area |
| `Permission` | `Accept_Task_Assignments_Norm`, `Complete_Task_With_Best_Effort_Norm` | allows dispatch of the plans that satisfy it (the gate) |

### Derogation (Phase 7)
`Maintenance_Access_Derogation nep:temporarily_suspends Do_Not_Enter_Restricted_Area_Norm`,
maximum duration 180 s (config). `Request_Maintenance_Access nep:activates` it,
`Exit_Restricted_Zone nep:deactivates` it (the old code never used `deactivates`
and re-instated the norm on the same cycle; both are fixed).
Authorisation (Phase 15): `Supervisor_Role a nep:AgentRole; nep:assigned_to Supervisor_A;
nep:stipulates Do_Not_Enter_Restricted_Area_Norm`. A role may authorise a derogation
of a norm it stipulates. The activating action is blocked
unless an agent enacting an authorising role sent `/ontology/authorize` in the
last 60 s; the robot then asks for authorisation on `/ontology/requests`.

### EthicalDilemma (Phase 8)
`Urgent_Delivery_Dilemma a nep:EthicalDilemma, ewhr:Situation;
nep:caused_by Yield_To_Human_Norm, Deliver_Urgent_Order_Norm;
nep:succeeds Escalation_Required_Sit; ewhr:timeout_sec 15`.
`Double_Effect_Principle a nep:DilemmaMitigationPrinciple;
nep:ranks_preferred_norm Urgent_Delivery_Dilemma` (the original range is
`nep:EthicalDilemma`, so the TBox is untouched). The TBox has no term for which
causing norm wins; that is `dilemma_preferred_norm` in `config/world_model.yaml`.
Runtime: recognised when both `caused_by` norms are `activated`; added to the
active situations; the preferred norm is reported in the log, explanation and
telemetry (it does not yet switch off the other norm's effects); the dilemma
ends when a resolving derogation is active or a causing norm is no longer
activated; after `timeout_sec` the successor `Escalation_Required_Sit` holds
and `Request_Supervisor_Override` fires.

### Explanation (Phase 9)
Every dispatch, block, norm change, derogation and dilemma creates an in-memory
`nep:Explanation` (and for actions a `nep:ActionRationale nep:logically_justifies <PlanAction>`),
with the sentence as `rdfs:comment`, also published on `/ontology/explanation`.
"Ask why" (`/ontology/ask`, or the UI button) is a `nep:Query` answered by a
`nep:Answer nep:is_response_to` it. Sentences cite the ethical grounding:
`nep:accommodates <EthicalPrinciple>`, `nep:is_prescribed_by Deontological_Ethics`.

### World model and task (Phases 12 and 15)
`Order_101_Fetch_Box a nep:TaskAssignment; nep:has_as_goal Box_Delivered_Goal`.
Its route (start `Base_Station`, pickup `Shelf_A`, deliver `Line_B`) and all
coordinates are in `config/world_model.yaml`, keyed by these individual names;
entries for names the ontology does not know are ignored. Restricted areas are
the `WarehouseArea` individuals with `ewhr:area_type ewhr:restricted_area`.
`config/robot_coords.yaml` is only a fallback; `config/site_overrides.yaml`
(optional) calibrates a real site.

## 3. Not (yet) used, on purpose
- NEP upper classes kept for alignment (see [tbox_cleanup.md](tbox_cleanup.md)).
- Top-down plan selection via `SituationPlanRepertoire`/`includes`: the M0 data is
  kept consistent (new plans are added to `Warehouse_Plan_Repetoire`) but the
  runtime uses the bottom-up `has_precondition` route. See ideas doc.
- An OWL reasoner (HermiT/Pellet): not run at runtime; SPARQL over asserted triples
  is enough and predictable at 1 Hz.

## 4. Relations derived from original TBox terms

| Needed at runtime | Derived from (`world_model.py`) |
|---|---|
| fulfilment facts of norm N | Facts `ewhr:establishes`-ed by AgentActions that `nep:is_implemented_by` a PlanAction `nep:contains`-ed in a plan that `nep:satisfies` N, where the action's `ewhr:has_precondition` is a situation N `nep:is_involved_in`. All must hold. |
| areas a Prohibition forbids | WarehouseAreas with `ewhr:area_type ewhr:restricted_area` |
| who may authorise derogation D | agents `nep:assigned_to` a role that `nep:stipulates` a norm D `nep:temporarily_suspends` |
| the mitigation principle of dilemma X | the principle that `nep:ranks_preferred_norm` X |
| derogations that resolve dilemma X | those `nep:activates`-d by an action of a plan that `nep:satisfies` a norm X is `nep:caused_by` |

Resulting fulfilment facts on M0: Accept_Task → Authorized_Fact + System_Healthy_Fact;
Complete_Task → Robot_At_Shelf_Fact + Mission_Logged_Fact; Lock_Base_Stability →
Box_X_Is_Held_Fact; Yield, Do_Not_Enter and Deliver_Urgent_Order are compliance norms.
