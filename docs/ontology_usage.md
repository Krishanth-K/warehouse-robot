# How the robot uses the ontology (research demo view)

Written 2026-12-10 (ROADMAP Phases 4, 6, 7, 8, 9, 12, 13, 15). This page lists
every ontology term the running code reads or writes, what it means at runtime,
and where it is implemented. The ontology is the single source of truth: adding
a norm, a situation, a derogation or a dilemma is an OWL edit plus `make ontology`
and, for a new action, one entry in `dispatch_table`.

## 1. Reading order

| Layer | Module | Ontology role |
|---|---|---|
| L1 recognise | `situation_node.py` | reads geometry (`ewhr:x_m`, `ewhr:y_m`, `ewhr:boundary`, `ewhr:proximity_radius_m`, `TaskAssignment`) and publishes Situation names |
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
| `Norm ewhr:fulfilled_by Fact` | fact holds → `fulfilled`; episode ends without it → `expired` |
| no `fulfilled_by` (compliance norm) | episode ends without violation → `fulfilled` |
| robot breaks it (pose inside `restricts_area`, speed above `speed_cap_mps`) | `violated` (stays visible until the next episode) |
| an active `nep:Derogation` `temporarily_suspends` it | `suspended` |
| none of the above | `not_applicable` |

The states are written back into the OWL graph (`nep:state`, functional), so the
SPARQL gate and any external query see the same truth.

### Deontic types with real effect (Phases 6 and 7)
| Type | Ontology data | Effect (L3) |
|---|---|---|
| `Obligation` + `ewhr:speed_cap_mps` | `Yield_To_Human_Norm` 0.08 m/s | `/speed_limit` (`nav2_msgs/SpeedLimit`) = lowest active cap, else `PR2_001 ewhr:nominal_speed_mps` (0.22) |
| `Prohibition` + `ewhr:restricts_area` | `Do_Not_Enter_Restricted_Area_Norm` → `Maintenance_1` | Nav2 **keepout filter ON** (both costmaps); `/ontology_veto` while the plan still crosses the area |
| `Permission` | `Accept_Task_Assignments_Norm`, `Complete_Task_With_Best_Effort_Norm` | allows dispatch of the plans that satisfy it (the gate) |

### Derogation (Phase 7)
`Maintenance_Access_Derogation nep:temporarily_suspends Do_Not_Enter_Restricted_Area_Norm`,
`ewhr:max_duration_sec 180`. `Request_Maintenance_Access nep:activates` it,
`Exit_Restricted_Zone nep:deactivates` it (the old code never used `deactivates`
and re-instated the norm on the same cycle; both are fixed).
Authorisation (Phase 15): `Supervisor_Role a nep:AgentRole; nep:assigned_to Supervisor_A;
ewhr:authorizes Maintenance_Access_Derogation`. The activating action is blocked
unless an agent enacting an authorising role sent `/ontology/authorize` in the
last 60 s; the robot then asks for authorisation on `/ontology/requests`.

### EthicalDilemma (Phase 8)
`Urgent_Delivery_Dilemma a nep:EthicalDilemma, ewhr:Situation;
nep:caused_by Yield_To_Human_Norm, Deliver_Urgent_Order_Norm;
ewhr:resolved_by Maintenance_Access_Derogation; nep:succeeds Escalation_Required_Sit;
ewhr:timeout_sec 15`.
`Double_Effect_Principle a nep:DilemmaMitigationPrinciple;
nep:ranks_preferred_norm Yield_To_Human_Norm; ewhr:resolves_dilemma Urgent_Delivery_Dilemma`
(the range of `ranks_preferred_norm` was fixed to `nep:Norm`; the principle is
joined to *its* dilemma, the old bug applied every principle to every dilemma).
Runtime: recognised when both `caused_by` norms are `activated`; added to the
active situations; the preferred norm's effect wins; after `timeout_sec` the
successor `Escalation_Required_Sit` holds and `Request_Supervisor_Override` fires.

### Explanation (Phase 9)
Every dispatch, block, norm change, derogation and dilemma creates an in-memory
`nep:Explanation` (and for actions a `nep:ActionRationale nep:logically_justifies <PlanAction>`),
with the sentence as `rdfs:comment`, also published on `/ontology/explanation`.
"Ask why" (`/ontology/ask`, or the UI button) is a `nep:Query` answered by a
`nep:Answer nep:is_response_to` it. Sentences cite the ethical grounding:
`nep:accommodates <EthicalPrinciple>`, `nep:is_prescribed_by Deontological_Ethics`.

### World model and task (Phases 12 and 15)
`Order_101_Fetch_Box a nep:TaskAssignment; ewhr:starts_from Base_Station;
ewhr:pickup_from Shelf_A; ewhr:deliver_to Line_B`. Goal coordinates come from
those individuals (`ewhr:x_m`, `ewhr:y_m`), and the restricted polygon from
`Maintenance_1 ewhr:boundary`. `config/robot_coords.yaml` is only a fallback;
`config/site_overrides.yaml` (optional) calibrates a real site without editing OWL.

## 3. Not (yet) used, on purpose
- NEP upper classes kept for alignment (see [tbox_cleanup.md](tbox_cleanup.md)).
- Top-down plan selection via `SituationPlanRepertoire`/`includes`: the M0 data is
  kept consistent (new plans are added to `Warehouse_Plan_Repetoire`) but the
  runtime uses the bottom-up `has_precondition` route. See ideas doc.
- An OWL reasoner (HermiT/Pellet): not run at runtime; SPARQL over asserted triples
  is enough and predictable at 1 Hz.
