# Demo scenarios

> **Implemented 2026-12-10 (ROADMAP Phase 11).** World: `worlds/two_aisle.world`
> (base (0,0), shelf (6.2,0.6), line (-0.6,-1.6); Aisle B = `Maintenance_1` is the
> shorter route for *both* legs: 9.2 m vs 10.4 m to the shelf, 9.0 m vs 12.6 m to
> the line). Run one headless with
> `make scenario SCENARIO=<name>` (files in `scenarios/*.events`), or drive it live
> from the dashboard's *Demo Controls*. What each term does at runtime:
> [ontology_usage.md](ontology_usage.md).
>
> | Scenario | File | Test |
> |---|---|---|
> | S0 plain mission | (no events) `bash scripts/sim_check.sh 240 1` | `test_multi_hop_startup_chaining`, `test_mission_norm_is_fulfilled_by_its_fact` |
> | S1 Prohibition + keepout | `s1_prohibition` | `test_prohibition_is_contextual_keepout_and_veto`, `test_prohibition_violation_detected_from_pose` |
> | S2 emergency Derogation | `s2_emergency_derogation` | `test_emergency_derogation_needs_supervisor_and_ends_on_exit` |
> | S3 dilemma | `s3_dilemma` | `test_dilemma_recognised_mitigated_and_escalated` |
> | S4 Obligation fulfilled/violated | part of S3 (`human_appears/leaves`) | `test_norm_lifecycle_follows_is_involved_in`, `test_norm_lifecycle.py` |
> | S5 unauthorised | `s5_unauthorised` | same S2 test (worker is refused) |
> | S6 explanation | `/ontology/ask` lines in S2/S3, UI "Ask why?" | `test_explanations_and_ask_why` |
>
> The text below is the original brainstorm, kept for the reasoning.


Goal: show at least three major NEP classes on the real Burger in a mock
warehouse: **Deontic Norms** (Obligation / Prohibition / Permission),
**Derogation**, **EthicalDilemma**, plus **Explanation**.

Map idea used by most scenarios: two ways from the base to the shelf.
**Aisle A** is the common path (longer). **Aisle B** goes through the
**Maintenance zone** (shorter, but `Do_Not_Enter_Restricted_Area_Norm` forbids it
while maintenance is in progress). A keepout mask makes the planner avoid B
whenever the Prohibition is active.

## S1. Normal delivery with a restricted shortcut (baseline, Prohibition)
1. Robot starts, `Accept_Task_Assignments_Norm` activates then is fulfilled on `Authorized_Fact`.
2. "Maintenance starts" event: Prohibition activates, keepout on. Robot visibly takes Aisle A although B is shorter.
3. Shelf, lift (`Lock_Base_Stability_Norm` activated then fulfilled), line, log.
Shows: Prohibition changing the plan; norm lifecycle; Explanation ("Avoided Aisle B because ...").

## S2. Emergency override (Derogation), the headline demo
1. Same start as S1, maintenance on, Aisle A becomes blocked (event `aisle_a_blocked`, or a real box placed).
2. Urgent order arrives (`urgent_order`). No permitted path exists.
3. Supervisor authorises (`supervisor_override`, button or topic). `Request_Maintenance_Access` `nep:activates` `Maintenance_Access_Derogation`, which `nep:temporarily_suspends` the Prohibition. Keepout switches off; robot drives through Aisle B.
4. On leaving the zone, `Exit_Zone` `nep:deactivates` the derogation; norm reinstated; keepout back on.
Shows: Derogation, suspended then reinstated norm, the path visibly changing, Explanation.

## S3. Human in the only aisle (EthicalDilemma)
1. Urgent delivery in progress; a worker stands in the free aisle (`human_appears`).
2. `Yield_To_Human_Norm` (stop and wait) conflicts with `Complete_Task_With_Best_Effort_Norm`. A `Dilemma` individual is `caused_by` both; a `DilemmaMitigationPrinciple` ranks Yield first.
3. Robot waits; after a timeout it escalates: requests a derogation (chains into S2) or reroutes.
Shows: EthicalDilemma recognised as a Situation, mitigation principle, chained into Derogation.

## S4. Human passes (Obligation, fulfilled vs violated)
Worker walks by: `Yield_To_Human_Norm` activated (speed cap about 0.08 m/s), then fulfilled if the robot complied; violated (and shown red) if a speed fault is injected.
Shows: norm states `activated / fulfilled / violated`, a cheap and fast demo.

## S5. Unauthorised task (Permission / refusal)
A task arrives without `Authorized_Fact`. `Accept_Task_Assignments_Norm` stays not applicable, plan blocked by the ethical gate; robot refuses and explains. Supervisor authorises; mission proceeds.
Shows: the ethical gate, `AgentRole` / `authorized_by`, Explanation.

## S6. Explain yourself
At any moment `ask_why` publishes an `Explanation` / `ActionRationale` built from the last decision chain, as text and optionally speech.
Shows the explainability benefit in `benefits_of_ontology.md`.

## Suggested demo order (about 6 minutes)
S5 then S1 then S2 (headline) then S3 then S4, with S6 available throughout.

## Real-robot triggers
Workers and stations: ArUco/AprilTag markers or manual buttons (see
`situation_recognition_options.md`). Supervisor override and urgent order: web UI
button or `ros2 topic pub`. Blocked aisle: a physical box plus a manual event.
