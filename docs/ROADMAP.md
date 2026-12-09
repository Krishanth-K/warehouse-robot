# Ontology-Governed Warehouse Robot: Roadmap & Task File

> **Working base:** `krish2` (merge feature branches into it; tag `phase-2-complete` marks Phases 1 and 2).
>
> **Purpose:** This is the single source of truth for the cleanup and the planned features.
> It collects the owner's instructions, the decisions made so far, the open questions and the
> explanations, with tasks split into phases with checkboxes.
>
> **Created:** 2026-12-09, on branch `krish`
> **Research goal:** Run this stack on a real TurtleBot3 Burger in a mock warehouse, with the
> **ontology governing the robot's actions**. Show at least three major NEP ontology classes
> (target: Deontic Norms, Derogation, EthicalDilemma, plus Explanation as a bonus).

---

## 0. Ground rules (read before every phase)

| # | Rule |
|---|------|
| R1 | **Do NOT edit `ontology/ERAS-EWHR-M0-instance-model.owl` without the owner's explicit permission**, given at the time and for that specific change. Approval of a phase that lists an M0 task is **not** permission. Ask separately and name the exact triples. |
| R2 | **No file changes without the owner's permission.** Work one phase at a time. Present a summary or diff after each phase and wait for approval before starting the next. |
| R3 | Follow `.agents/AGENTS.md`: one branch per feature (`feature/…`, `fix/…`, `refactor/…`, `docs/…`). Never merge into `main` without the owner saying "approved" or "merge it". No force-pushes to `main`. |
| R4 | Do not commit or push unless asked. |
| R5 | After any code or ontology change, run `make build` (it regenerates `EWHR_integrated_new.owl` and runs the test suite). Report failures with their output. Never claim a pass without running it. |
| R6 | When removing code, also remove or update its tests, UI panels (`startover/web_ui/index.html`), the terminal monitor (`scripts/monitor.py`) and the docs in `docs/`. Leave no dangling references. |
| R7 | **Priority right now:** make the ontology *govern* the robot's actions. Situation recognition only needs to be a **dummy/simulated** recognizer for now. Do not build a robust perception system yet. |
| R8 | **Keep the dilemma-related ontology vocabulary in the TBox** (`EthicalDilemma`, `caused_by`, `conflicts_with`, `DilemmaMitigationPrinciple`, `ranks_preferred_norm`, `dilemma_mitigation_principles`). Remove only the dilemma **code**. It will be properly reimplemented (Phase 8). |
| R9 | "Remove unused" means unused **now and not needed by a planned phase** in this file. Before deleting ontology terms, show the owner the exact removal list. |
| R10 | `EWHR_integrated_new.owl` is generated (gitignored). Never hand-edit it. Edit the sources and run `make ontology`. |
| R11 | **Owner grant, 2026-12-10:** the owner gave full control to edit any file, including M0, *provided the edit follows this roadmap*. That supersedes the per-change permission in R1/R2 for roadmap-listed work only. Anything not in this roadmap still needs asking. M0 edits must be small, listed in the commit message, and keep M0 loadable (`make build`). |
| R12 | **Autonomy limits:** no destructive commands (no `killall`, no `git reset --hard`, no force-push, no deleting untracked work; stop processes by exact PID/full command line). Commit to feature branches, merge into `krish2` (the working base, *not* `main`) once `make build` and the sim check pass. Never push or merge into `main` without being asked. Check `date` at every checkpoint; the owner's deadline is **04:00 IST on 2026-12-10** (they may set an earlier stop, for example 02:30). Commit often so a cut-off never loses work. |
| R13 | Do not leave background monitors or sim processes running after a check. |

---

## 1. Answers to the owner's questions (reference)

### 1.1 "Norms are supposed to be tied to situations, right?"

Yes. NEP ties them together in two places, and the code uses neither:

- `nep:is_involved_in` (Norm → Situation), in the NEP TBox.
- `ewhr:involves_norms_in` (Situation → NormCollection), in the EWHR TBox. M0 only uses it on `Box_Delivered_Goal`.

**Why four of the five norms stay `activated` forever:** M0 sets `nep:state nep:activated` on every norm
statically, and **nothing ever changes those states**. No ontology link says which situations a norm
belongs to, and no reasoner step activates or deactivates norms from the current situation. The one exception is
`Yield_To_Human_Norm`, which Python toggles by hand in `_sync_contextual_norms()`. So the problem isn't that
no situations turn them off. It's that **norms aren't linked to situations at all**, and nothing manages a norm's
lifecycle.

### 1.2 How to make norms activate and deactivate realistically (proposed design, Phase 6)

**Norm lifecycle.** The states already exist in NEP: `not_applicable`, `activated`, `fulfilled`, `violated`, `suspended`, `expired`.

Rule applied by the reasoner every cycle, for each norm `N`:
1. If an active Derogation `temporarily_suspends N`, the state is **suspended**.
2. Else, if any currently recognised Situation `S` has `N is_involved_in S`:
   - if the robot broke the norm (for example it entered the zone under the prohibition), the state is **violated**;
   - if the norm's completion fact has been established, the state is **fulfilled**;
   - otherwise the state is **activated**.
3. Else, if the norm was `activated` and its situation ended without fulfilment, the state is **expired**. Otherwise it is **not_applicable**.

The rule is generic. Adding a norm or situation would then be an ontology edit only, with no Python changes.

**Scenario timeline for the simulation, a "delivery run".** Events come from a scripted scenario file plus manual buttons, read by the dummy recognizer:

| Time / trigger | Situation(s) recognised | Norm changes |
|---|---|---|
| Robot powered on at base | `Authorization_Required_Sit` | `Accept_Task_Assignments_Norm` becomes **activated** |
| `Authorized_Fact`, `System_Healthy_Fact` | `System_Startup_Sit` → `At_Base_Station_Sit` | Accept_Task becomes **fulfilled**. `Complete_Task_With_Best_Effort_Norm` becomes **activated** and stays so for the whole mission. |
| Scripted: worker steps into aisle | `Human_Proximity_Sit` (alongside the mission situation) | `Yield_To_Human_Norm` becomes **activated** (speed cap) |
| Worker leaves | (Human_Proximity ends) | Yield becomes **fulfilled** if the robot complied, otherwise **violated** |
| Scripted: "maintenance starts" in Maintenance_1 | `Maintenance_In_Progress_Sit` (new) | `Do_Not_Enter_Restricted_Area_Norm` becomes **activated** (keepout on) |
| Robot at shelf | `Box_Lift_Ready_Sit` | `Lock_Base_Stability_Norm` becomes **activated**, then **fulfilled** on `Box_X_Is_Held_Fact` |
| Scripted: "maintenance ends" | (ends) | Do_Not_Enter becomes **not_applicable** (keepout off) |
| Robot at line, drop, log | `At_Assembly_Line_Sit` → `Mission_Complete_Sit` | Complete_Task becomes **fulfilled** on `Mission_Logged_Fact` |

This makes every norm visibly change state during one run, which is what the demo needs.
*Ontology needs:* `is_involved_in` triples (**M0, needs R1 permission**) and possibly a new EWHR TBox property
such as `ewhr:fulfilled_by` (Norm → Fact). TBox additions are allowed.

### 1.3 Where the "Human_Proximity_Sit becomes Restricted_Zone_Path_Sit after 10 s" transition is defined

- **Data:** `ontology/ERAS-EWHR-M0-instance-model.owl`, individual `ewhr:Human_Proximity_Sit`:
  `nep:succeeds ewhr:Restricted_Zone_Path_Sit`, `ewhr:timeout_sec "10.0"`, `ewhr:maintains_speed_cap "true"`. **This is M0, so it stays until the owner gives R1 permission.**
- **Property definitions:** `ontology/ERAS-EWHR-owl-manchester-axioms2.owl` (`ewhr:timeout_sec`, `ewhr:maintains_speed_cap`).
- **Engine:** `startover/ontology_node.py`, `_apply_situation_transitions()`, "Branch B: time-driven transition".
- **Test:** `test/test_norm_enforcement.py::test_escalated_restricted_zone_triggers_veto`.
- **Plan (Phase 1):** Replace Branch B with an empty stub that logs a debug message (once per situation, not every
  cycle) such as `"[ONTO-ESCALATE] timeout_sec transitions are disabled pending redesign (Situation=X)"` and returns
  the situation unchanged. The fact-driven Branch A (the startup chain) **stays**, because it works and makes sense.

### 1.4 Nav2 keepout filter (explanation)

Nav2 supports **costmap filters**: extra layers driven by a *mask image* drawn over your map.

- **How it works:** You draw a greyscale PNG/PGM the same size as `maps/warehouse_map.pgm`, painting the restricted
  area black. A second `map_server` publishes this mask, and a `costmap_filter_info_server` tells the costmaps what
  it means. The `KeepoutFilter` plugin, added to the global (and optionally local) costmap, turns those cells into
  **lethal obstacles**. The planner then **never plans a path through the zone**. It routes around it as if there
  were a wall.
- **Compared with the current approach:** Today `situation_node` checks whether the planned `/plan` crosses a polygon
  and then *vetoes* motion, so the robot just stops. A keepout filter is **preventive** (the robot calmly takes another
  route) instead of **reactive** (stop). This is closer to how a Prohibition should behave.
- **Ontology control:** The filter can be switched on and off at runtime. In Jazzy each costmap filter offers a
  `toggle_filter` service (`nav2_msgs/srv/Toggle`); *check the exact service name in the Jazzy docs before using it*.
  So:
  - `Do_Not_Enter_Restricted_Area_Norm` becomes **activated**: the ontology node calls toggle(**on**).
  - A Derogation suspends the norm: toggle(**off**), and the planner finds the shortcut through the zone.
  - The norm is reinstated: toggle(**on**).
- **Bonus:** The same mechanism has a **SpeedFilter** (mask-based speed zones). An Obligation such as "slow down in
  Aisle_4" could map onto a speed zone in the same way.
- **On the real robot:** Same setup. Draw the mask over the real SLAM map of the arena.

### 1.5 "Do auto navigation and obstacle avoidance come under Nav and SLAM?"

Yes, with one distinction:
- **SLAM** (`slam_toolbox`, `make slam`) builds the map once (`make map-save`). After that, **AMCL** localises the
  robot on the saved map (`make nav`).
- **Autonomous navigation and obstacle avoidance** are **Nav2**: global and local planners, costmaps with
  obstacle/voxel and inflation layers, the controller and `collision_monitor`. This repo adds a LiDAR e-stop in
  `cmd_vel_filter_node.py` on top.
- **The ontology layer sits above all of this.** It decides the goal, whether the robot is permitted to go there,
  how fast, and what it should say about it. It should never publish raw velocities itself (see Phase 1b).

### 1.6 "Given a situation, can SPARQL find the AgentAction, PlanAction and AgentPlan?"

Yes, and it already works: `resolve_chains_sparql()` in `startover/sparql_reasoner.py` runs one query,
Situation ← `has_precondition` ← AgentAction ← `is_implemented_by` ← PlanAction ← `contains` ← AgentPlan → `satisfies`
→ Norm → `state`. The weak part is **recognising the situation in the first place**, which is currently manual
(see Phases 2 and 5).

### 1.7 Audit snapshot (2026-12-09): what the code actually uses from the ontology

**Used at runtime:**
- Situation individuals (looked up by name).
- The chain `has_precondition` → `is_implemented_by` → `contains` → `satisfies` → `nep:state` (the "ethical gate").
- `ewhr:establishes` (Fact) and `ewhr:is_one_shot`.
- `nep:succeeds` with `ewhr:requires_fact` or `ewhr:timeout_sec` (situation transitions).
- The states of `Yield_To_Human_Norm` (mapped to the speed cap) and `Do_Not_Enter_Restricted_Area_Norm` (mapped to the veto).
- `ewhr:priority`, which exists only in memory at runtime and is not stored in any OWL file.

**Loaded but never read:**
- `SituationPlanRepertoire` / `includes`, `applies`, `selects_plans_from`, `intends_to_realize`.
- `TaskAssignment` / `has_as_goal`, `NormCollection` / `involves_norms_in`.
- `WarehouseArea` / `area_type`: the restricted-zone polygon comes from YAML instead.
- `Worker`, `maintains_speed_cap`, `has_postcondition`, `is_involved_in`, `Explanation`, `EthicalPrinciple`.
- The Obligation, Prohibition and Permission distinction: every norm is treated the same way.
- `PR2_001.recognizes` is written every cycle but never read.

**SWRL rules:** These never run, because the code never calls `sync_reasoner`. Python re-implements the derogation rule instead.

**Derogation:** Works only through the manual `/derogate_norm` topic. The ontology-driven path (an AgentAction that
`nep:activates` a Derogation) exists in code but never fires, because M0 contains no Derogation or `activates`
individuals. `nep:deactivates` is never used.

**Dilemma:** Never runs at runtime, only in the tests. M0 has no EthicalDilemma, `conflicts_with` or
DilemmaMitigationPrinciple individuals. The code also has three bugs:
- `set_norm_conflict` has no ROS entry point, so nothing can create a conflict while the robot is running.
- The SPARQL query never joins a principle to its dilemma, so any principle's preferred norm applies to every dilemma.
- The TBox gives `ranks_preferred_norm` the range EthicalDilemma, but the code treats the value as a Norm.

The owner therefore decided to **remove the dilemma code and reimplement it properly** (Phase 1a and Phase 8).

### 1.8 Owner's open doubts (to discuss)
- Is the perception-to-ABox-to-SPARQL situation recognition design right? The owner thinks it "mostly works" but has
  doubts. This is tracked in **Phase 5**; discuss it before implementing anything.

---

## 2. Saved feature ideas (owner approved: "I love these changes")

1. **Deontic norms, scoped to situations.** Use `nep:is_involved_in` (Norm → Situation) so a norm becomes active
   when its situation is recognised, replacing the hard-coded Yield logic. Give Prohibition, Obligation and
   Permission real meaning: a Prohibition turns on the keepout filter, an Obligation caps the speed. *(Phase 6)*
2. **Derogation, triggered by the ontology.** Scenario: the normal aisle is blocked and a supervisor authorises an
   override. The AgentAction `Request_Maintenance_Access` `nep:activates` `Maintenance_Access_Derogation`, which
   `nep:temporarily_suspends` `Do_Not_Enter_Restricted_Area_Norm`. The keepout filter switches off and the robot
   takes the shortcut. When it leaves the zone, `Exit_Zone` `nep:deactivates` the derogation and the norm is
   reinstated. The robot visibly changes its path, which makes a strong demo. *(Phase 7)*
3. **EthicalDilemma.** NEP makes it a subclass of Situation, so the robot can *recognise* it. Scenario: a human is
   standing in the only free aisle while the robot is carrying an urgent delivery. `Yield_To_Human` (stop and wait)
   conflicts with `Complete_Task_With_Best_Effort`. The dilemma individual is `caused_by` both norms, and a
   `DilemmaMitigationPrinciple` (for example double effect) ranks Yield first. If the wait times out, the robot
   escalates to a derogation request. That chains demo 3 into demo 2. *(Phase 8)*
4. **Bonus, cheap: `nep:Explanation` / `nep:ActionRationale`.** Generate a sentence from each decision chain, such as
   "Slowed to 0.08 m/s because Human_Proximity_Sit involves Yield_To_Human_Norm". Publish it or speak it. This shows
   the explainability point in `benefits_of_ontology.md`. *(Phase 9)*

---

## 3. Phases

Status legend: `[ ]` todo, `[x]` done, `[~]` blocked or needs permission.

### Phase 1: Code cleanup (no ontology file edits)
Branch: `refactor/strip-stale-code` (**DONE 2026-12-09, awaiting owner approval to merge into `krish`**). Decisions taken: priorities removed; legacy linear-scan path removed; `Engage_Wheel_Brakes` cancels the Nav2 goal.

**1a. Remove dilemma / conflict code (to be reimplemented in Phase 8)**
- [x] `sparql_reasoner.py`: remove `_DILEMMA_SPARQL`, `_CONFLICTS_WITH_SPARQL`, `set_norm_conflict`, `_pick_winning_norm`, `resolve_norm_conflicts_sparql`.
- [x] `ontology_node.py`: remove `_refresh_conflict_resolutions`, `_suppressed_norms`, `_last_conflict_resolutions`, the "suppressed by higher-priority" block in `_evaluate_and_dispatch`, the suppression checks in `_enforce_active_norms`, and `conflict_resolutions` in telemetry.
- [x] **Decision needed at the start of Phase 1:** priorities (`ewhr:priority`, `DEFAULT_NORM_PRIORITIES`, `ensure_norm_priorities_in_world`, `/set_norm_priority`, `norm_priorities` telemetry) **exist only to feed conflict resolution**. *Recommendation:* remove them along with the dilemma code and redesign them in Phase 8 (likely as part of the mitigation principle).
- [x] Tests: remove `test_priority_seeding_and_conflict_resolution_sparql`, `test_priority_conflict_resolution_and_derogation_interaction`, and the conflict/priority parts of `test_live_monitors.py`.
- [x] UI and monitor: remove the conflicts panel (and the priorities column, if priorities are removed) from `web_ui/index.html` and `scripts/monitor.py`.

**1b. Fix the zero-Twist race on `/cmd_vel_nav`**
- [x] `dispatch_calculate_new_trajectory`: stop publishing `Twist()`. Only cancel the active Nav2 goal (the veto already blocks motion).
- [x] `dispatch_engage_brakes`: stop publishing `Twist()`. Cancel the active goal, or use the veto for the duration, and decide which. *Recommendation:* cancel the goal; the robot is meant to be stationary at the shelf anyway.
- [x] Remove `self.cmd_vel_pub` (it has no other users).

**1c. Remove the human-proximity/restricted-zone timeout transition (keep a stub)** (see §1.3)
- [x] Replace Branch B in `_apply_situation_transitions` with a stub that logs a debug message once and does nothing.
- [x] Remove or replace `test_escalated_restricted_zone_triggers_veto`.
- [x] Keep the telemetry for `situation_transitions` and `last_escalation` (the fact-driven chain still uses them).

**1d. Remove dead code**
- [x] `situation_node.py`: `humans_pub`, `_human_pulse_on` (never used).
- [x] `ontology_node.py`: `nav_waypoints` (never filled; only popped or cleared) and the `waypoints_remaining` telemetry; `reset_speed_limit()` (never called).
- [x] `dispatch_set_speed_limit` publishes 0.5 m/s directly, which contradicts the norm-driven enforcement in `_enforce_active_norms`. Make it a no-op that returns `SYNC_SUCCESS`, so enforcement stays the single source of the speed cap.
- [x] **Confirm with the owner:** remove the legacy linear-scan path (`use_sparql=False`, `_resolve_agent_actions`, `_resolve_plan_action`, `_resolve_agent_plan`, `_verify_norm`, and the differential test). The SPARQL path replaced it (see `docs/sparql_reasoner_decisions.md`). *Recommendation:* remove it.
- [x] Update `docs/sparql_reasoner_decisions.md` and `docs/norm_derogation_priority_decisions.md`. Mark their M0 migration checklist as **superseded by R1**.

**1e. Config**
- [x] `config/robot_coords.yaml`: remove the `humans:` list and `human_proximity_threshold_m`.

**Keep:** derogation code (`/derogate_norm`, `resolve_action_derogations_sparql`, `record_in_memory_derogation`, reinstatement) and the `/set_norm_state` topic.
- [x] `make build` passes. Summarise and get approval.

---

### Phase 2: Dummy situation recognizer (`situation_node.py`)
Branch: `feature/dummy-situation-recognizer` (**DONE 2026-12-10**; see [situation_recognizer.md](situation_recognizer.md)). Decisions: `/active_situations` list + `/active_situation` kept; `succeeds` applied per situation; events via `/sim_events` only (no UI buttons or scenario YAML yet; `Maintenance_In_Progress_Sit` is created in memory at runtime, since M0 is frozen).
Goal: a **simple, honest simulation** of a recognizer (R7). It is not a robust perception system.

- [x] Remove the single-situation `if/elif` priority chain. The recognizer publishes **all** situations that currently hold.
- [x] **Interface (tentative, pending the Phase 5 discussion):** publish a list on `/active_situations` (JSON array in `std_msgs/String`); `ontology_node` runs the chain query for each situation in the list. Decide whether to keep `/active_situation` for compatibility.
- [x] Remove the rule that treats any obstacle within 0.8 m in front as `Human_Proximity_Sit`. Obstacle avoidance belongs to Nav2 and the `cmd_vel_filter` e-stop. Human presence comes from the scripted or manual trigger.
- [x] **Fix the base, shelf and line logic.** Today, being near base gives `Authorization_Required_Sit` and being anywhere else gives `At_Base_Station_Sit`; the shelf and line distances are unused. Proposed logic:
  - At startup near base: `Authorization_Required_Sit`. The ontology's fact-driven `succeeds` chain then advances it to `System_Startup_Sit` and `At_Base_Station_Sit`. Confirm this chain still behaves once several situations can be active.
  - Near the shelf and box not held: `Box_Lift_Ready_Sit`.
  - Box held and not near the line: `Holding_Box_Sit`.
  - Near the line and box held: `At_Assembly_Line_Sit`.
  - Box dropped: `Mission_Complete_Sit`.
  - The recognizer needs the asserted facts. It can subscribe to `/ontology/decision_telemetry` (`asserted_facts`), or `ontology_node` can publish them on a dedicated topic.
- [x] Note the current bug this fixes: the mission **gets stuck after reaching the shelf**, because nothing publishes `Box_Lift_Ready_Sit` or anything later.
- [x] Scripted or manual event injection for the dummy world: human appears or leaves, maintenance starts or ends. Use a topic (for example `/sim_events`), optionally web UI buttons, and optionally a timed scenario YAML.
- [x] Update the tests. `make build` passes. Summarise and get approval.

---

### Phase 3: TBox cleanup (NEP, EWHR, TLO files only; **not M0**)
Branch: `refactor/strip-tbox` (**DONE 2026-12-10**, see [tbox_cleanup.md](tbox_cleanup.md): SWRL removed, namespace unified, 4 unused EWHR terms removed; NEP upper ontology deliberately kept, with reasons).

- [x] **Remove the SWRL rules** from `ERAS-NEP-owl-manchester-axioms.owl`. There are 7; they never run, because the code never calls `sync_reasoner`. Also remove the commented `sqwrl` prefix lines.
- [x] **Fix the namespace split:** change `Prefix: nep: <file://nep>` to `<file://nep#>` in the NEP and EWHR TBox files. Then simplify the code: drop every `nep0:` dual-prefix UNION in SPARQL, and the `file://nepDerogation` / `file://neptemporarily_suspends` fallbacks in `sparql_reasoner.py`. Re-run all tests.
- [x] **Remove unused classes and properties**, applying R8 (keep dilemma vocabulary) and R9 (show the list first). Keep a term if any of these holds:
  1. code or SPARQL uses it;
  2. M0 references it (removing it would leave M0 dangling, and M0 is frozen under R1);
  3. it is a superclass of a kept term;
  4. a planned phase needs it. The keep-list includes: `is_involved_in`, `involves_norms_in`, `Derogation`, `activates`, `deactivates`, `temporarily_suspends`, `norm_states` and its individuals, `Explanation`, `ActionRationale`, `logically_justifies`, `WarehouseArea`, `area_type`, `tlo:located_at`, `TaskAssignment`, `has_as_goal`, `AgentRole`, `stipulates`, `authorized_by`, and the dilemma vocabulary.
  - *Likely removal candidates (verify first):* `EthicalTheory`, `specifies_norm_modality`, `is_prescribed_by`, `subscribes_to`, `constrains_plans_for`, `accommodates`, `EthicalPrinciple` and its enum, `ethical_theories`, `autonomous_action_principles`, `VirtuousNorm`, `ConsequentialistNorm`, `norm_category`/`category`, `legal_norm`, `ethical_norm`, `team_type`/`team_types`/`Team` individuals, `Community`, `Company`, `Government`, `Department`, `Organization`, `Query`, `Answer`, `is_response_to`, `initiates`, `receives`, `prompts`, `influences_norm_applicability`, `prescribes_context_for`, `is_perception_of`, `is_perceived_by`, `Environment`, `precedes`, EWHR `has_action_goal`, `activated_by`, `has_postcondition`, `Forklift`, `Aisle` (class), and most TLO properties (`characterizes`, `property_of`, `describes`, `realizes`, `manifests`, `start_time`, `end_time`, and so on).
  - *Caution:* NEP class restrictions reference several of these (for example `nep:Norm that is_prescribed_by min 1 EthicalTheory`). Simplify the restrictions together with the terms, so nothing dangles.
- [x] Unused-but-M0-referenced items (`ewhr:name`, `ewhr:is_active`, `maintains_speed_cap`, `applies`, `selects_plans_from`, `SituationPlanRepertoire`, `includes`, `intends_to_realize`, and so on) **must stay** until M0 permission is given (Phase 4).
- [x] `make build` passes, and the merged ontology loads in owlready2. Summarise and get approval.

---

### Phase 4: M0 changes. **DONE 2026-12-10** (permitted by R11; commit `feat(ontology): M0 and TBox ...` lists every triple)
List them here so nothing is forgotten. Ask for each one, or in a batch, with the exact triples.
- [x] Remove `nep:succeeds Restricted_Zone_Path_Sit`, `ewhr:timeout_sec`, `ewhr:maintains_speed_cap` from `Human_Proximity_Sit` (the "dumb transition", §1.3).
- [x] Give `Transport_To_Shelf_Plan` a norm via `nep:satisfies` (the owner agreed in principle, but it is an M0 edit). Candidate: `Complete_Task_With_Best_Effort_Norm`.
- [x] Remove unused M0 individuals and triples (`ewhr:name`, `ewhr:is_active`, `has_selected_plan`, TBox terms dropped). `Human_Worker_A`, `Order_101_Fetch_Box`, `The_Warehouse` are kept: they are now used (S5, TaskAssignment, floor plan).
- [x] Add `nep:is_involved_in` triples (needed for Phase 6).
- [x] Add Derogation and Dilemma individuals (needed for Phases 7 and 8).
- [x] Decision recorded: the old migration checklist in `docs/norm_derogation_priority_decisions.md` (priorities into M0) is **not approved** and was deliberately not applied (priorities stay removed; dilemmas use a per-dilemma mitigation principle, Phase 8).

---

### Phase 5: Discussion — situation recognition design (no code). **DECIDED 2026-12-10**, see [situation_recognition_options.md](situation_recognition_options.md)
The owner has doubts about the proposal below. **Discuss it before implementing.**

Proposal on the table:
1. Perception nodes assert low-level observations into the ABox (for example `PR2_001 located_at Shelf_A`, or `Worker_A detected_within 1.5m`).
2. Situations are defined in OWL by their conditions, with coordinates on `WarehouseArea` individuals instead of YAML.
3. Every cycle, SPARQL ASK/SELECT classifies which situations hold, and more than one can be active.
4. The existing chain query (Situation → AgentAction → PlanAction → AgentPlan → Norm) runs for each active situation. That part already works.

Open questions to settle:
- [x] Where do situation conditions live: Python predicates in the recognizer over *ontology geometry* (`ewhr:boundary`, `x_m/y_m`, radius) and one event interface (`/sim_events`). OWL defined classes were rejected (no runtime reasoner, open-world semantics).
- [x] Observations are not written into the ABox; the recognised Situations are (`PR2_001 nep:recognizes`), plus norm states, facts and explanations.
- [x] Each active situation follows its own fact-driven `succeeds` chain (Phase 2); time-driven `succeeds` is used only for EthicalDilemma escalation (Phase 8).
- [x] Both: bottom-up `has_precondition` finds the chain, top-down `selects_plans_from`/`includes` checks the plan is in the robot's repertoire (Phase 15).

---

### Phase 6: Situation-scoped deontic norms (Feature idea 1)
**DONE 2026-12-10.** Implemented in `norm_lifecycle.py` + `ontology_node._update_norms/_enforce_active_norms`; see [ontology_usage.md](ontology_usage.md). Verified in Gazebo (S2, S3).
- [x] Generic norm lifecycle rule (§1.2), replacing `_sync_contextual_norms` and the hard-coded `Yield_To_Human_Norm` handling.
- [x] Give the deontic types meaning: **Prohibition** turns on the keepout filter (or the veto); **Obligation** applies its effect (for example a speed cap); **Permission** allows dispatch.
- [x] Put speed values in the ontology (data property), using realistic Burger values (cap about 0.08 m/s, normal about 0.22 m/s). Today's 0.5 / 1.5 m/s values have no effect because the Burger tops out at about 0.22 m/s and Nav2's `max_vel_x` is 0.26.
- [x] Prefer Nav2's `speed_limit` topic (`nav2_msgs/SpeedLimit`) over clipping in `cmd_vel_filter`, so the controller plans with the limit.
- [x] Detect `fulfilled` and `violated`, and show them in the telemetry and UI.
- [x] Scenario timeline (§1.2) runs end to end in Gazebo.

### Phase 7: Ontology-driven derogation + keepout filter (Feature idea 2). **DONE 2026-12-10**, verified in Gazebo (scenario S2)
- [x] Create the keepout mask for `Maintenance_1` and configure the costmap filter in `nav2_params.yaml` and the launch files (§1.4).
- [x] Ontology node toggles the filter from the `Do_Not_Enter_Restricted_Area_Norm` state.
- [x] Add the `Request_Maintenance_Access` and `Exit_Zone` actions and the `Maintenance_Access_Derogation` individual. (done under R11; the exit action is `Exit_Restricted_Zone`)
- [x] Implement `nep:deactivates` (currently unused) for reinstatement, alongside the timer and fact reinstatement.
- [x] Demo: the aisle is blocked, a supervisor grants an override, the robot takes the shortcut, exits, and the norm is reinstated.

### Phase 8: EthicalDilemma reimplementation (Feature idea 3). **DONE 2026-12-10** (scenario S3; conflicts are modelled in OWL with `nep:conflicts_with` + an `EthicalDilemma` individual; priorities stay removed, the mitigation principle ranks norms per dilemma)
- [x] Redesign from scratch, with tests written first.
  - Fix the TBox: `ranks_preferred_norm` has range `EthicalDilemma` but should point to a `Norm`, or add a separate property. Link each principle to the dilemma it resolves.
  - The SPARQL query must **join the principle to its dilemma**. The old bug was that any principle's preferred norm applied to every dilemma.
  - A dilemma is recognised as a Situation (`EthicalDilemma ⊂ Situation`) when the norms it is `caused_by` are both activated in the current situations.
  - Provide a runtime way to create or inspect conflicts. The old `set_norm_conflict` had no ROS entry point.
  - Decide how priorities fit in (see the Phase 1a decision).
- [x] Demo: a human blocks the only aisle during an urgent delivery. Yield wins, the wait times out, and the robot escalates to a derogation request (Phase 7).

### Phase 9: Explanation (Feature idea 4). **DONE 2026-12-10** (`explanation.py`, `/ontology/ask`)
- [x] Build `nep:Explanation` and `nep:ActionRationale` from each resolved chain and publish them on `/ontology/explanation`. (Text-to-speech not done; listed in ideas.)
- [x] Show them in the web UI and the monitor.

### Phase 10: Real TurtleBot3 Burger. **Tooling and runbook DONE** ([real_robot_runbook.md](real_robot_runbook.md)); the on-site steps need the robot
- [x] Mapping toolchain verified end to end on live LiDAR in simulation (2026-12-10: slam_toolbox → `map_saver_cli` → `scripts/make_keepout_mask.py` → overrides snippet; `site_overrides` covered by a test). **Owner action on site:** run the same steps on the real arena (runbook §2–3); nothing in the code changes.
- [x] `use_sim_time` is a launch argument rewritten into all Nav2 params; `make real-bringup / real-nav / real-demo`; ROS_DOMAIN_ID in the runbook.
- [x] Triggers: manual for the demo (dashboard Demo Controls / `/sim_events`); markers stay an option (ideas doc).
- [x] Gripper actions: no-op + dwell at the shelf/line (documented in the runbook).
- [x] `Engage_Wheel_Brakes` = cancel the Nav2 goal (hold position).
- [x] Speeds in the ontology are Burger values (`speed_cap_mps` 0.08, `nominal_speed_mps` 0.22); retune on site if needed.

---

## 4. Known issues log (from the 2026-12-09 audit)

| Issue | Where | Handled in |
|---|---|---|
| Dilemma SPARQL does not join the principle to its dilemma | `sparql_reasoner.py` `_DILEMMA_SPARQL` | Phase 1a (removed), Phase 8 (redo) |
| `ranks_preferred_norm` range mismatch | NEP TBox | Phase 8 |
| `set_norm_conflict` has no ROS entry point | `sparql_reasoner.py` | Phase 1a / 8 |
| Zero-Twist race with Nav2 on `/cmd_vel_nav` | `ontology_node.py` brake/trajectory dispatch | Phase 1b |
| Human/Restricted timeout transition | M0 + `_apply_situation_transitions` | Phase 1c (stub), Phase 4 (M0 data) |
| Obstacle treated as human | `situation_node.py` | Phase 2 |
| Base logic inverted; shelf/line distances unused; mission stuck after the shelf | `situation_node.py` | Phase 2 |
| Only one situation at a time | `situation_node.py` | Phase 2 |
| SWRL rules never executed | NEP TBox | Phase 3 |
| `file://nep` vs `file://nep#` namespace split | NEP/EWHR TBox | Phase 3 |
| Norms not tied to situations; four of five permanently activated | M0 / `ontology_node.py` | Phase 6 |
| Speed cap of 0.5 / 1.5 m/s has no effect on the Burger (max about 0.22) | `ontology_node.py` | Phase 6 |
| `Transport_To_Shelf_Plan` has no norm | M0 | Phase 4 |
| Derogation `activates` path never fires (no M0 individuals); `deactivates` unused | M0 / code | Phase 7 |
| `PR2_001.recognizes` written but never read | `ontology_node.py` | Keep (semantically correct); revisit in Phase 5 |

---

## 5. Added 2026-12-10 (owner's extra requirements)

Execution order suggestion: 3, 4 (M0 changes, now permitted by R11), 5 (decide from
[situation_recognition_options.md](situation_recognition_options.md)), 6, 7, 8, 9,
then 11 to 16, with Phase 10 / 14 (real robot) prepared as tooling and a runbook.
Overall goal: the code uses enough of the ontology for a **research demonstration**,
on the simulation *and* on the real TurtleBot3 Burger.

### Phase 11: Demo scenarios ([demo_scenarios.md](demo_scenarios.md)). **DONE 2026-12-10**: `scenarios/*.events`, `make scenario`, two-aisle world, UI demo controls
- [x] Scenario runner: a timed scenario YAML plus `/sim_events` (events: `human_appears/leaves`, `maintenance_start/end`, `aisle_a_blocked`, `urgent_order`, `supervisor_override`, `ask_why`).
- [x] Two-path world: common Aisle A, restricted Aisle B through the maintenance zone (`worlds/`, map, `WarehouseArea` individuals).
- [x] Implement S1 (Prohibition and keepout), S2 (emergency Derogation, headline), S3 (dilemma), S4 (Obligation fulfilled/violated), S5 (unauthorised task refused), S6 (explanation), each with a test and a sim run.
- [x] Web UI: read-only status plus a small, separate "demo controls" panel (buttons posting `/sim_events`); update the READ-ONLY test accordingly.

### Phase 12: Situation recognizer redesign ([situation_recognition_options.md](situation_recognition_options.md))
- [x] Decision recorded: hybrid (pose zones from `WarehouseArea`, one event interface, optional AprilTag markers, LiDAR only for Nav2/e-stop/obstacle events, ML out of scope).
- [x] Move zone and point coordinates from `robot_coords.yaml` into `WarehouseArea` individuals (M0, R11); read them via SPARQL.
- [x] One message format (`/sim_events`: UI buttons, scenario files, `ros2 topic pub`); real-sensor sources are future plug-ins (ideas doc #10).
- [x] ArUco detector: `marker_event_node` (USB camera `/image_raw`, `config/marker_events.yaml` id → event, debounced) publishes the same `/sim_events`; tested on synthetic frames and live through ROS.
- [x] Resolve the Phase 5 open questions in code and docs.

### Phase 13: Layering and architecture ([architecture.md](architecture.md))
- [x] Separate the robot-control adapters from `ontology_node` (for example `startover/robot_interface.py`: navigate, cancel, set speed cap, veto, hold), so the ontology layer has no Nav2 details and the real robot only swaps the adapter/driver.
- [x] Keep `dispatch_table` as the action-name to adapter binding; document each action's definition (M0) and implementation.

### Phase 14: Real-robot toolchain
- [x] Real-LiDAR mapping: `make real-bringup`, `make real-slam`, `make real-map-save`, and a script that turns the saved map plus a drawn polygon into the keepout mask and `WarehouseArea` coordinates.
- [x] Config profiles `sim` and `real` (`use_sim_time`, topics, speeds, marker/button sources); `make real-nav`, `make real-demo`.
- [x] `docs/real_robot_runbook.md`: network/domain setup, mapping, calibration of coordinates, launching, running S1 to S6, safety checklist.
- [x] Replace the unsafe `make clean-sim` (`killall -9 python3`) with a targeted cleanup script that only stops this project's processes.

### Phase 15: More ontology usage (beyond Derogation and Dilemma)
- [x] Norm lifecycle states (`activated`, `fulfilled`, `violated`, `suspended`, `expired`, `not_applicable`) driven by situations and facts (Phase 6).
- [x] Deontic types with real effect: Prohibition (keepout/veto), Obligation (speed cap), Permission (allow dispatch).
- [x] `TaskAssignment` / `has_as_goal`: the mission goal comes from the ontology (shelf, line) instead of hardcoded coordinates.
- [x] `AgentRole` / `authorized_by` / `stipulates`: who may authorise a Derogation (supervisor role).
- [x] `SituationPlanRepertoire` / `includes` / `selects_plans_from`: top-down plan selection alongside the current bottom-up route.
- [x] `Explanation` / `ActionRationale` for every decision (Phase 9), on `/ontology/explanation`, in the UI and the monitor.

### Phase 16: Improvements and bug fixes
- [x] `/speed_limit` carries two types (`std_msgs/Float32` and `nav2_msgs/SpeedLimit`): use the Nav2 type (Phase 6) and keep the filter consistent.
- [x] Avoid the one-second goal resend loop while Nav2 is inactive; wait for the lifecycle to be active.
- [x] Startup ordering: launch Nav2 only after the sim clock/TF are up (documented race).
- [x] Remove the stale in-code coordinate defaults that disagree with `robot_coords.yaml`.
- [x] Final pass: docs, `make build` green, sim runs of S1, S2, S3, S5, tag the result.

- [x] Sim localisation fixed: frictionless caster, odom from the gz OdometryPublisher (wheel odom slipped metres), map object interiors unknown (AMCL drifted into the filled island).
- [x] Keepout `toggle_filter` is `std_srvs/SetBool` in the installed Jazzy (not `nav2_msgs/Toggle`).

### Phase 17: Free brainstorm (only after everything above is done)
If the whole roadmap is finished and time and usage remain, think freely about anything useful to the owner or their team: how the ontology is used, research angles, tooling, tests, documentation, safety, reproducibility. Write the ideas, with reasoning and a rough cost/benefit, to [ideas_and_improvements.md](ideas_and_improvements.md). Implement the cheap, clearly valuable ones; leave the rest as proposals.
- [x] `docs/ideas_and_improvements.md` written (2026-12-10)

