# Ideas and improvements (free brainstorm, ROADMAP Phase 17)

Written 2026-12-10 after the roadmap phases. Each idea has a why, a rough cost
(S < ½ day, M ≈ 1–3 days, L > 1 week) and a value for the research demo or the
team. ✅ = implemented in this pass.

## A. Research value: what makes this a stronger paper/demo

1. ✅ **Norm-compliance metrics per run (S, high).** *Done:* every explanation is
   appended to `~/.ros/ewhr_runs/run_<time>.jsonl`; `make metrics` (scripts/run_metrics.py)
   prints per-norm outcomes, blocked actions, derogations and dilemmas, over one or many runs.
   Original idea: Log every lifecycle transition
   (`[ONTO-NORM]`) with timestamps into a CSV/JSONL and compute: episodes per norm,
   % fulfilled / violated / expired, time spent suspended, number of blocked
   actions, dilemma durations. That is the table a paper needs ("over 20 runs, 0
   prohibition violations, 3/3 derogations correctly ended on exit, …"). The
   explanations are already structured JSON on `/ontology/explanation`; a
   `ros2 bag record /ontology/explanation /ontology/decision_telemetry` is enough
   to start.
2. **Ablation baseline (M, high).** Run the same scenarios with the gate disabled
   (`norm_ok` forced true) and with a "rules in Python" baseline. Shows what the
   ontology buys: same behaviour, but behaviour changes by editing OWL only
   (count: lines of OWL vs lines of Python changed per new rule).
3. **"Edit the ontology live" demo (S, high).** Show adding a new norm (e.g.
   `Slow_In_Aisle_4_Norm`, Obligation, `is_involved_in` a new `In_Aisle_4_Sit`, plus
   a 0.12 m/s entry in `config/world_model.yaml`) with zero code changes: `make ontology && make build`, rerun.
   It is the most convincing argument for the architecture and costs nothing now
   that the lifecycle and effects are generic.
4. **Explanation quality study (M).** The sentences are template-based. A small
   user study (5–10 people: "was the robot's reason clear?") or an LLM-free
   contrastive variant ("I took Aisle A *instead of* Aisle B because …") would be
   publishable. Contrastive explanations need the alternative plan: Nav2's
   `ComputePathToPose` for both aisles gives the path lengths.
5. ✅ **Formal check of the ABox (S, medium).** *Done:* `test/test_ontology_model.py`
   runs HermiT (0.6 s) in an isolated World. Run HermiT once in CI
   (`owlready2.sync_reasoner`) to catch inconsistencies after M0 edits (e.g. a
   Derogation that suspends a non-Norm). Not at runtime; just a test.
6. ✅ (partly) **SHACL shapes for M0 (M, medium).** *Done as SPARQL lint tests* in
   `test/test_ontology_model.py` (norm completeness, derogations, dilemmas, every
   repertoire plan satisfies a norm); pySHACL stays an option. "Every Norm has a deontic type and at
   least one `is_involved_in`", "every Derogation has `temporarily_suspends` and
   a maximum duration in config", "every AgentAction in the repertoire has a dispatch entry".
   pySHACL runs as a pytest. Catches the class of bugs found in the audit
   (norm-less plans, unused `deactivates`) before they reach the robot.
7. **Norm conflict detection at design time (M).** A SPARQL query that finds pairs
   of norms that can be activated by co-occurring situations and have opposite
   effects (Obligation to move vs Prohibition of the only route) but no declared
   `nep:conflicts_with` / dilemma. A "lint" for the ethics model.

## B. Engineering

8. ✅ **Generic lifecycle and effects** (Phase 6): adding norms is data-only.
9. ✅ **Layer-3 adapter** (`robot_interface.py`): the ontology node no longer
   touches Nav2 types; a real-robot or another-robot adapter is one file.
10. ✅ (ArUco part) **Event sources as plugins (M).** *Done:* `marker_event_node`. `/sim_events` is the single event interface.
    Add small nodes that publish the same strings: AprilTag "human badge" → 
    `human_appears/leaves`; a USB button → `emergency_override:Supervisor_A`; a
    web form for `urgent_order`. The recognizer does not change.
11. ✅ **Persist the live graph (S).** *Done:* on shutdown ontology_node saves
    `~/.ros/ewhr_runs/run_<time>.owl` (states, facts, nep:Explanation individuals). On shutdown, save the runtime ABox (states,
    facts, explanations) to `~/.ros/ewhr_run_<time>.owl`. Reopen it in Protégé to
    inspect exactly what the robot believed. Cheap and great for debugging and
    for the paper's figures.
12. **Replace polling with events (M).** `reason_cycle` runs at 1 Hz; situations
    arrive at 2 Hz. Reasoning on situation change (debounced) would cut latency
    from ≤1 s to ~50 ms, which matters for the speed cap when a human appears.
13. **Nav2 BT integration (L).** Instead of cancel + veto, expose the ontology
    gate as a BT condition node (`IsActionPermitted`), so Nav2 itself replans or
    waits. Cleaner for a real deployment; more work.
14. **Multi-robot (L).** The ontology already has `nep:Agent`/roles. Two Burgers
    sharing one ABox (or one per robot plus shared norms) would show norms about
    *other* agents (yield to robot carrying an urgent order).

## C. Team workflow

15. **`make scenario-all` in CI (M).** Headless Gazebo runs in GitHub Actions are
    slow but possible; at least run the unit tests (31 now, < 2 s) on every PR.
16. **Pre-commit: `make ontology` check (S).** Fail a commit if
    `EWHR_integrated_new.owl` is stale vs the source OWL files (hash compare).
    The rule "never hand-edit the integrated file" becomes enforced.
17. **One diagram per scenario (S).** Sequence diagram: event → situation → norm
    state → effect → explanation. The JSON explanations contain everything needed
    to auto-generate it (mermaid) from a run log.
18. **Glossary for non-ontology teammates (S).** One table: OWL term → "what the
    robot does" (docs/ontology_usage.md §2 is a start).

## D. Known limitations worth stating honestly in a paper
- Situations are recognised by a rule-based recognizer from pose and scripted
  events; perception is out of scope (see situation_recognition_options.md).
- The dilemma mitigation applies the preferred norm's *effect*; it does not
  search for a plan that satisfies both norms (that would be the next step:
  the derogation that removes the conflict is derived from the plans that satisfy the causing norms).
- Norm states are runtime (in-memory) facts; the OWL files hold the initial
  model. The persisted-run idea (11) closes that gap.
