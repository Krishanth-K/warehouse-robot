# How should situations be recognised? (debate and decision)

Constraint: the research focus is the **ontology usage layer**, so recognition must
be reliable, explainable and cheap. It must never be the thing that makes a demo
fail, and every recognised situation must be justifiable to an audience.

## Options

### A. Geometric zones from the map pose
Situations such as At_Base, Box_Lift_Ready, At_Assembly_Line, Restricted_Zone_Path
come from the AMCL pose (map frame) and polygons/points stored as `WarehouseArea`
individuals in the ontology.
- Pro: deterministic, explainable ("pose is inside polygon X"), uses LiDAR indirectly via AMCL (typically a few cm to 10 cm on a Burger), no training.
- Con: only as good as localisation; fails if AMCL diverges. Cannot see humans.

### B. LiDAR directly (clustering / leg detection)
- Pro: no extra hardware, already there.
- Con: a 2D LiDAR returns a ring of ranges. It cannot tell a person from a box, a chair leg or another robot; leg detectors are flaky in clutter and when people stand still. Calling it "human" would be an unjustifiable claim. Fine for "something unexpected is close", not for `Human_Proximity_Sit`.

### C. Fiducial markers (AprilTag / ArUco) with a USB/Pi camera
Tag on the worker's vest or hat, tags on stations and the restricted zone.
- Pro: very reliable, cheap, explainable ("tag 7 seen at 1.2 m"), works indoors, works on the real robot.
- Con: needs a camera and calibration; line of sight; a tag is a proxy for a human.

### D. Human-in-the-loop events ("wizard of oz")
Buttons / topic (`/sim_events`) for human present, blocked aisle, urgent order, supervisor override.
- Pro: 100 % reliable, trivially the same in sim and real, and several of these are not perceivable at all (an *urgent order* or a *supervisor authorisation* is information, not a sensor reading).
- Con: not autonomous perception; must be presented honestly as scripted.

### E. ML model (e.g. person detection on camera frames)
- Pro: closest to real autonomy.
- Con: out of scope for an ontology research demo. Adds training/inference dependencies, GPU/latency issues, false positives that the audience will notice, and it shifts the contribution away from the ontology. Keep a slot for it, do not build it.

## Debate

"Just use LiDAR": accuracy is the problem. The ontology's claim is that *norms govern actions given a situation*. If the situation is wrong about a human, the demo shows a robot being governed by a hallucination. LiDAR is the right tool for the job it already does: Nav2 avoidance and the e-stop.

"Use ML": strongest on paper, weakest for a controlled research demo, and not the research question.

"Only manual events": honest and reliable, but looks less like a robot. Mixing in measured, explainable facts (pose zones, markers) keeps it grounded without risk.

Several situations are not sensed at all (urgent order, supervisor override), so a manual/event channel is needed regardless. That settles D as mandatory.

## Decision

A **hybrid with one event interface**, with the ontology as the source of truth:

1. **Zones from pose (A)**: AMCL map pose plus `WarehouseArea` individuals (polygons and points move from YAML into the ontology). Mission situations and `Restricted_Zone_Path_Sit` come from here.
2. **Events (D)**: human present, aisle blocked, urgent order, supervisor override, maintenance start/end, via `/sim_events` and web UI buttons. In the sim these are scripted; on the real robot they can be operator buttons.
3. **Markers (C)** as the optional real-robot sensor for `Human_Proximity_Sit` and station/zone confirmation. It publishes the same events as D, so the rest of the system cannot tell the difference.
4. **LiDAR** is used for what it is good at: Nav2 and the e-stop, plus an `Obstacle_Blocking_Path` event (not "human").
5. **ML (E)** is explicitly out of scope; the event interface is the extension point.

Every recogniser (pose, marker, button, scenario script) emits the same JSON situation/event messages, so sim and real robot differ only in which sources are enabled.

## Open points for Phase 5
- Where situation conditions live: Python predicates named in the ontology (chosen), SPARQL in annotations, or OWL defined classes.
- Observations are passed as query parameters, not written into the ABox every cycle.
