"""Generic, situation-driven norm lifecycle (ROADMAP Phase 6, design in §1.2).

Pure Python (no ROS, no owlready2) so it is easy to test. For every norm N,
each reasoning cycle:

1. An active Derogation suspends N            -> ``suspended``
2. A manual override (/set_norm_state) holds  -> the override, until N's
   involvement changes (it is tied to the episode it was given in)
3. A recognised Situation S has ``N nep:is_involved_in S`` (an *episode*):
   - the robot broke N during this episode     -> ``violated``
   - all of N's fulfilment Facts hold           -> ``fulfilled``
     (the Facts that N's own plans establish in N's own situations;
     derived in world_model.get_norm_specs)
   - otherwise                                  -> ``activated``
4. No involving situation any more (episode ended):
   - violated during the episode                -> ``violated``
   - its fulfilment Fact holds                  -> ``fulfilled``
   - it had a fulfilment Fact, but not reached  -> ``expired``
   - compliance norm (no fulfilment Fact), kept -> ``fulfilled``
   The outcome stays visible until N's next episode.
5. Never involved                               -> ``not_applicable``

Adding a norm or a situation is an ontology edit only.
"""

from typing import Dict, Iterable, List, Optional, Set, Tuple

ACTIVATED = "activated"


class NormLifecycle:
    def __init__(self, specs: Dict[str, dict]):
        # specs: {norm: {"involved": set(sit), "fulfilment_facts": set(fact), ...}}
        self.specs = specs
        self._episodes: Dict[str, dict] = {}       # norm -> {"violated": bool}
        self._last_outcome: Dict[str, str] = {}
        self._manual: Dict[str, Tuple[str, bool]] = {}  # norm -> (state, involved_when_set)
        self.states: Dict[str, str] = {n: "not_applicable" for n in specs}

    # -- inputs ------------------------------------------------------------
    def set_manual(self, norm: str, state: str, involved_now: bool) -> None:
        self._manual[norm] = (state, involved_now)

    def clear_manual(self, norm: str) -> None:
        self._manual.pop(norm, None)

    def involved_norms(self, situations: Iterable[str]) -> Set[str]:
        sits = set(situations)
        return {n for n, s in self.specs.items() if s.get("involved", set()) & sits}

    def in_episode(self, norm: str) -> bool:
        return norm in self._episodes

    # -- the rule ------------------------------------------------------------
    def update(
        self,
        situations: Iterable[str],
        facts: Set[str],
        suspended: Set[str],
        violations: Optional[Set[str]] = None,
    ) -> List[Tuple[str, str, str, str]]:
        """Recompute all norm states. Returns [(norm, old, new, reason), ...]."""
        violations = violations or set()
        involved = self.involved_norms(situations)
        changes = []
        for norm, spec in self.specs.items():
            old = self.states.get(norm, "not_applicable")
            fulfil_facts = spec.get("fulfilment_facts", set())
            fulfilled_now = bool(fulfil_facts) and fulfil_facts <= facts
            is_involved = norm in involved

            # Manual overrides last until the norm's involvement changes.
            manual = self._manual.get(norm)
            if manual is not None and manual[1] != is_involved:
                self._manual.pop(norm, None)
                manual = None

            if is_involved:
                ep = self._episodes.get(norm)
                if ep is None:
                    ep = self._episodes[norm] = {"violated": False}
                if norm in violations and norm not in suspended:
                    ep["violated"] = True
            elif norm in self._episodes:
                ep = self._episodes.pop(norm)
                if ep["violated"]:
                    outcome = "violated"
                elif fulfilled_now:
                    outcome = "fulfilled"
                elif fulfil_facts:
                    outcome = "expired"
                else:
                    outcome = "fulfilled"
                self._last_outcome[norm] = outcome

            if norm in suspended:
                new, reason = "suspended", "derogation active"
            elif manual is not None:
                new, reason = manual[0], "manual override"
            elif is_involved:
                ep = self._episodes[norm]
                if ep["violated"]:
                    new, reason = "violated", "broken during this episode"
                elif fulfilled_now:
                    new, reason = "fulfilled", f"facts {', '.join(sorted(fulfil_facts))} hold"
                else:
                    sits = sorted(spec.get("involved", set()) & set(situations))
                    new, reason = ACTIVATED, f"involved in {', '.join(sits)}"
            else:
                new = self._last_outcome.get(norm, "not_applicable")
                reason = "episode ended" if norm in self._last_outcome else "no involving situation"

            if new != old:
                changes.append((norm, old, new, reason))
            self.states[norm] = new
        return changes
