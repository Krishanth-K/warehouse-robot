"""nep:Explanation / nep:ActionRationale built from the reasoning chain (Phase 9).

Each decision (dispatch, block, norm change, derogation, dilemma) produces a
human-readable sentence grounded in ontology terms, plus in-memory OWL
individuals so the explanation is itself part of the knowledge graph:

  ewhr:Expl_<n>      a nep:Explanation      (rdfs:comment = the sentence)
  ewhr:Rationale_<n> a nep:ActionRationale  nep:logically_justifies <PlanAction>

"Ask why" is modelled as a nep:Query answered by a nep:Answer
(nep:is_response_to) whose text is the latest explanation.
Only the newest MAX_KEPT individuals are kept, to bound memory.
"""

import time
from collections import deque

MAX_KEPT = 30


def _fmt_norm(name, specs, states):
    spec = specs.get(name, {})
    bits = [spec.get("deontic") or "Norm", states.get(name, "?")]
    if spec.get("principles"):
        bits.append("accommodates " + "/".join(spec["principles"]))
    return f"{name} ({', '.join(bits)})"


def dispatch_sentence(sit, action, plan_action, plan, norms, specs, states):
    norm_txt = "; ".join(_fmt_norm(n, specs, states) for n in norms) or "no explicit norm (authorised by default)"
    return (
        f"Did {action} because situation {sit} is its precondition; it implements "
        f"{plan_action} in plan {plan}, which satisfies {norm_txt}."
    )


def blocked_sentence(sit, action, plan, norms, specs, states, why=None):
    norm_txt = "; ".join(_fmt_norm(n, specs, states) for n in norms)
    reason = why or "none of the norms it satisfies is activated"
    return f"Did not do {action} in {sit}: plan {plan} satisfies {norm_txt}, but {reason}."


def norm_change_sentence(norm, old, new, reason, specs, speed_cap=None):
    spec = specs.get(norm, {})
    effect = ""
    if new == "activated":
        if spec.get("deontic") == "Obligation" and spec.get("speed_cap") is not None:
            effect = f" Effect: speed capped at {spec['speed_cap']:.2f} m/s."
        elif spec.get("deontic") == "Prohibition" and spec.get("restricted_areas"):
            effect = f" Effect: {', '.join(spec['restricted_areas'])} is a keepout zone."
    grounds = ""
    if spec.get("principles"):
        grounds = f" It accommodates {', '.join(spec['principles'])}."
    return f"{norm}: {old} -> {new} ({reason}).{effect}{grounds}"


class ExplanationStore:
    """Keeps recent explanations and mirrors them as OWL individuals."""

    def __init__(self, world):
        self.world = world
        self.recent = deque(maxlen=MAX_KEPT)
        self._counter = 0
        self._owl = deque()
        try:
            self.ewhr = world.get_ontology("file://ewhr#")
            self.expl_cls = world.search_one(iri="file://nep#Explanation")
            self.rat_cls = world.search_one(iri="file://nep#ActionRationale")
            self.query_cls = world.search_one(iri="file://nep#Query")
            self.answer_cls = world.search_one(iri="file://nep#Answer")
            self.justifies = world.search_one(iri="file://nep#logically_justifies")
            self.response_to = world.search_one(iri="file://nep#is_response_to")
        except Exception:
            self.expl_cls = None

    def add(self, kind, text, plan_action=None, extra=None):
        self._counter += 1
        entry = {"id": self._counter, "kind": kind, "text": text, "at": round(time.time(), 2)}
        if extra:
            entry.update(extra)
        self.recent.append(entry)
        self._mirror(entry, plan_action)
        return entry

    def _mirror(self, entry, plan_action):
        if self.expl_cls is None:
            return
        try:
            with self.ewhr:
                expl = self.expl_cls(f"Expl_{entry['id']}", namespace=self.ewhr)
                expl.comment = [entry["text"]]
                made = [expl]
                if plan_action is not None and self.rat_cls is not None and self.justifies is not None:
                    rat = self.rat_cls(f"Rationale_{entry['id']}", namespace=self.ewhr)
                    rat.comment = [entry["text"]]
                    self.justifies[rat] = [plan_action]
                    made.append(rat)
            self._owl.append(made)
            while len(self._owl) > MAX_KEPT:
                import owlready2
                for ind in self._owl.popleft():
                    owlready2.destroy_entity(ind)
        except Exception:
            pass

    def latest(self, kinds=None):
        for entry in reversed(self.recent):
            if kinds is None or entry["kind"] in kinds:
                return entry
        return None

    def answer_query(self, question: str):
        """Model 'why?' as nep:Query answered by nep:Answer (is_response_to)."""
        latest = self.latest(kinds={"dispatch", "blocked", "derogation", "dilemma", "norm"})
        text = latest["text"] if latest else "No decision has been taken yet."
        if self.query_cls is not None and self.answer_cls is not None:
            try:
                import owlready2
                with self.ewhr:
                    q = self.query_cls("Last_Query", namespace=self.ewhr)
                    q.comment = [question or "why?"]
                    a = self.ewhr.search_one(iri="file://ewhr#Last_Answer")
                    if a is not None:
                        owlready2.destroy_entity(a)
                    a = self.answer_cls("Last_Answer", namespace=self.ewhr)
                    a.comment = [text]
                    if self.response_to is not None:
                        self.response_to[a] = [q]
            except Exception:
                pass
        return {"question": question or "why?", "answer": text, "source": latest}
