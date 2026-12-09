#!/usr/bin/env python3
"""Norm-compliance metrics for one or more runs (ideas doc #1).

  scripts/run_metrics.py [run.jsonl ...]     (default: the newest in ~/.ros/ewhr_runs)

Reads the JSONL run logs written by ontology_node (one line per explanation)
and prints, per norm, how its episodes ended, plus counts of dispatched and
blocked actions, derogations and dilemmas. Use it for a results table.
"""

import glob
import json
import os
import sys
from collections import Counter, defaultdict

OUTCOMES = ("fulfilled", "violated", "expired", "suspended")


def load(paths):
    for path in paths:
        with open(path) as f:
            for line in f:
                line = line.strip()
                if line:
                    yield json.loads(line)


def main():
    paths = sys.argv[1:]
    if not paths:
        runs = sorted(glob.glob(os.path.join(os.environ.get("EWHR_RUN_LOG_DIR", os.path.expanduser("~/.ros/ewhr_runs")), "run_*.jsonl")))
        if not runs:
            print("no run logs found")
            return 1
        paths = [runs[-1]]
    per_norm = defaultdict(Counter)
    kinds = Counter()
    blocked = Counter()
    derogations, dilemmas = [], []
    for e in load(paths):
        kinds[e.get("kind")] += 1
        if e.get("kind") == "norm" and e.get("norm"):
            per_norm[e["norm"]][e.get("state")] += 1
        elif e.get("kind") == "blocked":
            blocked[e["text"].split(" in ")[0].replace("Did not do ", "")] += 1
        elif e.get("kind") == "derogation":
            derogations.append(e["text"])
        elif e.get("kind") == "dilemma":
            dilemmas.append(e["text"])

    print(f"runs: {len(paths)}  ({', '.join(os.path.basename(p) for p in paths)})")
    print(f"explanations: {sum(kinds.values())}  " + "  ".join(f"{k}={v}" for k, v in sorted(kinds.items())))
    print("\nnorm                                   episodes  " + "  ".join(f"{o:>9}" for o in OUTCOMES))
    for norm in sorted(per_norm):
        c = per_norm[norm]
        print(f"{norm:<38} {c['activated']:>8}  " + "  ".join(f"{c[o]:>9}" for o in OUTCOMES))
    if blocked:
        print("\nblocked actions: " + ", ".join(f"{a} x{n}" for a, n in blocked.most_common()))
    for title, items in (("derogations", derogations), ("dilemmas", dilemmas)):
        if items:
            print(f"\n{title}:")
            for t in items:
                print(f"  - {t}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
