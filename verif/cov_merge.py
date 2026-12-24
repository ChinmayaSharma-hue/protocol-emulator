#!/usr/bin/env python3
"""Merge PEMU differential-test coverage JSON files (PEMU_COV_OUT) and print the summary."""
import json
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "test"))
import diff_gen as G  # noqa: E402

cov = G.Coverage(include_directed=any('directed' in f for f in sys.argv[1:]))
scen = cyc = 0
seeds = []
for fn in sys.argv[1:]:
    with open(fn) as f:
        d = json.load(f)
    scen += d["scenarios"]
    cyc += d["cycles"]
    seeds.append(d["seed"])
    for g, b in d["bins"].items():
        for k, v in b.items():
            cov.hit(g, k, v)
print("merged %d runs (seeds %s): %d scenarios, %d lock-step cycles"
      % (len(seeds), ",".join(map(str, sorted(seeds))), scen, cyc))
print(cov.summary())
