#!/usr/bin/env python3
"""How often did a run reposition to a sample whose hold cost was inflated?

Samples are ranked by their predicted improvement over holding still.  With
joint multiplier 8, a thin bar of the squashed network can yield under the
dough's own weight, so holding looks bad at some samples and any plan there
looks good.  Per run, from the "T-035 diag" lines: repositionings; those to a
sample whose hold cost is > 2% above that of the current location; and those
of them whose plan is not 1% better than holding at the current location.

Usage: hold_inflation.py <run_dir> ...
"""
import os.path as op
import re
import sys

import score_runs as sr

LINE = re.compile(r"T-035 diag: repos to sample \d+ \(\w+ plan\): ranked (\S+) vs current (\S+) "
                  r"\(hold ([^)]+)\); its own hold (\S+)")


def count(run):
    total = inflated = useless = 0
    for line in open(op.join(run, "proc_sampling_c3.txt"), errors="replace"):
        m = LINE.search(line)
        if m:
            ranked, _, hold, own = map(float, m.groups())
            bad = own > 1.02 * hold
            total += 1
            inflated += bad
            useless += bad and ranked + own - hold > 0.99 * hold
    return total, inflated, useless


def main():
    rows = [count(r) for r in sys.argv[1:]]
    for r, c in zip(sys.argv[1:], rows):
        _, exp, cfg, seed, _ = sr.describe(r.rstrip("/"))
        print(f"{op.basename(r.rstrip('/'))} {exp} {cfg} seed {seed}: {c[0]} repositionings, {c[1]} inflated, {c[2]} without a real gain")
    print("total", *(sum(c[k] for c in rows) for k in range(3)))


if __name__ == "__main__":
    main()
