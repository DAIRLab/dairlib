#!/usr/bin/env python3
"""T-070: two groups of runs compared, paired by target and seed,
or by starting condition for runs from the random starts ("start N" in the note).

Reads the score.json of runs that score_runs.py or paper_results.py has scored.
Differences are A minus B with a 95% bootstrap interval of the mean (pairs are
drawn again within each target).

Usage: paired.py E-336 E-280,E-281,E-282,E-283 [--logs /home/bibit/logs]
An experiment that holds several methods is split by a text in the notes,
e.g. paired.py "E-351:SC3" "E-351:S2,".
"""
import argparse
import json
import os.path as op
import re

import numpy as np

import run_dirs


def key(s):
    m = re.search(r"\bstart ((?:ball|roll|bar)?\d+),", s["note"])
    return s["target"], f"start {m.group(1)}" if m else s["seed"]


def member(s, exps):
    # Commas separate experiments, but may also end the text of a note.
    for e in re.findall(r"E-\d+(?::[^,]*,?(?!E-))?", exps):
        exp, _, text = e.partition(":")
        if s["exp"] == exp and text in s["note"]:
            return True
    return False


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("a")
    ap.add_argument("b")
    ap.add_argument("--logs", default=run_dirs.LOGS)
    x = ap.parse_args()
    groups = [{}, {}]
    for f in run_dirs.files("score.json", x.logs):
        s = json.load(open(f))
        for g, exps in zip(groups, (x.a, x.b)):
            if member(s, exps) and s["t_end"] >= 59:
                g[key(s)] = s
    A, B = groups
    keys = sorted(set(A) & set(B), key=str)
    print(f"{len(keys)} pairs; A minus B")
    at = lambda s, t: float(np.interp(t, s["t"], s["T"]))
    rng = np.random.default_rng(0)
    for name, f in [*((f"T at {t} s", lambda s, t=t: at(s, t)) for t in (5, 10, 20, 30, 40)),
                    ("T final", lambda s: s["Tf"]), ("C", lambda s: s["C"]), ("H", lambda s: s["H"])]:
        d = {}
        for k in keys:
            if np.isfinite(f(A[k]) - f(B[k])):  # no C on the slab
                d.setdefault(k[0], []).append(f(A[k]) - f(B[k]))
        if not d:  # neither C nor H on the bars
            continue
        draws = [rng.choice(v, (10000, len(v))) for v in map(np.array, d.values())]
        rows = [(t, v, w.mean(1)) for (t, v), w in zip(d.items(), draws)]
        rows.append(("all", sum(d.values(), []), np.hstack(draws).mean(1)))
        ma, mb = (np.nanmean([f(g[k]) for k in keys]) for g in (A, B))
        print(f"{name}: mean A {ma:.2f}, B {mb:.2f}")
        for t, v, w in rows:
            lo, hi = np.percentile(w, [2.5, 97.5])
            print(f"   {t:16s} {np.mean(v):+.2f} [{lo:+.2f}, {hi:+.2f}], A lower in {np.sum(np.array(v) < 0)}/{len(v)}")


if __name__ == "__main__":
    main()
