#!/usr/bin/env python3
"""T-069: SC3 in closed loop on other materials, with the old constants (E-341)
and with rescaled ones (E-354), paired by start with the original material (E-337).

Writes material_runs.tex: per change, mean final T, runs that reach 6 mm, and
the mean difference from the original material with a 95% bootstrap interval
(pairs are drawn again within each target).  Reads runs scored by score_runs.py.

Usage: material_runs.py [<paper>/results] [--logs /home/bibit/logs/2026]
"""
import argparse
import glob
import json
import os.path as op

import numpy as np

from paired import key

CHANGES = [("friction x0.5,", r"Friction $\times 0.5$"), ("friction x2,", r"Friction $\times 2$"),
           ("yield x0.5,", r"Yield $\times 0.5$"), ("yield x2,", r"Yield $\times 2$")]


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("out", nargs="?")
    ap.add_argument("--logs", default="/home/bibit/logs/2026")
    x = ap.parse_args()
    runs = {"E-341": {}, "E-354": {}, "E-337": {}}
    for f in sorted(glob.glob(op.join(x.logs, "12_2*_26", "*", "score.json"))):
        s = json.load(open(f))
        if s["exp"] in runs and s["t_end"] >= 59:
            change = next((c for c, _ in CHANGES if c in s["note"]), None)
            runs[s["exp"]][(change, *key(s))] = s
    rows = []
    for change, name in CHANGES:
        cells = [name]
        for exp in ("E-341", "E-354"):
            A = {k[1:]: s for k, s in runs[exp].items() if k[0] == change}
            ref = {k: runs["E-337"][(None, *k)] for k in A}
            d = {}
            for k in A:
                d.setdefault(k[0], []).append(A[k]["Tf"] - ref[k]["Tf"])
            rng = np.random.default_rng(0)
            draws = np.hstack([rng.choice(v, (10000, len(v))) for v in d.values()]).mean(1)
            lo, hi = np.percentile(draws, [2.5, 97.5])
            mean = np.mean(np.concatenate(list(d.values())))
            cells += [f"{np.mean([s['Tf'] for s in A.values()]):.2f}",
                      f"{sum(s['Tmin'] <= 6 for s in A.values())}/{len(A)}",
                      f"${mean:+.2f}$ $[{lo:.2f}, {hi:.2f}]$"]
        print(cells, "| original", round(np.mean([s["Tf"] for s in ref.values()]), 2),
              sum(s["Tmin"] <= 6 for s in ref.values()))
        rows.append(" & ".join(cells) + r" \\")
    if x.out:
        open(op.join(x.out, "material_runs.tex"), "w").write("\n".join(rows) + "\n")


if __name__ == "__main__":
    main()
