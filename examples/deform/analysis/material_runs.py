#!/usr/bin/env python3
"""T-069: SC3 in closed loop on other materials, with the old constants (E-341)
and with rescaled ones (E-354), paired by start with the original material (E-337).
The told push has no model of the material: E-251, paired with E-246.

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
    runs = {e: {} for e in ("E-341", "E-354", "E-251", "E-337", "E-246")}
    for f in sorted(glob.glob(op.join(x.logs, "12_[23]*_26", "*", "score.json"))):
        s = json.load(open(f))
        if s["exp"] in runs and s["t_end"] >= 59:
            change = next((c for c, _ in CHANGES if c in s["note"]), None)
            runs[s["exp"]][(change, *key(s))] = s

    def interval(A, B):  # mean of A minus B over the pairs, 95% interval
        rng = np.random.default_rng(0)
        d = {}
        for k in A:
            d.setdefault(k[0], []).append(A[k]["Tf"] - B[k]["Tf"])
        draws = np.hstack([rng.choice(v, (10000, len(v))) for v in d.values()]).mean(1)
        return np.mean(np.concatenate(list(d.values()))), *np.percentile(draws, [2.5, 97.5])

    rows = []
    for change, name in CHANGES:
        cells = [name]
        by_exp = {}
        for exp, original in (("E-341", "E-337"), ("E-354", "E-337"), ("E-251", "E-246")):
            A = {k[1:]: s for k, s in runs[exp].items() if k[0] == change}
            if not A:
                continue
            by_exp[exp] = A
            ref = {k: runs[original][(None, *k)] for k in A}
            mean, lo, hi = interval(A, ref)
            cells += [f"{np.mean([s['Tf'] for s in A.values()]):.2f}",
                      f"{sum(s['Tmin'] <= 6 for s in A.values())}/{len(A)}",
                      f"${mean:+.2f}$ $[{lo:.2f}, {hi:.2f}]$"]
            print(name, exp, len(A), "| original", round(np.mean([s["Tf"] for s in ref.values()]), 2),
                  sum(s["Tmin"] <= 6 for s in ref.values()))
        for exp in ("E-341", "E-354"):
            if "E-251" in by_exp:
                both = by_exp[exp].keys() & by_exp["E-251"].keys()
                A, B = ({k: by_exp[e][k] for k in sorted(both)} for e in (exp, "E-251"))
                print(f"{name} {exp} minus told push, {len(both)} pairs: %+.2f [%.2f, %.2f]," % interval(A, B),
                      f"lower in {sum(A[k]['Tf'] < B[k]['Tf'] for k in both)}")
        print(cells)
        rows.append(" & ".join(cells) + r" \\")
    if x.out:
        open(op.join(x.out, "material_runs.tex"), "w").write("\n".join(rows) + "\n")


if __name__ == "__main__":
    main()
