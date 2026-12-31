#!/usr/bin/env python3
"""T-107: the paper's table of bent bars, plus the paired differences and
success counts that the text quotes (printed only).

Usage: bend_table.py <out.tex> [--twelve]   (runs that score_runs.py has scored; --twelve: with 12 start locations)
"""
import json
import sys

import numpy as np

import run_dirs
from paper_results import cell, ci

BARS = ("bar20_L", "bar20_U", "bar16_L")
FULL = "Full method"
ROWS = [(FULL, "E-393", "SC3 final", 10), ("Fixed strokes", "E-393", "S2 final", 10),
        ("Rigid ninth node", "E-398", "rigiddent", 5), (r"Network at $1\times$ material strength", "E-398", "_k1", 5),
        ("Told to bend", "E-387", "", 1)]
ROWS_12 = [(FULL, "E-381", "", 10), ("Fixed strokes", "E-382", "", 10),
           ("Rigid ninth node", "E-383", "rigiddent", 5), (r"Network at $1\times$ material strength", "E-383", "_k1", 5),
           ("Told to bend", "E-387", "", 1)]


def main():
    scores = [json.load(open(f)) for f in run_dirs.files("score.json")]
    scores = [s for s in scores if s["target"] in BARS and s["t_end"] >= 59]
    got, tex = {}, ["% written by dairlib examples/deform/analysis/bend_table.py"]
    rows = ROWS_12 if "--twelve" in sys.argv else ROWS
    for name, exp, text, n in rows:
        for b in BARS:
            got[name, b] = [s for s in scores if s["exp"] == exp and text in s["note"] and s["target"] == b]
        tex.append(name + "".join(" & " + cell(got[name, b], n) for b in BARS) + r" \\")
    open(sys.argv[1], "w").write("\n".join(tex) + "\n")
    print("\n".join(tex))
    for name, *_ in rows:
        print(f"\n{name}")
        every = []
        for b in BARS:
            r = got[name, b]
            ours = {s["seed"]: s["Tf"] for s in got[FULL, b]}
            d = [s["Tf"] - ours[s["seed"]] for s in r if s["seed"] in ours]
            every.append(np.array(d))
            hits = [s["success"] for s in r if s["success"]]
            print(f"  {b}: n={len(r)}, {len(hits)} reach 6 mm at {hits} s, T {min(s['Tf'] for s in r):.2f} to "
                  f"{max(s['Tf'] for s in r):.2f}, gap {np.mean([s['gap'] for s in r]):.2f}", end="")
            print(f"; minus ours {np.mean(d):+.2f} {ci(d).round(2)}, higher in {np.sum(np.array(d) > 0)}/{len(d)}"
                  if name != FULL and d else "")
        if name != FULL and all(map(len, every)):
            rng = np.random.default_rng(0)
            m = np.hstack([rng.choice(d, (10000, len(d))) for d in every]).mean(1)
            d = np.hstack(every)
            print(f"  all: {d.mean():+.2f} {np.percentile(m, [2.5, 97.5]).round(2)}, higher in {np.sum(d > 0)}/{len(d)}")


if __name__ == "__main__":
    main()
