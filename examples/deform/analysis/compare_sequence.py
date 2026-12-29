#!/usr/bin/env python3
"""T-092: is a target harder when the dough starts from another shape?

Reads the score_sequence.json of finished runs (score_sequence.py writes it).
1. Each target of a sequence against the runs that shape only this target from
   the block (their score.json).  Seeds differ, so the groups are not paired.
   The first target of a sequence also starts from the block: it is the control.
2. SC3 against S2, paired by sequence, seed and target.
Differences come with a 95% bootstrap interval of the mean.  In 2 whole runs
are drawn again, because the four targets of one run depend on each other.

Usage: compare_sequence.py [--sc3 E-372 --s2 E-373]
"""
import argparse
import json

import numpy as np

import run_dirs

SINGLE = {"sc3": ["E-336"], "s2": ["E-280", "E-281", "E-282", "E-283"]}


def interval(draws):
    return "[{:+.2f}, {:+.2f}]".format(*np.percentile(draws, [2.5, 97.5]))


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--sc3", default="E-372")
    ap.add_argument("--s2", default="E-373")
    ap.add_argument("--logs", default=run_dirs.LOGS)
    a = ap.parse_args()
    rng = np.random.default_rng(0)
    single = [json.load(open(f)) for f in run_dirs.files("score.json", a.logs)]
    runs = [json.load(open(f))
            for f in run_dirs.files("score_sequence.json", a.logs)]
    T = {}
    for method, exp in (("sc3", a.sc3), ("s2", a.s2)):
        mine = [r for r in runs if r["exp"] == exp]
        short = [r["run"] for r in mine
                 if len(r["phases"]) < 4 or not all(p["done"] for p in r["phases"])]
        print(f"\n{method} ({exp}): {len(mine)} runs, unfinished: {short or 'none'}")
        cells = {}
        for r in mine:
            seq = r["config"][:4]
            for k, p in enumerate(r["phases"]):
                if not p["done"]:
                    continue
                before = r["phases"][k - 1]["target"] if k else "block"
                cells.setdefault((seq, k, before, p["target"]), []).append(p)
                T[method, seq, r["seed"], k] = p["Tf"]
        later = []
        for (seq, k, before, target), ps in sorted(cells.items()):
            ref = [s for s in single if s["exp"] in SINGLE[method]
                   and s["target"] == target and s["t_end"] >= 59]
            x, y = (np.array([p["Tf"] for p in g]) for g in (ps, ref))
            d = (rng.choice(x, (10000, len(x))).mean(1)
                 - rng.choice(y, (10000, len(y))).mean(1))
            if k:
                later.append((x.mean() - y.mean(), d))
            hits = [sum(p["success"] is not None for p in g) for g in (ps, ref)]
            C = [np.mean([p["C"] for p in g]) for g in (ps, ref)]
            print(f"  {seq} {k + 1}. {before:>14} -> {target:14} T {x.mean():.2f} "
                  f"({hits[0]}/{len(x)}, C {C[0]:.2f}) | from the block "
                  f"{y.mean():.2f} ({hits[1]}/{len(y)}, C {C[1]:.2f}) | "
                  f"{x.mean() - y.mean():+.2f} {interval(d)}")
        if later:
            # The cells are treated as independent here.
            print(f"  targets 2 to 4, mean difference "
                  f"{np.mean([m for m, _ in later]):+.2f} "
                  f"{interval(np.mean([d for _, d in later], 0))}")
    pairs = {}
    for (method, *key), v in T.items():
        if method == "sc3" and ("s2", *key) in T:
            pairs.setdefault(tuple(key[:2]), {})[key[2]] = v - T[("s2", *key)]
    if pairs:
        print("\nSC3 minus S2, final T")
        D = [list(v.values()) for v in pairs.values()]
        idx = rng.integers(0, len(D), (10000, len(D)))
        sums, ns = np.array([sum(v) for v in D]), np.array([len(v) for v in D])
        flat = sum(D, [])
        print(f"  all {len(flat)} pairs of {len(D)} runs: {np.mean(flat):+.2f} "
              f"{interval(sums[idx].sum(1) / ns[idx].sum(1))}, SC3 lower in "
              f"{sum(v < 0 for v in flat)}")
        for k in range(4):
            v = [p[k] for p in pairs.values() if k in p]
            print(f"  target {k + 1}: {np.mean(v):+.2f} (n={len(v)})")


if __name__ == "__main__":
    main()
