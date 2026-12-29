#!/usr/bin/env python3
"""T-093: two experiments with the same sequences of targets, in pairs.

Mean difference of the final T [mm], first minus second, over the pairs with
the same sequence, seed and target.  The 95% interval draws whole pairs of runs
again within each sequence, because the targets of one run depend on each other.

Usage: paired_sequence.py E-376 E-372   (after score_sequence.py)
"""
import json
import sys

import numpy as np

import run_dirs


def load(exp):
    out = {}
    for f in run_dirs.files("score_sequence.json"):
        s = json.load(open(f))
        if s["exp"] == exp and all(p["done"] for p in s["phases"]):
            key = tuple(p["target"] for p in s["phases"]), s["seed"]
            assert key not in out, (exp, key, "twice")
            out[key] = [p["Tf"] for p in s["phases"]], [
                p["success"] is not None for p in s["phases"]]
    return out


def main():
    a, b = (load(e) for e in sys.argv[1:3])
    both = sorted(set(a) & set(b))
    print(f"{sys.argv[1]} {len(a)} runs, {sys.argv[2]} {len(b)}, "
          f"{len(both)} pairs")
    D = {}
    for k in both:
        D.setdefault(k[0], []).append(np.subtract(a[k][0], b[k][0]))
        print(" ", k[0][0][:4], k[1], np.round(D[k[0]][-1], 2))
    D = [np.array(d) for d in D.values()]
    rng = np.random.default_rng(0)
    for name, col in (("all", [0, 1, 2, 3]), ("targets 2-4", [1, 2, 3]),
                      ("1", [0]), ("2", [1]), ("3", [2]), ("4", [3])):
        def mean(ds):
            return np.concatenate(ds)[:, col].mean()
        draws = [mean([d[rng.integers(0, len(d), len(d))] for d in D])
                 for _ in range(4000)]
        ok = [sum(x[k][1][c] for k in both for c in col) for x in (a, b)]
        lo, hi = np.percentile(draws, [2.5, 97.5])
        print(f"{name:12} {mean(D):+.2f} [{lo:+.2f}, {hi:+.2f}]   reach 6 mm "
              f"{ok[0]} and {ok[1]} of {len(both) * len(col)}")


if __name__ == "__main__":
    main()
