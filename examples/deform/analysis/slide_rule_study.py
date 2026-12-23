#!/usr/bin/env python3
"""T-080: can a slide rule replace the motion of the support nodes, on the dough
it was fitted on and on others?

The rule (configs _slide<d>, make_material_configs.sh): a push dents the dough by
up to d mm, the rest of its way moves the whole dough.  All candidate strokes were
simulated with each material (oracle_study.py), so the rule can be scored for
every d.  Three ways to choose d: on the original dough; again for each material
on the other three runs; and the best in sample.  Compared with the reduced model
with rescaled constants, on the states after 5 s.

Usage: slide_rule_study.py --out <oracle dir> <run_dir> ...   (after
oracle_study.py strokes --variants _slide2 ... _slide32)
"""
import argparse
import os.path as op
import sys

import numpy as np
from scipy.stats import spearmanr

sys.path.insert(0, op.dirname(op.abspath(__file__)))
import oracle_study  # noqa: E402

RULES = [f"_slide{d}" for d in (2, 4, 8, 12, 16, 24, 32)]


def states(a, material, variant):
    """(run, t): rank correlation, gain of the first choice, best gain."""
    out = {}
    for d in a.runs:
        name = op.basename(d.rstrip("/"))
        S, G = oracle_study.gains(argparse.Namespace(out=a.out, material=material), d)
        V = np.load(op.join(a.out, name + variant + ".npz"))["S"]
        for t, g in G.items():
            if t < 5:
                continue
            s, w = S[S[:, 0] == t], V[np.abs(V[:, 0] - t) < 1e-3]
            key = {(int(x[1]), int(x[2]), *np.round(x[5:8], 4)): x for x in w}
            pick = [key.get((int(x[1]), int(x[2]), *np.round(x[5:8], 4))) for x in s]
            ok = np.array([p is not None for p in pick])
            assert ok.mean() > 0.9, (d, variant, t)
            pred, J = np.array([p[3] - p[4] for p in pick if p is not None]), g.sum(1)[ok]
            out[name, t] = spearmanr(pred, J)[0], J[np.argmax(pred)], J.max()
    return out


def summary(X):
    X = np.array(X)
    return np.median(X[:, 0]), 100 * X[:, 1].sum() / X[:, 2].sum(), 100 * np.mean(X[:, 1] < 0)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("runs", nargs="+")
    p.add_argument("--out", required=True)
    a = p.parse_args()
    rng = np.random.default_rng(0)
    fitted = None
    for m in ("", *oracle_study.MATERIALS):
        T = {v: states(a, m, v) for v in RULES}
        M = states(a, m, "_" + m if m else "")
        ks = sorted(M)

        def gain(v, keys):
            return summary([T[v][k] for k in keys])[1]
        print(f"== {m or 'original'}: model rank %.2f gain %.0f harm %.0f"
              % summary([M[k] for k in ks]))
        print("   gain by d:", {v[6:]: round(gain(v, ks)) for v in RULES})
        others = {r: max(RULES, key=lambda v: gain(v, [k for k in ks if k[0] != r]))
                  for r in {k[0] for k in ks}}
        best = max(RULES, key=lambda v: gain(v, ks))
        fitted = fitted or best
        rows = [(f"d of the original dough ({fitted[6:]} mm)", {k: fitted for k in ks}),
                ("d fitted again, on the other runs", {k: others[k[0]] for k in ks}),
                (f"d best in sample ({best[6:]} mm)", {k: best for k in ks})]
        A = np.array([M[k] for k in ks])
        i = rng.integers(len(A), size=(4000, len(A)))
        for name, v in rows:
            C = np.array([T[v[k]][k] for k in ks])
            ds = 100 * (C[i, 1] - A[i, 1]).sum(1) / A[i, 2].sum(1)
            dr = np.median(C[i, 0] - A[i, 0], 1)
            print(f"   {name:36s} rank %.2f gain %3.0f harm %2.0f | minus model: " % summary(C)
                  + "gain %3.0f [%.0f, %.0f], rank %.2f [%.2f, %.2f]" % (
                      100 * (C[:, 1] - A[:, 1]).sum() / A[:, 2].sum(),
                      *np.quantile(ds, [.025, .975]), np.median(C[:, 0] - A[:, 0]),
                      *np.quantile(dr, [.025, .975])))


if __name__ == "__main__":
    main()
