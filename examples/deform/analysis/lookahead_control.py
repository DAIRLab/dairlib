#!/usr/bin/env python3
"""T-097, first step: does planning two pushes ahead bend a bar better than one?

Closed loop as in bend_control.py (random pushes, reduced model, simulator
carries out the best, plan again), but with pushes up to 110 mm, for the 20 cm
bar to an L and a U.  All arms use the same model (three blocks, joints that do
not yield, the best one of T-105) and the same cost, and differ in the choice:
  one    the best of 64 pushes by the error after it
  more   the best of 448 pushes by the error after it (same work as "two")
  two    64 pushes; for the best 8 and 8 random others, 24 second pushes each;
         the first push of the best pair is carried out, then all is planned anew.
         For the last push, where no second one follows, it chooses as "more".

THE RULE, fixed on Dec 30, 2026, before any run (seeds 0 to 4, 8 pushes): GO for
two visits ahead in the C++ planner if the final error of "two" is at least 10%
lower than that of "more" over the ten pairs, with a 95% interval of the paired
difference that excludes 0.  Otherwise NO GO.  Also reported: the error after 3
pushes, and the paper's T against the target mesh.

RESULT (~/logs/lookahead_control/r1): NO GO.  Final error 6.52 mm with "two"
against 6.04 with "more" (difference +0.48, 95% interval -1.02 to +2.17) and 7.16
with "one".  "two" is much slower: 13.8 against 7.7 mm after 3 pushes.  Looked at
only afterwards: "more" ends 1.12 mm lower than "one" (0.07 to 2.18), so more
candidates help here, which leads to the test of 36 instead of 12 start locations
on the arm (E-389).  From push 5 on, the bars lay in the middle of the grid,
because the layout had no room before.  The same six pushes at both places end with
errors within 0.18 mm of each other (mean 0.03); a shift by one grid cell does as
much, so this is rounding, not the place.
"""
import argparse
import multiprocessing as mp
import os
import os.path as op
import sys
import time

os.environ.setdefault("OMP_NUM_THREADS", "1")
import numpy as np  # noqa: E402
from scipy.spatial import cKDTree  # noqa: E402

sys.path.insert(0, op.dirname(op.abspath(__file__)))
import bend_control as bc  # noqa: E402
import bend_study as b  # noqa: E402
import oracle_study as os_  # noqa: E402
import push_lookahead as pl  # noqa: E402
import shape_distance as sd  # noqa: E402

CASES, ARMS = ("L", "U"), ("one", "more", "two")
FIRST, MORE, SECOND, BEST, OTHERS = 64, 448, 24, 8, 8
LONGEST = 0.11
MIDDLE = np.array([0.512, 0.512])  # of the grid: room for long pushes on every side [m]
pl.UP = np.array([[0, *MIDDLE, 0.25, *np.zeros(6)]])


def after(C, P, ee):
    """Predicted particles after one push (bend_control.predict, but the shape)."""
    X = np.linalg.lstsq(C.W, P, rcond=None)[0]
    X[C.low, 2] = b.TABLE
    V, dist = np.zeros_like(X), np.linalg.norm(ee[1] - ee[0])
    K = max(1, round(dist / b.SPEED / b.DT))
    path, e = np.linspace(ee[0], ee[1], K + 1), (ee[1] - ee[0]) / dist
    w_p = C.W[np.argmin(np.linalg.norm(P - path[0], axis=1))]
    rest = P - C.W @ X
    for k in range(K):
        F = max(b.PRESSURE * b.contact_area(C.W @ X + rest, path[k + 1], e), 0.05)
        V = C.step(X, V, (path[k + 1] - path[k]) / b.DT, w_p, F)
        X = X + b.DT * V
    return b.imprint(C.W @ X + rest, np.linspace(ee[0], ee[1], 6))


def score(job):
    """Error after a push, or the lowest one after a second push from there."""
    C, P, ee, G, tree, seed = job
    Q = after(C, P, ee)
    if seed is None:
        return bc.error(Q, tree, G)
    ways = pl.pushes(Q, np.random.default_rng(seed), SECOND, LONGEST)
    return min(bc.error(after(C, Q, w), tree, G) for w in ways)


def simulate(jobs, out, name):
    """push_lookahead.simulate; jobs that do not fit on one grid layout are split."""
    try:
        return pl.simulate(jobs, out, name)
    except ValueError:
        if len(jobs) == 1:
            raise
        k = len(jobs) // 2
        return simulate(jobs[:k], out, name) + simulate(jobs[k:], out, name)


def run(a):
    os.makedirs(a.out, exist_ok=True)
    P = os_.simulate([(b.bar(b.BARS["bar20"]), 0.4, 10, 2000, 200, np.array([[0, *b.XY, 0.25, *np.zeros(6)]]))], a.out, "start")[0][0]
    runs, C = [], b.Chain(P, 3, 1000)
    for shape in CASES:
        G = bc.bend_map(P, [0] if shape == "L" else [-0.05, 0.05])
        tree = cKDTree(G)
        for seed in range(a.seeds):
            for arm in ARMS:
                runs.append(dict(key=f"{shape}_{seed}_{arm}", seed=seed, arm=arm, G=G, tree=tree, P=P,
                                 log=[bc.error(P, tree, G)], Ps=[P], ways=[], said=[]))
    done = 0
    if a.resume:  # the random numbers depend only on seed and step
        z = np.load(op.join(a.out, "runs.npz"))
        for r in runs:
            r["log"], r["said"] = list(z[r["key"] + "/log"]), list(z[r["key"] + "/said"])
            r["Ps"], r["ways"] = list(z[r["key"] + "/Ps"]), list(z[r["key"] + "/ways"])
            r["P"], done = r["Ps"][-1], len(r["log"]) - 1
    with mp.Pool(a.jobs) as pool:
        for step in range(done, a.pushes):
            t0, jobs, last = time.time(), [], step == a.pushes - 1
            for r in runs:
                # the first 64 pushes are the same in every arm as long as the bars are
                n = FIRST if r["arm"] == "one" or (r["arm"] == "two" and not last) else MORE
                r["c"] = pl.pushes(r["P"], np.random.default_rng([r["seed"], step]), n, LONGEST)
                jobs += [(C, r["P"], w, r["G"], r["tree"], None) for w in r["c"]]
            J = np.array(pool.map(score, jobs, chunksize=16))
            for r in runs:
                r["j"], J = J[:len(r["c"])], J[len(r["c"]):]
                r["hold"] = r["log"][-1]
            if not last:
                two, jobs = [r for r in runs if r["arm"] == "two"], []
                for r in two:
                    order = np.argsort(r["j"])
                    rng = np.random.default_rng([r["seed"], step, 1])
                    r["keep"] = np.r_[order[:BEST], rng.choice(order[BEST:], OTHERS, replace=False)]
                    jobs += [(C, r["P"], r["c"][i], r["G"], r["tree"], [r["seed"], step, 2, int(i)]) for i in r["keep"]]
                J = np.array(pool.map(score, jobs, chunksize=1)).reshape(len(two), -1)
                for r, j in zip(two, J):
                    r["c"], r["j"] = [r["c"][i] for i in r["keep"]], j
            t1, sims, who = time.time(), [], []
            for r in runs:
                i = int(np.argmin(r["j"]))
                r["said"].append(min(r["j"][i], r["hold"]))
                if r["j"][i] >= r["hold"]:
                    r["ways"].append(np.zeros((2, 3)))
                    continue
                r["ways"].append(r["c"][i])
                lo, hi = r["P"].min(0), r["P"].max(0)
                go = np.r_[np.round((MIDDLE - (lo + hi)[:2] / 2) / 0.016) * 0.016, 0]
                sims.append((r["P"] + go, r["c"][i] + go))
                who.append((r, go))
            for (r, go), Q in zip(who, simulate(sims, a.out, "tmp")):
                r["P"] = Q - go
            for r in runs:
                r["Ps"].append(r["P"])
                r["log"].append(bc.error(r["P"], r["tree"], r["G"]))
            print(f"{step + 1:2d}: " + "  ".join(
                f"{m} {np.mean([r['log'][-1] for r in runs if r['arm'] == m]):.2f}" for m in ARMS)
                + f"  ({len(who)} pushes, plan {t1 - t0:.0f} s, simulate {time.time() - t1:.0f} s)", flush=True)
            np.savez(op.join(a.out, "runs.npz"), **{r["key"] + "/" + k: np.array(r[k]) for r in runs
                                                   for k in ("log", "Ps", "G", "ways", "said")})
    table(a)


def paper_T(job):
    shape, P = job
    mesh = sd.MeshTarget(sd.load_obj(op.join(op.dirname(op.abspath(__file__)), "../targets", f"bar20_{shape}.obj")))
    return 1e3 * float(np.sqrt(mesh.particle_distance(P)))


def table(a):
    z = np.load(op.join(a.out, "runs.npz"))
    seeds = sorted({int(k.split("_")[1]) for k in z.files if k.endswith("/log")})
    with mp.Pool(a.jobs) as pool:
        T = iter(pool.map(paper_T, [(c, z[f"{c}_{s}_{m}/Ps"][-1]) for m in ARMS for c in CASES for s in seeds]))
    F = {}
    for name, f in (("error after 3 pushes", lambda k: z[k + "/log"][min(3, len(z[k + "/log"]) - 1)]),
                    ("final error", lambda k: z[k + "/log"][-1]), ("final T", lambda k: next(T))):
        F = {m: np.array([[f(f"{c}_{s}_{m}") for s in seeds] for c in CASES]) for m in ARMS}
        print(name)
        for m in ARMS:
            print(f"  {m:5s} " + "  ".join(f"{c} {v.mean():5.2f} {v.round(1)}" for c, v in zip(CASES, F[m])))
        for o in ("more", "one"):
            d = F["two"] - F[o]
            rng = np.random.default_rng(0)
            q = np.hstack([v[rng.integers(len(v), size=(10000, len(v)))] for v in d]).mean(1)
            print(f"  two against {o}: {100 * (F['two'].mean() / F[o].mean() - 1):+.0f}%, {d.mean():+.2f} "
                  f"[{np.quantile(q, .025):+.2f}, {np.quantile(q, .975):+.2f}], lower in {(d < 0).sum()} of {d.size}")
    for m in ARMS[:2]:
        p = np.concatenate([z[f"{c}_{s}_{m}/said"] - z[f"{c}_{s}_{m}/log"][1:] for c in CASES for s in seeds])
        print(f"{m}: predicted minus reached error after a push {p.mean():+.2f} mm, RMS {np.sqrt((p ** 2).mean()):.2f}")


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("stage", choices=["run", "table"])
    ap.add_argument("--out", required=True)
    ap.add_argument("--seeds", type=int, default=5)
    ap.add_argument("--pushes", type=int, default=8)
    ap.add_argument("--jobs", type=int, default=12)
    ap.add_argument("--resume", action="store_true")
    a = ap.parse_args()
    dict(run=run, table=table)[a.stage](a)
