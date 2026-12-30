#!/usr/bin/env python3
"""T-105: does a planner need yielding joints to bend a flat bar into an L or a U?

Closed loop: draw side pushes, predict each one with a reduced model of
bend_study.py, carry out the one with the lowest predicted cost in the MPM
simulator (stroke_oracle), and plan again from the new particles.  Holding still
is always a candidate; when it wins, new pushes are drawn at the next step.
Every model sees the same bars, targets, cost, number of pushes and random
numbers, so the models are the only difference:
  3x1      three blocks along the bar, joints at the dough's strength
  3x1000   the same blocks, joints that do not yield
  rigid    one block that does not yield
The nodes follow the particles by a least-squares fit at every step.
The cost is the shape error itself: the mean squared distance from the dough to
the target and back; it does not use which particle belongs where.
The targets are the settled bar with a bend of 90 degrees over 5 cm: L (in the
middle) or U (at a quarter and at three quarters).  One part of each target lies
where the bar lies, so friction has to hold it while another part bends.

THE RULE, fixed on Dec 29, 2026, before any result (seeds 0 to 4, cases L on bar16,
L and U on bar20, 15 pushes): GO for the C++ planner (T-106) if the final shape
error of 3x1 is at least 15% lower than that of 3x1000 and also than that of
rigid, each with a 95% interval of the paired difference that excludes 0.

RESULT (~/logs/bend_control/r1): NO GO.  Final error 5.39 mm with 3x1, 5.16 with
3x1000 (difference +0.23, 95% interval -0.20 to +0.67) and 5.41 with rigid (-0.01,
-0.55 to +0.53).  All three bend the bars into an L or a U from about 15 to 34 mm
of error.  Looked at only afterwards, so exploratory: 3x1 is faster than 3x1000
(30% of the start error after 7.6 against 9.7 pushes, 95% interval of the
difference -3.9 to -0.6), but not clearly faster than rigid (8.7 pushes).

Usage: bend_control.py run|table --out <dir> [--seeds 5] [--pushes 15]
"""
import argparse
import multiprocessing as mp
import os
import os.path as op
import sys
import time
from concurrent.futures import ThreadPoolExecutor

os.environ.setdefault("OMP_NUM_THREADS", "1")
import numpy as np  # noqa: E402
from scipy.spatial import cKDTree  # noqa: E402

sys.path.insert(0, op.dirname(op.abspath(__file__)))
import bend_study as b  # noqa: E402
import oracle_study as os_  # noqa: E402

CASES = [("bar16", "L"), ("bar20", "L"), ("bar20", "U")]
MODELS = {"3x1": (3, 1), "3x1000": (3, 1000), "rigid": (1, 1000)}
CANDIDATES, ARC = 64, 0.05
HOLD = 0.05  # still at the end of a push, then back the same way [s]
BACK = 0.4   # speed of the way back [m/s]


def bend_map(P, places):
    """The bar with a left turn of 90 degrees around each place [m from middle]."""
    s, w = P[:, 0] - b.XY[0], P[:, 1] - b.XY[1]
    grid = np.linspace(-0.13, 0.13, 2601)
    th = sum(np.clip((grid - p) / ARC + 0.5, 0, 1) for p in places) * np.pi / 2
    if len(places) == 2:
        th = th - np.pi / 2  # the part between the bends stays
    d = grid[1] - grid[0]
    x = np.cumsum(np.cos(th)) * d
    y = np.cumsum(np.sin(th)) * d
    still = len(grid) // 2 if len(places) == 2 else 0
    x, y = x - x[still] + grid[still], y - y[still]
    X, Y, T = (np.interp(s, grid, v) for v in (x, y, th))
    return np.column_stack([X - w * np.sin(T) + b.XY[0], Y + w * np.cos(T) + b.XY[1], P[:, 2]])


def error(P, tree, G):
    """Two-sided RMS distance [mm]."""
    a = tree.query(P)[0]
    c = cKDTree(P).query(G)[0]
    return 1e3 * np.sqrt(((a ** 2).mean() + (c ** 2).mean()) / 2)


def pushes(P, rng, n):
    out = []
    z = max(b.TABLE + b.R + 0.001, b.TABLE + 0.45 * (P[:, 2].max() - b.TABLE))
    while len(out) < n:
        a = rng.uniform(0, 2 * np.pi)
        u = np.array([np.cos(a), np.sin(a), 0])
        c = np.r_[P[rng.integers(len(P)), :2], z]
        d = P - c
        s = d @ u
        lat = b.R ** 2 - (d ** 2).sum(1) + s ** 2
        s0 = (s[lat > 0] - np.sqrt(lat[lat > 0])).min()
        A = c + (s0 - 0.001) * u
        out.append(np.array([A, A + (0.001 + rng.uniform(0.005, 0.04)) * u]))
    return out


def predict(job):
    """The predicted error of one push."""
    C, P, X, ee, G = job
    V = np.zeros_like(X)
    dist = np.linalg.norm(ee[1] - ee[0])
    K = max(1, round(dist / b.SPEED / b.DT))
    path = np.linspace(ee[0], ee[1], K + 1)
    e = (ee[1] - ee[0]) / dist
    w_p = C.W[np.argmin(np.linalg.norm(P - path[0], axis=1))]
    rest = P - C.W @ X
    for k in range(K):
        F = max(b.PRESSURE * b.contact_area(C.W @ X + rest, path[k + 1], e), 0.05)
        V = C.step(X, V, (path[k + 1] - path[k]) / b.DT, w_p, F)
        X = X + b.DT * V
    Q = b.imprint(C.W @ X + rest, np.linspace(ee[0], ee[1], 6))
    return error(Q, cKDTree(G), G)


def run(a):
    os.makedirs(a.out, exist_ok=True)
    up = np.array([[0, *b.XY, 0.25, *np.zeros(6)]])
    start = {k: os_.simulate([(b.bar(v), 0.4, 10, 2000, 200, up)], a.out, "start_" + k)[0][0]
             for k, v in b.BARS.items()}
    runs = []
    for (bar, shape), seed, m in [(c, s, m) for c in CASES for s in range(a.seeds) for m in MODELS]:
        P = start[bar]
        L = b.BARS[bar][0]
        G = bend_map(P, [0] if shape == "L" else [-L / 4, L / 4])
        C = b.Chain(P, *MODELS[m])
        runs.append(dict(key=f"{bar}_{shape}_{seed}_{m}", bar=bar, seed=seed, C=C, P=P, G=G,
                         tree=cKDTree(G), log=[error(P, cKDTree(G), G)], Ps=[P], ways=[], said=[]))
    T = 0.041 / b.SPEED + HOLD + 0.041 / BACK + 0.02
    with mp.Pool(a.jobs) as pool:
        for step in range(a.pushes):
            t0, jobs = time.time(), []
            for r in runs:
                rng = np.random.default_rng([r["seed"], step])
                r["c"] = pushes(r["P"], rng, CANDIDATES)
                X = np.linalg.lstsq(r["C"].W, r["P"], rcond=None)[0]
                X[r["C"].low, 2] = b.TABLE
                jobs += [(r["C"], r["P"], X, c, r["G"]) for c in r["c"]]
            J = np.array(pool.map(predict, jobs, chunksize=16)).reshape(len(runs), -1)
            t1, sims, who = time.time(), [], []
            for r, j in zip(runs, J):
                i = int(np.argmin(j))
                if j[i] >= r["log"][-1]:
                    r["ways"].append(np.zeros((2, 3)))
                    r["said"].append(r["log"][-1])
                    r["log"].append(r["log"][-1])
                    r["Ps"].append(r["P"])
                    continue
                A, B = r["c"][i]
                D = np.linalg.norm(B - A) / b.SPEED
                # to the middle, by whole grid cells, so that the layout has room
                go = np.r_[np.round((b.XY - (r["P"].min(0) + r["P"].max(0))[:2] / 2) / 0.016) * 0.016, 0]
                A, B = A + go, B + go
                v = (B - A) / D
                # the velocity of a knot is that of the segment that ends there
                rows = np.array([[0, *A, *v], [D, *B, *v], [D + HOLD, *B, *(0 * v)],
                                 [D + HOLD + D * b.SPEED / BACK, *A, *(-v * BACK / b.SPEED)]])
                sims.append((r["P"] + go, T, 10, 2e4, 900, np.column_stack([rows, np.zeros((4, 3))])))
                sims.append((sims[-1][0], T, 10, 2000, 200, up))
                who.append((r, r["c"][i], j[i]))
            # one process per bar: a scene holds jobs of equal particle count
            res = [None] * len(sims)
            with ThreadPoolExecutor() as ex:
                parts = {}
                for bar in b.BARS:
                    idx = [i for i in range(len(sims)) if who[i // 2][0]["bar"] == bar]
                    if idx:
                        js = [sims[i] for i in idx]
                        parts[bar] = idx, ex.submit(os_.simulate, js, a.out, "tmp_" + bar, b.apart(js))
                for idx, f in parts.values():
                    for i, x in zip(idx, f.result()):
                        res[i] = x
            for k, (r, c, j) in enumerate(who):
                r["P"] = r["P"] + res[2 * k][0] - res[2 * k + 1][0]
                r["P"][:, 2] = np.maximum(r["P"][:, 2], b.TABLE)
                r["Ps"].append(r["P"])
                r["ways"].append(c)
                r["said"].append(j)
                r["log"].append(error(r["P"], r["tree"], r["G"]))
            print(f"{step + 1:2d}: " + "  ".join(
                f"{m} {np.mean([r['log'][-1] for r in runs if r['key'].endswith('_' + m)]):.2f}" for m in MODELS)
                + f"  ({len(who)} pushes, plan {t1 - t0:.0f} s, simulate {time.time() - t1:.0f} s)", flush=True)
            np.savez(op.join(a.out, "runs.npz"), **{r["key"] + "/" + k: np.array(r[k]) for r in runs
                                                   for k in ("log", "Ps", "G", "ways", "said")})
    table(a)


def table(a):
    z = np.load(op.join(a.out, "runs.npz"))
    E = {k[:-4]: z[k] for k in z.files if k.endswith("/log")}
    seeds = sorted({int(k.split("_")[2]) for k in E})
    rng = np.random.default_rng(0)
    f = {m: np.array([[E[f"{c}_{s}_{q}_{m}"][-1] for q in seeds] for c, s in CASES]) for m in MODELS}
    for i, (c, s) in enumerate(CASES):
        start = E[f"{c}_{s}_{seeds[0]}_rigid"][0]
        print(f"{c} {s}: start {start:.2f} mm, final " + ", ".join(
            f"{m} {f[m][i].mean():.2f} ({np.round(f[m][i], 1)})" for m in MODELS))
    for o in ("3x1000", "rigid"):
        d = (f["3x1"] - f[o]).ravel()
        q = d[rng.integers(len(d), size=(10000, len(d)))].mean(1)
        print(f"3x1 against {o}: {f['3x1'].mean():.2f} against {f[o].mean():.2f} mm "
              f"({100 * (f['3x1'].mean() / f[o].mean() - 1):+.0f}%), difference {d.mean():+.2f} "
              f"[{np.quantile(q, .025):+.2f}, {np.quantile(q, .975):+.2f}], better in {(d < 0).sum()} of {len(d)}")
    for m in MODELS:
        p = np.concatenate([z[f"{c}_{s}_{q}_{m}/said"] - E[f"{c}_{s}_{q}_{m}"][1:] for c, s in CASES for q in seeds])
        print(f"{m}: predicted minus reached error after a push {p.mean():+.2f} mm, RMS {np.sqrt((p ** 2).mean()):.2f}")


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("stage", choices=["run", "table"])
    ap.add_argument("--out", required=True)
    ap.add_argument("--seeds", type=int, default=5)
    ap.add_argument("--pushes", type=int, default=15)
    ap.add_argument("--jobs", type=int, default=8)
    a = ap.parse_args()
    dict(run=run, table=table)[a.stage](a)
