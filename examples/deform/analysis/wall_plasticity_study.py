#!/usr/bin/env python3
"""T-101: does a network that yields predict strokes against the wall better?

At the wall the dough is squeezed between tool and wall, which a rigid body
cannot represent, yet every wall run used stiff networks (joints 8 or 1000 times
the dough's strength).  Same method as plasticity_study.py: executed C3-mode
steps of logged runs, the repaired model of node_motion_study.py follows the true
EE path, its particles are compared with the true ones.  The model gets the wall
(y = 0.285 m, face to -y) and the particles stop at it, as in the controller.

A step counts as "against the wall" if the EE moves at least 3 mm towards the wall
and mostly that way, starts on the free side, and dough lies within 3 mm of the wall
at the EE's height and width.  All other pushes are the comparison.

Rule, fixed before the first result: closed-loop runs with a softer network only if,
on the steps against the wall, some multiplier below 1000 has a particle error at
least 5% lower than multiplier 1000, with a 95% interval of the paired difference
(resampled by run) that excludes 0, and a rank correlation of dT2 not lower.

RESULT (~/logs/wall_plasticity; the 20 runs of E-309 and E-340 with a wall, 294 steps
against it): NO GO.  Particle error at multiplier 1000: 1.574 mm; 8 the same; 2 +0.5%;
1 +8.6% (interval of the difference 0.07 to 0.22 mm), though multiplier 1 ranks the
steps a bit better (0.81 against 0.77).  Without the wall in the model the error is
19% higher (0.20 to 0.43 mm).

Usage: node_motion_study.py --cache <dir> --replay <run_dir> ...
       wall_plasticity_study.py --cache <dir> [--jobs 8]
"""
import os
os.environ.setdefault("OPENBLAS_NUM_THREADS", "1")
os.environ.setdefault("OMP_NUM_THREADS", "1")
import argparse
import glob
import multiprocessing as mp
import os.path as op

import numpy as np
from scipy.stats import spearmanr

import node_motion_study as nm

WALL = 0.285
MULT = [1, 2, 8, 1000]  # the dumps were made with 8
TARGET = nm.sd.MeshTarget(nm.sd.load_obj(op.join(nm.sr.TARGET_DIR, "bar_x10_wall.obj")))


def t2(P):
    return 1e6 * TARGET.particle_distance(P)


def evaluate(job):
    path, i = job
    z = np.load(path)
    P0, P1, ee = z["P0"][i], z["P1"][i], z["ee"][i]
    e = ee[-1] - ee[0]
    if -e[2] >= 0.7 * np.linalg.norm(e):
        kind = 2  # press
    else:
        near = (np.abs(P0[:, 0] - ee[-1][0]) < 0.02) & (np.abs(P0[:, 2] - ee[-1][2]) < 0.02)
        kind = int(e[1] > max(3e-3, 0.7 * np.linalg.norm(e)) and ee[0][1] < WALL
                   and near.any() and P0[near, 1].max() > WALL - 3e-3)
    b = t2(P0)
    row = [int(op.basename(path)[:6]), kind, z["t"][i], t2(P1) - b,
           1e3 * np.sqrt(((P1 - P0) ** 2).sum(1).mean())]
    M = nm.Model(z, i)
    for m, wall in [(m, WALL) for m in MULT] + [(1000, None)]:
        n = M.rollout(ee, P0, **dict(nm.NEW, joints=m / 8, wall=wall))
        if n is None:
            row += [np.nan] * 2
            continue
        S = nm.skin(P0, n[0], n[-1])
        if kind != 2:
            S = nm.slide(S, ee, a=nm.SPREAD, d0=1.0)
        G = nm.flow(nm.imprint(S, ee), S, ee)
        if wall:
            inside = G[:, 1] > WALL
            G[inside, 1] = np.minimum(G[inside, 1], np.maximum(P0[inside, 1], WALL))
        row += [t2(G) - b, 1e3 * np.sqrt(((G - P1) ** 2).sum(1).mean())]
    return row


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--cache", required=True)
    ap.add_argument("--jobs", type=int, default=8)
    a = ap.parse_args()
    jobs = [(f, i) for f in sorted(glob.glob(op.join(a.cache, "0*.npz"))) for i in range(len(np.load(f)["t"]))]
    with mp.Pool(a.jobs) as pool:
        R = np.array(pool.map(evaluate, jobs, chunksize=2), float)
    np.save(op.join(a.cache, "rows.npy"), R)
    names = [f"multiplier {m}" for m in MULT] + ["1000, no wall"]
    rng = np.random.default_rng(0)
    for kind, label in ((1, "against the wall"), (0, "other pushes"), (2, "presses")):
        A = R[(R[:, 1] == kind) & ~np.isnan(R).any(1)]
        print(f"\n{label}: {len(A)} steps of {len(set(A[:, 0]))} runs ({(R[:, 1] == kind).sum() - len(A)} unsolved), "
              f"particles move {A[:, 4].mean():.2f} mm, dT2 {A[:, 3].mean():+.2f} mm^2")
        runs = [A[A[:, 0] == r] for r in sorted(set(A[:, 0]))]
        for k, name in enumerate(names):
            d, p, ref = A[:, 5 + 2 * k], A[:, 6 + 2 * k], A[:, 12]
            q = [(lambda B: (B[:, 6 + 2 * k] - B[:, 12]).mean())(np.vstack([runs[j] for j in rng.integers(len(runs), size=len(runs))]))
                 for _ in range(2000)]
            print(f"  {name:16} particle err {p.mean():.3f} mm ({100 * (p.mean() / ref.mean() - 1):+5.1f}%, "
                  f"{(p - ref).mean():+.3f} [{np.quantile(q, .025):+.3f}, {np.quantile(q, .975):+.3f}]) | "
                  f"dT2 rms err {np.sqrt(((d - A[:, 3]) ** 2).mean()):.2f}, rank corr {spearmanr(d, A[:, 3]).statistic:.3f}")


if __name__ == "__main__":
    main()
