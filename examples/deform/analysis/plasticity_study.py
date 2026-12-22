#!/usr/bin/env python3
"""T-067: does the plasticity of the 8-node network matter for its predictions?

The joints between the 8 nodes have 8 times the simulator's modulus and yield
stress (sim_to_control_stiffness_multiplier), so the network may act like a
rigid body with a plastic dent at p.  This scales the yield forces of those
joints in the repaired model of node_motion_study.py (same cached states, same
measures) and also reports how much the network itself deforms.

Usage: plasticity_study.py --cache <dir> [--every 6] [--jobs 10]
"""
import os
os.environ.setdefault("OPENBLAS_NUM_THREADS", "1")
os.environ.setdefault("OMP_NUM_THREADS", "1")
import argparse
import glob
import multiprocessing as mp
import os.path as op
import time

import numpy as np

import node_motion_study as nm

NEW = nm.NEW
# multiplier m: joint yields scale by m / 8 (the dumps were made with 8)
VARIANTS = {
    "multiplier 1": dict(NEW, joints=1 / 8),
    "multiplier 2": dict(NEW, joints=2 / 8),
    "multiplier 8 (surf21)": dict(NEW, joints=1.0),
    "multiplier 1000": dict(NEW, joints=125.0),
    "1000, rigid dent": dict(NEW, joints=125.0, pressure=1e5),
}


def strain(a, b):
    """Rms node motion [mm] left after the best rigid motion from a to b."""
    A, B = a - a.mean(0), b - b.mean(0)
    U, _, Vt = np.linalg.svd(A.T @ B)
    R = (U * [1, 1, np.linalg.det(U @ Vt)]) @ Vt
    return 1e3 * np.sqrt(((A @ R - B) ** 2).sum(1).mean())


def evaluate(job):
    path, i = job
    z = np.load(path)
    name = nm.sr.TARGETS[nm.re.sub(r"_(surf|nv).*", "", str(z["config"]))]
    T = nm.sd.MeshTarget(nm.sd.load_obj(op.join(nm.sr.TARGET_DIR, name + ".obj")))
    t2 = lambda P: 1e6 * T.particle_distance(P)
    P0, P1, ee = z["P0"][i], z["P1"][i], z["ee"][i]
    e = ee[-1] - ee[0]
    press = -e[2] >= 0.7 * np.linalg.norm(e)
    h = np.r_[e[:2], 0] / max(np.linalg.norm(e[:2]), 1e-9)
    along = (lambda d: d[2]) if press else (lambda d: d @ h)
    b = t2(P0)
    row = [press, z["t"][i], along(P1.mean(0) - P0.mean(0)), t2(P1) - b,
           strain(P0, P1)]
    M = nm.Model(z, i)
    for kw in VARIANTS.values():
        n = M.rollout(ee, P0, **kw)
        if n is None:
            row += [np.nan] * 4
            continue
        S = nm.skin(P0, n[0], n[-1])
        if not press:
            S = nm.slide(S, ee, a=nm.SPREAD, d0=1.0)
        G = nm.flow(nm.imprint(S, ee), S, ee)
        row += [along(G.mean(0) - P0.mean(0)), t2(G) - b, strain(n[0], n[-1]),
                1e3 * np.sqrt(((G - P1) ** 2).sum(1).mean())]
    return row


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--cache", required=True)
    ap.add_argument("--every", type=int, default=6)
    ap.add_argument("--jobs", type=int, default=10)
    ap.add_argument("--out", help="save the rows here (.npy)")
    a = ap.parse_args()
    jobs = [(f, i) for f in sorted(glob.glob(op.join(a.cache, "*.npz")))
            for i in range(len(np.load(f)["t"]))]
    n_all, jobs, t0 = len(jobs), jobs[::a.every], time.time()
    with mp.Pool(a.jobs) as pool:
        R = np.array(pool.map(evaluate, jobs, chunksize=2), float)
    if a.out:
        np.save(a.out, R)
    print(f"{len(jobs)} of {n_all} steps, {time.time() - t0:.0f} s")
    from scipy.stats import spearmanr
    early = R[:, 1] < 5
    for label, m in (("presses", R[:, 0] == 1),
                     ("pushes, t < 5 s", (R[:, 0] == 0) & early),
                     ("pushes, 5 s on", (R[:, 0] == 0) & ~early)):
        A = R[m]
        if len(A) < 5:
            continue
        print(f"\n{label}: {len(A)} steps; true shift {1e3 * A[:, 2].mean():.2f} mm, "
              f"dT2 {A[:, 3].mean():.2f} mm^2, particle strain {A[:, 4].mean():.2f} mm")
        for k, name in enumerate(VARIANTS):
            s, d, st, pe = A[:, 5 + 4 * k:9 + 4 * k].T
            ok = ~np.isnan(s)
            print(f"  {name:22} shift {1e3 * np.nanmean(s):6.2f} (rms err "
                  f"{1e3 * np.sqrt(np.nanmean((s - A[:, 2]) ** 2)):5.2f}) | dT2 rms err "
                  f"{np.sqrt(np.nanmean((d - A[:, 3]) ** 2)):6.2f}, rank corr "
                  f"{spearmanr(d[ok], A[ok, 3]).statistic:.2f} | particle err "
                  f"{np.nanmean(pe):.2f} mm | node strain {np.nanmean(st):.2f} mm"
                  + (f" ({(~ok).sum()} unsolved)" if (~ok).any() else ""))


if __name__ == "__main__":
    main()
