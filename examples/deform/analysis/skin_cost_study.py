#!/usr/bin/env python3
"""T-056 study: predict the FULL dough shape after a plan, and compare that
cost with the reduced 9-node shape cost, on logged executed plans.

Full-shape prediction: the observed particles move with the affine map fitted
to the rollout's 8 support-node displacements ("skin"), then the EE sphere at
the rollout's EE positions pushes the particles it overlaps out along its
direction of travel ("imprint"), and the volume a press displaces flows out radially below
it ("flow").  The cost is the two-sided particle error T^2
to the target, so holding still costs the true shape error wherever the EE is.

Prints, per group of runs, how well each predicted change ranks the true
change of T^2 over the same time, and how often a predicted gain was real.

Usage: skin_cost_study.py <run_dir> [...]
"""
import argparse
import glob
import multiprocessing as mp
import os.path as op
import re
import sys

import numpy as np

sys.path.insert(0, op.dirname(op.abspath(__file__)))
from plan_fidelity import (DT, add_start, at, decode_c3_output,  # noqa: E402
                           lcm, lcmt_c3_state, lcmt_material_points,
                           lcmt_sampling_c3_debug, sd, sr)

R_EE = 0.0195


def skin(P, n0, n1):
    """Particles moved by the affine map that best fits the nodes' motion."""
    A = np.hstack([n0 - n0.mean(0), np.ones((8, 1))])
    # Ridge on the linear part: 8 nodes can fit noise as shear.
    W = np.diag([1e-5, 1e-5, 1e-5, 0])
    C = np.linalg.solve(A.T @ A + W, A.T @ (n1 - n0))
    return P + np.hstack([P - n0.mean(0), np.ones((len(P), 1))]) @ C


def imprint(P, ee, r=R_EE):
    """Particles the sphere sweeps over end up on its front."""
    P = P.copy()
    for a, b in zip(ee[:-1], ee[1:]):
        step = b - a
        L = np.linalg.norm(step)
        if L < 1e-6:
            continue
        d = step / L
        q = P - b
        s = q @ d
        lat2 = (q ** 2).sum(1) - s ** 2
        front = np.sqrt(np.clip(r ** 2 - lat2, 0, None))
        # inside the capsule from a to b
        hit = (lat2 < r ** 2) & (s < front) & (s > -L - front)
        # only what was ahead of the sphere at a
        hit &= (s + L) > 0
        P[hit] += np.outer(front[hit] - s[hit], d)
        P[:, 2] = np.maximum(P[:, 2], 0.1)
    return P


def flow(P, P0, ee, r=R_EE, table=0.1, h_min=0.01, cell=0.004, column=0.006):
    """The volume the sphere took from P0 (local surface heights) leaves
    radially through the layer below it; only for downward motion."""
    d = ee[-1] - ee[0]
    if -d[2] < 0.7 * np.linalg.norm(d):
        return P
    V, n = 0, int(r / cell)
    for a in range(-n, n + 1):
        for b in range(-n, n + 1):
            l2 = (a * a + b * b) * cell ** 2
            if l2 >= r * r:
                continue
            xy = ee[-1, :2] + cell * np.array([a, b])
            q = ((P0[:, :2] - xy) ** 2).sum(1) < column ** 2
            bottom = ee[-1, 2] - np.sqrt(r * r - l2)
            if q.any():
                V += cell ** 2 * max(0, P0[q, 2].max() - bottom)
    R = P[:, :2] - ee[-1, :2]
    rate = V / (2 * np.pi * max(ee[-1, 2] - r - table, h_min))
    P = P.copy()
    P[:, :2] += rate / np.maximum((R ** 2).sum(1), r * r)[:, None] * R
    return P


def slide(P, ee, a=0.1, d0=0.016, r=R_EE):
    """T-057: P shifted rigidly by max(a D, D - d0) along a sideways motion,
    D = how deep the sphere ends up inside P."""
    e = ee[-1] - ee[0]
    h = np.r_[e[:2], 0] / np.linalg.norm(e[:2])
    q = P - ee[-1]
    s = q @ h
    f2 = r * r - ((q ** 2).sum(1) - s ** 2)
    k = (f2 > 0) & (s > -np.linalg.norm(e))
    D = max(0, (np.sqrt(f2[k]) - s[k]).max()) if k.any() else 0
    return P + max(a * D, D - d0) * h


def predict(P, x, push_slide=False):
    n = x[3:27].T.reshape(-1, 8, 3)
    ee = x[:3].T
    e = ee[-1] - ee[0]
    if push_slide and np.linalg.norm(e[:2]) > 1e-6 and \
            -e[2] < 0.7 * np.linalg.norm(e):
        return imprint(slide(P, ee), ee)
    S = skin(P, n[0], n[-1])
    return flow(imprint(S, ee), S, ee)


def run(d):
    _, _, config, _, _ = sr.describe(d)
    name = sr.TARGETS[re.sub(r"_(surf|nv).*", "", config)]
    target = sd.MeshTarget(sd.load_obj(op.join(sr.TARGET_DIR, name + ".obj")))
    plans, start, mode, times, frames = {}, {}, {}, [], []
    for e in lcm.EventLog(glob.glob(op.join(d, "simlog-*"))[0], "r"):
        if e.channel == "DYNAMICALLY_FEASIBLE_DEBUG_CURR":
            m = decode_c3_output(e.data)
            plans[m["utime"]] = m["x"]
        elif e.channel == "C3_ACTUAL":
            m = lcmt_c3_state.decode(e.data)
            start[m.utime] = np.array(m.state)
        elif e.channel == "ELASTOPLASTIC_SC3_DEBUG":
            m = lcmt_sampling_c3_debug.decode(e.data)
            mode[m.utime] = m.is_c3_mode
        elif e.channel == "MPM_POINT_POSITIONS":
            m = lcmt_material_points.decode(e.data)
            times.append(m.utime * 1e-6)
            frames.append(np.array(m.points, float))
    times, rows = np.array(times), []
    plans = add_start(plans, start)
    for u in sorted(plans):
        x, t = plans[u], u * 1e-6
        H = DT * (x.shape[1] - 1)
        if not mode.get(u) or x.shape[0] != 60 or t + H > times[-1]:
            continue
        if np.linalg.norm(x[:3, -1] - x[:3, 0]) < 0.003:
            continue
        P0, P1 = at(times, frames, t), at(times, frames, t + H)
        n0, n1 = x[3:30, 0].reshape(9, 3), x[3:30, -1].reshape(9, 3)
        E = [1e6 * target.shape_distance(sd.surface_triangles(n[:8], n[8]))
             for n in (n0, n1)]
        T = [1e6 * target.particle_distance(P) for P in (P0, P1, predict(P0, x))]
        rows.append([E[1] - E[0], T[2] - T[0], T[1] - T[0], T[0]])
    return config, np.array(rows).reshape(-1, 4)


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("runs", nargs="+")
    ap.add_argument("--jobs", type=int, default=10)
    a = ap.parse_args()
    with mp.Pool(min(a.jobs, len(a.runs))) as pool:
        res = pool.map(run, a.runs, chunksize=1)
    groups = {}
    for c, r in res:
        groups.setdefault(c, []).append(r)
    rank = lambda v: np.argsort(np.argsort(v))
    for c, rs in groups.items():
        R = np.vstack(rs)
        for label, m in (("all", R[:, 3] > 0), ("T > 9", R[:, 3] > 81),
                         ("T < 9", R[:, 3] <= 81)):
            r = R[m]
            if len(r) < 6:
                continue
            out = []
            for k, nm in ((0, "9-node"), (1, "full")):
                g = r[:, k] < -0.5
                out.append(f"{nm}: mean {r[:, k].mean():6.1f} rank corr "
                           f"{np.corrcoef(rank(r[:, k]), rank(r[:, 2]))[0, 1]:5.2f} "
                           f"gain real {(r[g, 2] < 0).mean() if g.any() else np.nan:.2f} (n={g.sum()})")
            print(f"{c:26} {label:6} n={len(r):4d} true mean {r[:, 2].mean():6.1f} | " + " | ".join(out))


if __name__ == "__main__":
    main()
