#!/usr/bin/env python3
"""T-076: how does the dough around a stroke move, and can one smooth field
predict it?  (Offline, from logs.)

The controller moves the particles by the nodes' motion and then puts those
that the sphere sweeps over on its front.  In the simulator, the dough next to
the sphere moves too: pushed dough rises and moves ahead of the sphere, and a
press drags its surroundings down.  This fits (`FlowField` in shape_distance.h)

  u(q) = D (R/rho)^power [ along e + radial (q.e) q / rho^2 ]

to the strokes executed in development runs, on the particles' motion and the
change of T^2 together, and tests it on the held-out seeds.

Usage: flow_field_study.py <run_dir> ... [--train 20 21 22] [--steps 160]
       [--params a b c d e f g] (test these instead of fitting)
"""
import argparse
import glob
import multiprocessing as mp
import os.path as op
import re
import sys

import numpy as np
from scipy.ndimage import map_coordinates
from scipy.optimize import least_squares
from scipy.spatial import cKDTree
from scipy.stats import spearmanr

sys.path.insert(0, op.dirname(op.abspath(__file__)))
from skin_cost_study import (DT, R_EE, add_start, at, decode_c3_output,  # noqa: E402
                             flow, imprint, lcm, lcmt_c3_state, lcmt_material_points,
                             lcmt_sampling_c3_debug, sd, skin, slide, sr)

TABLE = 0.1
START = [1.4, 3.6, 2.5, 1.0, 1.35, 3.45, 7e-5]
LOWER, UPPER = [-3, -3, 0.5, 0, 0, 0, 0], [6, 8, 8, 4, 5, 8, 5e-4]
GRIDS, ROWS = {}, []


def field_predict(p, P, n0, n1, ee):
    """Twin of PredictParticles with a FlowField; also returns D."""
    travel = ee[-1] - ee[0]
    B = skin(P, n0, n1)
    B[:, 2] = np.maximum(B[:, 2], TABLE)
    if np.linalg.norm(travel) < 1e-6:
        return B, 0.0
    e = travel / np.linalg.norm(travel)
    D = max(0.0, ((imprint(B, ee) - B) @ e).max())
    if D == 0:
        return B, D
    q = B - ee[-1]
    rho2 = (q ** 2).sum(1) + (p[3] * R_EE) ** 2
    g = D * (R_EE ** 2 / rho2) ** (p[2] / 2)
    u = g[:, None] * (p[0] * e + p[1] * ((q @ e) / rho2)[:, None] * q)
    z = np.maximum(B[:, 2] - TABLE, 0)
    u[:, :2] *= (z / (z + p[4] * R_EE + 1e-9))[:, None]
    u[:, 2] *= z / (z + p[5] * R_EE + 1e-9)
    return imprint(B + u, ee), D


def depth_grid(name, h=0.0025, margin=0.04):
    """Signed depth outside the target on a grid (exact distances are slow)."""
    T = sd.MeshTarget(sd.load_obj(op.join(sr.TARGET_DIR, name + ".obj")))
    lo = T.lo - margin
    n = np.ceil((T.hi - T.lo + 2 * margin) / h).astype(int) + 1
    g = np.stack(np.meshgrid(*map(np.arange, n), indexing="ij"), -1).reshape(-1, 3) * h + lo
    out = np.concatenate([
        np.where(sd.winding_number(c, T.tris) < 0.5, 1, -1) * sd.point_triangle_distance(c, T.tris)
        for c in np.array_split(g, 40)])
    return name, (out.reshape(n), lo, h, T.points, T.weights / T.weights.sum())


def t2(name, P):
    g, lo, h, points, weights = GRIDS[name]
    d = np.maximum(map_coordinates(g, ((P - lo) / h).T, order=1, mode="nearest"), 0)
    return 1e6 * (weights @ cKDTree(P).query(points)[0] ** 2 + (d ** 2).mean())


def strokes(d):
    """Executed plan steps that move the EE > 3 mm: observed and predicted."""
    _, _, config, _, _ = sr.describe(d)
    name = sr.TARGETS[re.sub(r"_(surf|nv).*", "", config)]
    seed = int(re.search(r"seed (\d+)\]", open(op.join(d, "run_info.txt")).read()).group(1))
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
    times, rows, plans = np.array(times), [], add_start(plans, start)
    for u in sorted(plans):
        x, t = plans[u], u * 1e-6
        H = DT * (x.shape[1] - 1)
        if not mode.get(u) or x.shape[0] != 60 or t + H > times[-1]:
            continue
        n, ee = x[3:27].T.reshape(-1, 8, 3), x[:3].T
        e = ee[-1] - ee[0]
        if np.linalg.norm(e) < 0.003:
            continue
        P0, P1 = at(times, frames, t), at(times, frames, t + H)
        press = -e[2] >= 0.7 * np.linalg.norm(e)
        S = skin(P0, n[0], n[-1])
        now = flow(imprint(S, ee), S, ee) if press else imprint(slide(S, ee, d0=1.0), ee)
        under = (np.linalg.norm((P0 - ee[0])[:, :2], axis=1) < 0.01) & (P0[:, 2] < ee[0][2])
        rows.append(dict(name=name, seed=seed, t=t, press=press, drag=not press and under.any(), P0=P0, P1=P1,
                         n0=n[0], n1=n[-1], ee=ee, now=now))
    return rows


def score(job):
    """Error of the particles' motion [mm RMS], predicted and true dT^2."""
    p, i = job
    r = ROWS[i]
    G, D = (r["now"], 0) if p is None else field_predict(p, r["P0"], r["n0"], r["n1"], r["ee"])
    base = t2(r["name"], r["P0"])
    bias = 0 if p is None else 1e6 * p[6] * D
    return (1e3 * np.sqrt(((G - r["P1"]) ** 2).sum(1).mean()),
            t2(r["name"], G) - base - bias, t2(r["name"], r["P1"]) - base)


def main():
    global ROWS
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("runs", nargs="+")
    ap.add_argument("--train", type=int, nargs="+", default=[20, 21, 22])
    ap.add_argument("--steps", type=int, default=160)
    ap.add_argument("--weight", type=float, default=0.5, help="of dT^2 [1/mm]")
    ap.add_argument("--params", type=float, nargs=7)
    ap.add_argument("--jobs", type=int, default=8)
    a = ap.parse_args()
    with mp.Pool(a.jobs) as pool:
        ROWS = sum(pool.map(strokes, [r.rstrip("/") for r in a.runs], chunksize=1), [])
        GRIDS.update(pool.map(depth_grid, sorted({r["name"] for r in ROWS}), chunksize=1))
    train = [i for i, r in enumerate(ROWS) if r["seed"] in a.train]
    test = [i for i, r in enumerate(ROWS) if r["seed"] not in a.train]
    with mp.Pool(a.jobs) as pool:  # forked now, so it has ROWS and GRIDS
        p = a.params
        if p is None:
            sub = np.random.default_rng(1).permutation(train)[:a.steps]

            def residuals(p):
                E = np.array(pool.map(score, [(p, i) for i in sub], chunksize=4))
                s = 1 + abs(E[:, 2]) / 5  # early strokes change T^2 by 100 mm^2
                return np.r_[E[:, 0] / np.sqrt(s), a.weight * (E[:, 1] - E[:, 2]) / s]

            p = least_squares(residuals, START, bounds=(LOWER, UPPER), diff_step=1e-2,
                              x_scale=np.maximum(np.abs(START), 1e-5), max_nfev=12).x
        print("[along, radial, power, softening, table_slip, table_normal, bias] = "
              + "[" + ", ".join("%.3g" % v for v in p) + "]")
        t = np.array([ROWS[i]["t"] for i in test])
        press = np.array([ROWS[i]["press"] for i in test])
        drag = np.array([ROWS[i]["drag"] for i in test])  # sideways, from over the dough
        print(f"{len(sub) if a.params is None else 0} strokes fitted, {len(test)} held out")
        for label, m in (("presses, t < 20 s", press & (t < 20)), ("presses, 20 s on", press & (t >= 20)),
                         ("sideways, t < 5 s", ~press & (t < 5)),
                         ("sideways, 5 to 20 s", ~press & (t >= 5) & (t < 20)),
                         ("sideways, 20 s on", ~press & (t >= 20)),
                         ("pushes, t < 5 s", ~press & ~drag & (t < 5)),
                         ("pushes, 5 s on", ~press & ~drag & (t >= 5)), ("pushes, 20 s on", ~press & ~drag & (t >= 20)),
                         ("drags", drag), ("drags, 20 s on", drag & (t >= 20)),
                         ("all, 20 s on", t >= 20), ("all", t >= 0)):
            k = np.array(test)[m]
            if len(k) < 5:
                continue
            for name, q in (("before", None), ("field", p)):
                E = np.array(pool.map(score, [(q, i) for i in k], chunksize=4))
                print(f"{label if q is None else '':20} {len(k):4d} {name:7} motion error "
                      f"{E[:, 0].mean():5.2f} mm | dT2 true {E[:, 2].mean():7.2f}, predicted "
                      f"{E[:, 1].mean():7.2f}, rms err {np.sqrt(np.mean((E[:, 1] - E[:, 2])**2)):6.2f}, "
                      f"rank corr {spearmanr(E[:, 1], E[:, 2]).statistic:.2f}")


if __name__ == "__main__":
    main()
