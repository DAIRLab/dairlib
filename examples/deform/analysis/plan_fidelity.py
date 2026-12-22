#!/usr/bin/env python3
"""Closed-loop model fidelity: do executed plans do to the dough what the
reduced model predicted?  (Offline, from lockstep logs; no new simulation.)

For every control step in C3 mode, takes the rollout of the plan that was sent
(DYNAMICALLY_FEASIBLE_DEBUG_CURR: the winning primitive or C3 plan, rolled out
through the LCS) and compares, over the rollout's length (5 steps of 0.05 s):
  EE       displacement of the end effector (0.25 s samples, interpolated);
  motion   displacement of the ninth node p against the MPM particle that
           started closest to it (tracked by index), horizontal and vertical;
  shape    change of the reduced shape error E(S, T) (shape_distance.py, the
           controller's ranking cost without its scale) against the change of
           the true two-sided error of the particles, both in mm^2.
Steps count as "active" when the plan predicts p to move more than
--active-mm, or the tracked particle really moves that much.

Usage: plan_fidelity.py <run_dir> [...] [--target groove_d20_x3] [--csv out]
"""
import argparse
import glob
import multiprocessing as mp
import os.path as op
import re
import sys

import numpy as np

sys.path.insert(0, op.dirname(op.abspath(__file__)))
import analyze_run  # noqa: E402,F401 (lcmtypes path)
import lcm  # noqa: E402
import shape_distance as sd  # noqa: E402
import score_runs as sr  # noqa: E402
from c3_replay import decode_c3_output  # noqa: E402
from dairlib import (lcmt_c3_state, lcmt_material_points,  # noqa: E402
                     lcmt_sampling_c3_debug)

DT = 0.05


def at(times, frames, t):
    """Particles at time t, linear between the 0.1 s frames."""
    j = int(np.clip(np.searchsorted(times, t), 1, len(times) - 1))
    a = np.clip((t - times[j - 1]) / (times[j] - times[j - 1]), 0, 1)
    return (1 - a) * frames[j - 1] + a * frames[j]


def add_start(plans, start):
    """The logged rollouts hold knots 1..N only (0.05 s steps, the last one at
    0.25 s); put the state they start from in front.  Until Dec 22 the scripts
    here took knot 1 for the start, one step (up to 5 mm of EE travel) off."""
    return {u: np.column_stack([start[u], x]) for u, x in plans.items()
            if u in start and len(start[u]) == x.shape[0]}


def run(job):
    d, target_name, active = job
    _, exp, config, seed, _ = sr.describe(d)
    name = target_name or sr.TARGETS[re.sub(r"_(surf|nv).*", "", config)]
    target = sd.MeshTarget(sd.load_obj(op.join(sr.TARGET_DIR, name + ".obj")))
    plans, start, mode, times, frames, ee = {}, {}, {}, [], [], {}
    for e in lcm.EventLog(glob.glob(op.join(d, "simlog-*"))[0], "r"):
        if e.channel == "DYNAMICALLY_FEASIBLE_DEBUG_CURR":
            m = decode_c3_output(e.data)
            plans[m["utime"]] = m["x"]
        elif e.channel == "ELASTOPLASTIC_SC3_DEBUG":
            m = lcmt_sampling_c3_debug.decode(e.data)
            mode[m.utime] = m.is_c3_mode
        elif e.channel == "C3_ACTUAL":
            m = lcmt_c3_state.decode(e.data)
            ee[m.utime * 1e-6] = np.array(m.state[:3])
            start[m.utime] = np.array(m.state)
        elif e.channel == "MPM_POINT_POSITIONS":
            m = lcmt_material_points.decode(e.data)
            times.append(m.utime * 1e-6)
            frames.append(np.array(m.points, float))
    times = np.array(times)
    te = np.array(sorted(ee))
    ee = [ee[t] for t in te]
    rows = []
    plans = add_start(plans, start)
    for u in sorted(plans):
        x, t = plans[u], u * 1e-6
        H = DT * (x.shape[1] - 1)
        if not mode.get(u) or x.shape[0] != 60 or t + H > times[-1]:
            continue
        n0, n1 = x[3:30, 0].reshape(9, 3), x[3:30, -1].reshape(9, 3)
        P0, P1 = at(times, frames, t), at(times, frames, t + H)
        i = np.argmin(((P0 - n0[8]) ** 2).sum(1))
        dp, da = 1e3 * (n1[8] - n0[8]), 1e3 * (P1[i] - P0[i])
        if max(np.linalg.norm(dp), np.linalg.norm(da)) < active:
            continue
        E = [1e6 * target.shape_distance(sd.surface_triangles(n[:8], n[8]))
             for n in (n0, n1)]
        T = [1e6 * target.particle_distance(P) for P in (P0, P1)]
        rows.append([t, *dp, *da, E[1] - E[0], T[1] - T[0], T[0],
                     *(1e3 * (x[:3, -1] - x[:3, 0])),
                     *(1e3 * (at(te, ee, t + H) - at(te, ee, t)))])
    return dict(run=op.basename(d.rstrip("/")), exp=exp, config=config,
                seed=seed, rows=np.array(rows).reshape(-1, 16))


def report(label, R):
    if len(R) < 5:
        print(f"{label:34} n={len(R)}")
        return
    ph, ah = (np.hypot(R[:, k], R[:, k + 1]) for k in (1, 4))
    dE, dT = R[:, 7], R[:, 8]
    rho = np.corrcoef(np.argsort(np.argsort(dE)), np.argsort(np.argsort(dT)))[0, 1]
    good = dE < -0.5
    err = np.linalg.norm(R[:, 1:4] - R[:, 4:7], axis=1).mean()
    still = np.linalg.norm(R[:, 4:7], axis=1).mean()
    pe, ae = (np.hypot(R[:, k], R[:, k + 1]) for k in (10, 13))
    print(f"{label:34} n={len(R):4d} | EE xy {pe.mean():4.1f} pred {ae.mean():4.1f} true, "
          f"z {R[:, 12].mean():5.1f} pred {R[:, 15].mean():5.1f} true | p xy {ph.mean():4.1f} pred {ah.mean():4.1f} true, "
          f"z {R[:, 3].mean():5.1f} pred {R[:, 6].mean():5.1f} true mm, "
          f"error {err:.1f} (no-motion {still:.1f}) | "
          f"dE {dE.mean():6.1f} pred {dT.mean():6.1f} true mm^2, rank corr {rho:.2f} | "
          f"pred better: {good.mean():.2f}, of those truly better "
          f"{(dT[good] < 0).mean() if good.any() else np.nan:.2f}, "
          f"worse by >1: {(dT[good] > 1).mean() if good.any() else np.nan:.2f}")


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("runs", nargs="+")
    ap.add_argument("--target")
    ap.add_argument("--active-mm", type=float, default=1.0)
    ap.add_argument("--jobs", type=int, default=6)
    ap.add_argument("--csv")
    a = ap.parse_args()
    with mp.Pool(min(a.jobs, len(a.runs))) as pool:
        res = pool.map(run, [(r.rstrip("/"), a.target, a.active_mm)
                             for r in a.runs], chunksize=1)
    groups = {}
    for r in res:
        groups.setdefault(r["config"], []).append(r["rows"])
    for config, rs in groups.items():
        R = np.vstack(rs)
        report(config, R)
        T0 = np.sqrt(R[:, 9])
        for lo, hi in ((10, 99), (8, 10), (0, 8)):
            report(f"  while T in {lo}-{hi} mm", R[(T0 >= lo) & (T0 < hi)])
    if a.csv:
        with open(a.csv, "w") as f:
            f.write("run,config,seed,t,px,py,pz,ax,ay,az,dE,dT,T2,"
                    "epx,epy,epz,eax,eay,eaz\n")
            for r in res:
                for row in r["rows"]:
                    f.write(f"{r['run']},{r['config']},{r['seed']}," +
                            ",".join(f"{v:.4g}" for v in row) + "\n")


if __name__ == "__main__":
    main()
