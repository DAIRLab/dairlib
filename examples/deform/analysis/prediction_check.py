#!/usr/bin/env python3
"""How well does the controller's full-shape prediction (T-060, surf20 on)
match what the executed plans did?  (Offline, from logs.)

This is the prediction before T-076, without the flow field: for surf22 and later,
"controller" below is not what the planner uses, see flow_field_study.py --params.

For every step in C3 mode whose plan moves the EE > 3 mm, the observed cloud is
moved as PredictParticles does with the logged rollout (nodes and EE), and
compared with the cloud after the same time.  Also with two predictions that do
not use the reduced model's nodes: the slide rule of surf19, and imprint only.
Reported: shift of the dough's centroid along the stroke, and change of the
two-sided error T^2 (the controller's cost), for presses, early and later
pushes, and drags (sideways strokes that start over the dough).  Executed plans are the ones that looked best, so gains are biased.

Usage: prediction_check.py <run_dir> [...]
"""
import argparse
import glob
import multiprocessing as mp
import os.path as op
import re
import sys

import numpy as np

sys.path.insert(0, op.dirname(op.abspath(__file__)))
from skin_cost_study import (DT, R_EE, add_start, at, decode_c3_output,  # noqa: E402
                             flow, imprint, lcm, lcmt_c3_state, lcmt_material_points,
                             lcmt_sampling_c3_debug, sd, skin, slide, sr)

NAMES = ["controller", "slide rule", "imprint only", "no far field"]


def tip_radius(d):
    """The run's own tip radius (T-073); older runs do not name it."""
    for f in glob.glob(op.join(d, "c3_params_override", "reduced_model_params.yaml")):
        m = re.search(r"^ee_radius:\s*([\d.]+)", open(f).read(), re.M)
        if m:
            return float(m.group(1))
    return R_EE


def steps(d):
    r = tip_radius(d)
    _, _, config, _, _ = sr.describe(d)
    name = sr.TARGETS[re.sub(r"_(surf|nv).*", "", config)]
    target = sd.MeshTarget(sd.load_obj(op.join(sr.TARGET_DIR, name + ".obj")))
    t2 = lambda P: 1e6 * target.particle_distance(P)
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
        n, ee = x[3:27].T.reshape(-1, 8, 3), x[:3].T
        e = ee[-1] - ee[0]
        if np.linalg.norm(e) < 0.003:
            continue
        P0, P1 = at(times, frames, t), at(times, frames, t + H)
        press = -e[2] >= 0.7 * np.linalg.norm(e)
        h = np.r_[0, 0, 1.0] if press else np.r_[e[:2], 0] / np.linalg.norm(e[:2])
        S = skin(P0, n[0], n[-1])
        start = [S if press else slide(S, ee, d0=1.0, r=r),
                 P0 if press else slide(P0, ee, r=r), P0, S]
        base = t2(P0)
        # T-074: a sideways stroke that starts over the dough is a drag.
        under = (np.linalg.norm((P0 - ee[0])[:, :2], axis=1) < 0.01) & (P0[:, 2] < ee[0][2])
        kind = 1 if press else 2 if under.any() else 0
        row = [kind, t, base, h @ (P1 - P0).mean(0), t2(P1) - base]
        for S in start:
            G = flow(imprint(S, ee, r), S, ee, r)
            row += [h @ (G - P0).mean(0), t2(G) - base]
        rows.append(row)
    return np.array(rows, float).reshape(-1, 5 + 2 * len(NAMES))


def main():
    from scipy.stats import spearmanr
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("runs", nargs="+")
    ap.add_argument("--jobs", type=int, default=12)
    ap.add_argument("--npy", help="also save the steps (columns as in steps())")
    a = ap.parse_args()
    with mp.Pool(min(a.jobs, len(a.runs))) as pool:
        R = np.vstack(pool.map(steps, [r.rstrip("/") for r in a.runs], chunksize=1))
    if a.npy:
        np.save(a.npy, R)
    for label, m in (("presses", R[:, 0] == 1),
                     ("pushes, t < 5 s", (R[:, 0] == 0) & (R[:, 1] < 5)),
                     ("pushes, 5 to 20 s", (R[:, 0] == 0) & (R[:, 1] >= 5) & (R[:, 1] < 20)),
                     ("pushes, 20 s on", (R[:, 0] == 0) & (R[:, 1] >= 20)),
                     ("drags, t < 20 s", (R[:, 0] == 2) & (R[:, 1] < 20)),
                     ("drags, 20 s on", (R[:, 0] == 2) & (R[:, 1] >= 20)),
                     ("presses, t < 20 s", (R[:, 0] == 1) & (R[:, 1] < 20)),
                     ("all pushes from 5 s on", (R[:, 0] == 0) & (R[:, 1] >= 5)),
                     ("all drags", R[:, 0] == 2),
                     ("all, 20 s on", R[:, 1] >= 20),
                     ("all", R[:, 1] >= 0)):
        A = R[m]
        if len(A) < 5:
            continue
        print(f"{label}: {len(A)} steps; true shift {1e3*A[:, 3].mean():.2f} mm, "
              f"change of T^2 {A[:, 4].mean():.2f} mm^2")
        for k, name in enumerate(NAMES):
            s, d = A[:, 5 + 2 * k], A[:, 6 + 2 * k]
            print(f"  {name:13} shift {1e3*s.mean():6.2f} (rms err "
                  f"{1e3*np.sqrt(np.mean((s - A[:, 3])**2)):5.2f}) | dT2 {d.mean():7.2f}, "
                  f"rms err {np.sqrt(np.mean((d - A[:, 4])**2)):6.2f}, "
                  f"rank corr {spearmanr(d, A[:, 4]).statistic:.2f}")


if __name__ == "__main__":
    main()
