#!/usr/bin/env python3
"""T-092: predicted and true effect of the executed plans on T^2 [mm^2] and on
the mean width of the piece [mm], per target of a sequence and only from 15 s
after its start (the dough is then in place).  Prediction as in
prediction_check.py (the controller's PredictParticles).  Executed plans are the
ones that looked best, so predicted gains are biased.

Usage: sequence_prediction.py <run_dir> [...]   (after score_sequence.py)
"""
import glob
import json
import multiprocessing as mp
import os.path as op
import sys

import numpy as np

sys.path.insert(0, op.dirname(op.abspath(__file__)))
import score_runs as sr  # noqa: E402
from prediction_check import tip_radius  # noqa: E402
from skin_cost_study import (DT, add_start, at, decode_c3_output,  # noqa: E402
                             flow, imprint, lcm, lcmt_c3_state, lcmt_material_points,
                             lcmt_sampling_c3_debug, sd, skin, slide)

PHASE, SETTLE = 60.0, 15.0


def width(P):
    return 1e3 * np.mean(np.subtract(*np.percentile(P[:, :2], [99, 1], axis=0)))


def steps(d):
    r = tip_radius(d)
    targets = [sd.MeshTarget(sd.load_obj(op.join(sr.TARGET_DIR, p["target"] + ".obj")))
               for p in json.load(open(op.join(d, "score_sequence.json")))["phases"]]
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
        k = min(int(t // PHASE), len(targets) - 1)
        if (not mode.get(u) or x.shape[0] != 60 or t + H > times[-1] or
                t - k * PHASE < SETTLE or t + H > (k + 1) * PHASE):
            continue
        n, ee = x[3:27].T.reshape(-1, 8, 3), x[:3].T
        e = ee[-1] - ee[0]
        if np.linalg.norm(e) < 0.003:
            continue
        P0, P1 = at(times, frames, t), at(times, frames, t + H)
        press = -e[2] >= 0.7 * np.linalg.norm(e)
        S = skin(P0, n[0], n[-1])
        S = S if press else slide(S, ee, d0=1.0, r=r)
        G = flow(imprint(S, ee, r), S, ee, r)
        t2 = lambda P: 1e6 * targets[k].particle_distance(P)  # noqa: B023
        t0, w0 = t2(P0), width(P0)
        rows.append([k, press, t2(G) - t0, t2(P1) - t0, width(G) - w0, width(P1) - w0])
    return np.array(rows, float).reshape(-1, 6)


def main():
    runs = [r.rstrip("/") for r in sys.argv[1:]]
    with mp.Pool(min(6, len(runs))) as pool:
        R = np.vstack(pool.map(steps, runs, chunksize=1))
    print("target kind     n | dT2 predicted  true | gained (true < 0) | dwidth predicted  true")
    for k in range(4):
        for press, name in ((1, "press"), (0, "other")):
            A = R[(R[:, 0] == k) & (R[:, 1] == press)]
            if len(A):
                p, q, wp, wq = A[:, 2:].mean(0)
                print(f"{k + 1:6} {name} {len(A):5} | {p:+13.2f} {q:+5.2f} | "
                      f"{np.mean(A[:, 3] < 0):17.2f} | {wp:+16.2f} {wq:+5.2f}")


if __name__ == "__main__":
    main()
