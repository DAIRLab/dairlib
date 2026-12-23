#!/usr/bin/env python3
"""T-082: does the tool move as the rollout of the executed plan predicts?

For every step in C3 mode whose rollout moves the EE > 3 mm: displacement of the EE
over the horizon in the rollout and in the simulation, along the predicted direction.  One line per run and phase, medians.

Usage: tool_tracking.py <run_dir> [...]
"""
import glob
import os.path as op
import sys
from concurrent.futures import ProcessPoolExecutor

import numpy as np

sys.path.insert(0, op.dirname(op.abspath(__file__)))
from skin_cost_study import (DT, add_start, decode_c3_output, lcm, lcmt_c3_state,  # noqa: E402
                             lcmt_sampling_c3_debug, sr)


def steps(d):
    plans, start, mode = {}, {}, {}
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
    T = np.array(sorted(start))
    E = np.array([start[t][:3] for t in T])
    rows = []
    plans = add_start(plans, start)
    for u, x in sorted(plans.items()):
        end = u + 1e6 * DT * (x.shape[1] - 1)
        if not mode.get(u) or x.shape[0] != 60 or end > T[-1]:
            continue
        e = x[:3, -1] - x[:3, 0]
        n = np.linalg.norm(e)
        if n < 0.003:
            continue
        real = np.array([np.interp(end, T, E[:, k]) - np.interp(u, T, E[:, k]) for k in range(3)])
        rows.append((-e[2] >= 0.7 * n, u * 1e-6, 1e3 * n, 1e3 * real @ e / n))
    return d, np.array(rows, float).reshape(-1, 4)


if __name__ == "__main__":
    runs = [r.rstrip("/") for r in sys.argv[1:]]
    with ProcessPoolExecutor(6) as pool:
        for d, R in pool.map(steps, runs):
            print(op.basename(d), sr.describe(d)[2])
            for name, m in (("press", R[:, 0] == 1), ("push, t < 5 s", (R[:, 0] == 0) & (R[:, 1] < 5)),
                            ("push, later", (R[:, 0] == 0) & (R[:, 1] >= 5))):
                if m.sum() > 2:
                    A = R[m]
                    print(f"  {name:14} n {len(A):3d}  tool: predicted {np.median(A[:, 2]):5.1f} mm (90 % {np.quantile(A[:, 2], .9):5.1f}), "
                          f"simulated {np.median(A[:, 3]):5.1f} mm, ratio of the means {A[:, 3].sum() / A[:, 2].sum():.2f}")
