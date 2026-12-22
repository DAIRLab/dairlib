#!/usr/bin/env python3
"""T-057 study: should the full-shape prediction of presses use the reduced
model's node motion?

For every executed plan that moves the EE mostly down: the true change of T^2
[mm^2] against the prediction with all, half or none of the node motion (skin),
always with imprint and flow.  "gain/hold" is the predicted relative gain
summed over the plan's knots, which is what the controller ranks by.

Usage: press_cost_study.py <run_dir> [...]
"""
import argparse

from scipy.stats import spearmanr

from skin_cost_study import (DT, add_start, lcmt_c3_state,  # noqa
                             at, decode_c3_output, flow, glob, imprint,
                             lcm, lcmt_material_points, lcmt_sampling_c3_debug,
                             mp, np, op, re, sd, skin, sr)

SCALES = (1, 0.5, 0)


def run(d):
    _, _, config, _, _ = sr.describe(d)
    name = sr.TARGETS[re.sub(r"_(surf|nv).*", "", config)]
    target = sd.MeshTarget(sd.load_obj(op.join(sr.TARGET_DIR, name + ".obj")))
    plans, start, mode, times, frames, rows = {}, {}, {}, [], [], []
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
    times = np.array(times)
    t2 = lambda P: 1e6 * target.particle_distance(P)
    plans = add_start(plans, start)
    for u in sorted(plans):
        x, t = plans[u], u * 1e-6
        K = x.shape[1] - 1
        if not mode.get(u) or x.shape[0] != 60 or t + DT * K > times[-1]:
            continue
        ee = x[:3].T
        e = ee[-1] - ee[0]
        if np.linalg.norm(e) < 3e-3 or -e[2] <= 0.7 * np.linalg.norm(e):
            continue
        P, P1 = at(times, frames, t), at(times, frames, t + DT * K)
        n = x[3:27].T.reshape(-1, 8, 3)
        base, row = t2(P), [t]
        row.append(t2(P1) - base)
        for a in SCALES:
            c = []
            for k in range(1, K + 1):
                S = skin(P, n[0], n[0] + a * (n[k] - n[0])) if a else P
                c.append(t2(flow(imprint(S, ee[:k + 1]), S, ee[:k + 1])) - base)
            row += [c[-1], 100 * np.sum(c) / (base * (K + 1))]
        rows.append(row)
    return name, np.array(rows).reshape(-1, 2 + 2 * len(SCALES))


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("runs", nargs="+")
    a = ap.parse_args()
    data = {}
    with mp.Pool(12) as pool:
        for name, R in pool.imap_unordered(run, a.runs):
            data.setdefault(name, []).append(R)
    data["all"] = [r for v in list(data.values()) for r in v]
    for name, v in data.items():
        A = np.vstack(v)
        if len(A) < 8:
            continue
        y = A[:, 1]
        print(f"{name}: {len(A)} press plans, true mean {y.mean():.2f}")
        for i, s in enumerate(SCALES):
            p, g = A[:, 2 + 2 * i], A[:, 3 + 2 * i]
            print(f"  node motion x {s:<3} mean {p.mean():7.2f}  rms error "
                  f"{((p - y) ** 2).mean() ** .5:6.2f}  rank corr {spearmanr(p, y).statistic:5.2f}"
                  f"  gain/hold median {np.median(g):6.2f}%  predicted worse: "
                  f"{100 * (g > 0).mean():3.0f}%")


if __name__ == "__main__":
    main()
