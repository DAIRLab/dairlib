#!/usr/bin/env python3
"""T-057 study: how much of the reduced model's node motion should the
full-shape prediction use for pushes?

For every executed plan that moves the EE mostly sideways, compares the true
change of T^2 [mm^2] over the plan with predictions that differ only in the
node motion they pass to the skin: all of it, a fraction, its rigid part, or
none (imprint only); or with a slide: the dough shifts rigidly by a fraction
of how far the sphere ends up inside the current dough, or by what that depth
exceeds a threshold (it dents until the push beats the table's friction).

Usage: push_cost_study.py <run_dir> [...]
"""
import argparse

from scipy.stats import spearmanr

from skin_cost_study import *  # noqa: F401,F403
from skin_cost_study import (DT, add_start, lcmt_c3_state,  # noqa
                             R_EE, at, decode_c3_output, flow, glob,
                             imprint, lcm, lcmt_material_points,
                             lcmt_sampling_c3_debug, mp, np, op, re, sd, skin,
                             sr)

NAMES = ["all node motion", "half", "quarter", "rigid part", "imprint only",
         "slide 0.1", "slide 0.2", "slide 0.4"] + [
             f"slide past {d} mm" for d in (12, 16, 24)] + [
             "0.1 D or D - 16"]


def run(d):
    _, _, config, _, _ = sr.describe(d)
    target = sd.MeshTarget(sd.load_obj(op.join(
        sr.TARGET_DIR, sr.TARGETS[re.sub(r"_(surf|nv).*", "", config)] + ".obj")))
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
        H = DT * (x.shape[1] - 1)
        if not mode.get(u) or x.shape[0] != 60 or t + H > times[-1]:
            continue
        ee = x[:3].T
        e = ee[-1] - ee[0]
        if np.linalg.norm(e) < 3e-3 or -e[2] > 0.7 * np.linalg.norm(e):
            continue
        P, P1 = at(times, frames, t), at(times, frames, t + H)
        n0, n1 = x[3:27, 0].reshape(8, 3), x[3:27, -1].reshape(8, 3)
        dn = n1 - n0
        rigid = np.tile(dn.mean(0), (8, 1))
        base = t2(P)
        pred = [t2(imprint(skin(P, n0, n0 + v), ee)) - base
                for v in (dn, dn / 2, dn / 4, rigid)]
        pred.append(t2(imprint(P, ee)) - base)
        h = np.r_[e[:2], 0] / np.linalg.norm(e[:2])
        depth = 0
        q = P - ee[-1]
        s = q @ h
        f2 = R_EE ** 2 - ((q ** 2).sum(1) - s ** 2)
        k = (f2 > 0) & (s > -np.linalg.norm(e))
        if k.any():
            depth = max(0, (np.sqrt(f2[k]) - s[k]).max())
        slides = [a * depth for a in (.1, .2, .4)] + [
            max(0, depth - 1e-3 * d0) for d0 in (12, 16, 24)] + [
            max(0.1 * depth, depth - 0.016)]
        pred += [t2(imprint(P + a * h, ee)) - base for a in slides]
        rows.append([t, 1e3 * depth, 1e3 * (P1.mean(0) - P.mean(0)) @ h,
                     1e3 * dn.mean(0) @ h, t2(P1) - base, *pred])
    return np.array(rows).reshape(-1, 5 + len(NAMES))


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("runs", nargs="+")
    a = ap.parse_args()
    with mp.Pool(12) as pool:
        A = np.vstack(list(pool.imap_unordered(run, a.runs)))
    for lo, hi in ((1, 4), (4, 8), (8, 12), (12, 16), (16, 24), (24, 60)):
        k = (A[:, 1] >= lo) & (A[:, 1] < hi)
        if k.sum() > 3:
            print(f"depth {lo:2}-{hi:2} mm: n {k.sum():3}, dough centroid moves "
                  f"{np.median(A[k, 2]):5.1f} mm, model nodes {np.median(A[k, 3]):5.1f}")
    for lo, hi in ((0, 5), (5, 20), (20, 61)):
        B = A[(A[:, 0] >= lo) & (A[:, 0] < hi)]
        y = B[:, 4]
        d = B[:, 1] > 1
        print(f"\nt {lo}-{hi} s: {len(B)} pushes, {d.sum()} reach > 1 mm into the dough; "
              f"dough centroid moves {np.median(B[d, 2] / B[d, 1]):.2f} of that depth, "
              f"nodes {np.median(B[d, 3] / B[d, 1]):.2f}; true mean {y.mean():.2f}, std {y.std():.2f}")
        for i, n in enumerate(NAMES):
            p = B[:, 5 + i]
            print(f"  {n:16} mean {p.mean():8.2f}  rms error {((p - y) ** 2).mean() ** .5:6.2f}  "
                  f"rank corr {spearmanr(p, y).statistic:5.2f}  top quarter by prediction: true mean "
                  f"{y[p <= np.quantile(p, .25)].mean():7.2f}")


if __name__ == "__main__":
    main()
