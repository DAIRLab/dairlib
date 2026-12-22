#!/usr/bin/env python3
"""T-059: does it matter how far the dough still is from the target when the
first press starts?

The first press is the first C3-mode segment after 1 s in which the EE goes
down by more than 15 mm.  Prints per run the time of that press, the number
of C3-mode segments before it, the horizontal distance between the dough's
centroid and the target's at that time, and the final T; then per target the
rank correlation of the distance with T, and the mean T on both sides of
--split [mm].

Result (Dec 22, 74 runs of surf12 to surf19): no consistent effect; rank
correlations 0.11 (bowl), -0.06 (cross), -0.42 (flat75), -0.31 (groove).

Usage: first_press.py <run_dir> [...] [--split 10]
"""
import argparse
import json

# skin_cost_study puts the lcm types on the path, so it comes first.
from skin_cost_study import (at, glob, lcm, lcmt_material_points,
                             lcmt_sampling_c3_debug, mp, np, op, re, sd, sr)
from dairlib import lcmt_c3_state  # isort: skip
from scipy.stats import spearmanr


def measure(run):
    _, _, config, seed, _ = sr.describe(run)
    name = sr.TARGETS[re.sub(r"_(surf|nv).*", "", config)]
    target = sd.MeshTarget(sd.load_obj(op.join(sr.TARGET_DIR, name + ".obj")))
    center = (target.lo + target.hi)[:2] / 2
    mode, te, ee, tp, centroid = [], [], [], [], []
    for e in lcm.EventLog(glob.glob(op.join(run, "simlog-*"))[0], "r"):
        if e.channel == "ELASTOPLASTIC_SC3_DEBUG":
            m = lcmt_sampling_c3_debug.decode(e.data)
            mode.append((m.utime * 1e-6, m.is_c3_mode))
        elif e.channel == "C3_ACTUAL":
            m = lcmt_c3_state.decode(e.data)
            te.append(m.utime * 1e-6)
            ee.append(np.array(m.state[:3]))
        elif e.channel == "MPM_POINT_POSITIONS":
            m = lcmt_material_points.decode(e.data)
            tp.append(m.utime * 1e-6)
            centroid.append(np.array(m.points, float)[:, :2].mean(0))
    te, tp, start, before = np.array(te), np.array(tp), None, 0
    final = json.load(open(op.join(run, "score.json")))["Tf"]
    for (t, on), (t1, on1) in zip(mode, mode[1:]):
        if on and start is None:
            start = t
        if start is not None and not on1:
            if start > 1:
                if at(te, ee, start)[2] - at(te, ee, t1)[2] > 0.015:
                    off = np.linalg.norm(at(tp, centroid, start) - center)
                    return (config, seed, op.basename(run), start, before,
                            1e3 * off, final)
                before += 1
            start = None
    return config, seed, op.basename(run), np.nan, before, np.nan, final


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("runs", nargs="+")
    ap.add_argument("--split", type=float, default=10)
    a = ap.parse_args()
    runs = [r for r in a.runs if op.exists(op.join(r, "score.json"))]
    with mp.Pool(8) as pool:
        rows = sorted(pool.map(measure, runs, chunksize=1))
    for r in rows:
        print("%-26s %3d %s | first press %5.2f s after %d strokes, centroid "
              "%5.1f mm off | T %.2f" % r)
    for target in sorted({r[0].split("_surf")[0] for r in rows}):
        x = np.array([r[5:] for r in rows if r[0].split("_surf")[0] == target
                      and np.isfinite(r[5])])
        if len(x) < 5:
            continue
        near = x[:, 0] < a.split
        print("%s, %d runs: rank correlation %.2f | T %.2f (%d runs) within "
              "%g mm, %.2f (%d) beyond" % (
                  target, len(x), spearmanr(x[:, 0], x[:, 1]).statistic,
                  x[near, 1].mean() if near.any() else np.nan, near.sum(),
                  a.split, x[~near, 1].mean() if (~near).any() else np.nan,
                  (~near).sum()))


if __name__ == "__main__":
    main()
