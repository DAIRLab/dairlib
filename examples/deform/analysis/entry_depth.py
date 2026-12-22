#!/usr/bin/env python3
"""T-058: how far does the EE sphere go past the target's side faces while it
is beside the dough, and does that predict the final error?

Depth [mm] = EE radius + horizontal distance of the EE centre inside the
target's bounding box, over times when the EE is low (less than 28 mm above
the table), before and after 5 s.  Prints one line per run and, per target
with at least 5 runs, the rank correlation of each depth with the final T.
Deep presses into a carved part (the pit of the bowl) also count as low, so
the depth after 5 s can be large without any push.

Usage: entry_depth.py <run_dir> [...]   (scored by score_runs.py first)
"""
import json

from scipy.stats import spearmanr

# skin_cost_study puts the lcm types on the path, so it comes first.
from skin_cost_study import R_EE, glob, lcm, mp, np, op, re, sd, sr, sys
from dairlib import lcmt_c3_state  # isort: skip

LOW = 0.028  # [m] above the table


def measure(run):
    _, _, config, seed, _ = sr.describe(run)
    name = sr.TARGETS[re.sub(r"_(surf|nv).*", "", config)]
    target = sd.MeshTarget(sd.load_obj(op.join(sr.TARGET_DIR, name + ".obj")))
    ee = []
    for e in lcm.EventLog(glob.glob(op.join(run, "simlog-*"))[0], "r"):
        if e.channel == "C3_ACTUAL":
            m = lcmt_c3_state.decode(e.data)
            ee.append([m.utime * 1e-6, *m.state[:3]])
    ee = np.array(ee)
    ee = ee[ee[:, 3] < target.lo[2] + LOW]
    inside = np.minimum(ee[:, 1:3] - target.lo[:2],
                        target.hi[:2] - ee[:, 1:3]).min(1)
    depth = 1e3 * np.maximum(R_EE + inside, 0)
    early = ee[:, 0] < 5
    final = json.load(open(op.join(run, "score.json")))["Tf"]
    return (config, seed, op.basename(run), depth[early].max(initial=0),
            depth[~early].max(initial=0), final)


def main():
    runs = [d for d in sys.argv[1:] if op.exists(op.join(d, "score.json"))]
    with mp.Pool(8) as pool:
        rows = sorted(pool.map(measure, runs, chunksize=1))
    for r in rows:
        print("%-28s %3d %s | depth before 5 s %5.1f, after %5.1f | T %.2f" % r)
    for target in sorted({r[0].split("_surf")[0] for r in rows}):
        a = np.array([r[3:] for r in rows if r[0].split("_surf")[0] == target])
        if len(a) >= 5:
            print("%s, %d runs: rank correlation with T, before 5 s %.2f, "
                  "after %.2f" % (target, len(a), *(
                      spearmanr(a[:, i], a[:, 2]).statistic for i in (0, 1))))


if __name__ == "__main__":
    main()
