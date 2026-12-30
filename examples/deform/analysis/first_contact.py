#!/usr/bin/env python3
"""T-107: where does the tool first touch a flat bar, and how does the run end?

"end": the centre of the tool is beyond an end of the settled bar, so the push
goes along the bar; "side": it is beside the bar; "top": over it.  Written on
Dec 30, 2026, after looking at five runs on the 20 cm L (seeds 20, 50 to 53).

Usage: first_contact.py <run_dir> ... (runs that score_runs.py has scored)
"""
import glob
import json
import multiprocessing as mp
import os.path as op
import sys

import numpy as np

sys.path.insert(0, op.dirname(op.abspath(__file__)))
sys.path.insert(0, op.join(op.dirname(op.abspath(__file__)), "../../../bazel-bin/lcmtypes"))
import lcm  # noqa: E402
from dairlib import lcmt_c3_state, lcmt_material_points  # noqa: E402
from press_analysis import body_ids, decode_scope  # noqa: E402


def contacts(run, n=4, force=0.3):
    """First n separate visits: time, tool centre [m], kind."""
    ids = body_ids(run)
    tool = [ids[k] for k in ("end_effector_tip", "end_effector_peg", "end_effector_flange") if k in ids]
    x, lo, hi, out, last = None, None, None, [], -1
    for e in lcm.EventLog(glob.glob(op.join(run, "simlog-*"))[0], "r"):
        if e.channel == "C3_ACTUAL":
            x = np.array(lcmt_c3_state.decode(e.data).state[:3])
        elif e.channel == "MPM_POINT_POSITIONS" and lo is None:
            m = lcmt_material_points.decode(e.data)
            if m.utime >= 0.5e6:
                P = np.array(m.points, float)
                P = P if P.shape[0] == 3 else P.T
                lo, hi = P.min(1), P.max(1)
        elif e.channel == "MPM_BODY_FORCES" and x is not None and lo is not None:
            ut, F = decode_scope(e.data)
            if np.linalg.norm(F[tool].sum(0)) > force:
                t = ut * 1e-6
                if t - last > 0.6:
                    kind = "end" if x[0] > hi[0] or x[0] < lo[0] else \
                        "side" if x[1] > hi[1] or x[1] < lo[1] else "top"
                    out.append((t, *x, kind))
                    if len(out) == n:
                        break
                last = t
    return out


def one(run):
    s = json.load(open(op.join(run, "score.json")))
    return s, contacts(run)


def main():
    with mp.Pool(6) as pool:
        rows = pool.map(one, [r for r in sys.argv[1:] if op.exists(op.join(r, "score.json"))])
    groups = {}
    for s, c in sorted(rows, key=lambda r: (r[0]["target"], r[0]["exp"], r[0]["seed"] or 0)):
        print(f"{s['target']} {s['exp']} seed {s['seed']} T {s['Tf']:5.2f}  "
              + "  ".join(f"{t:.1f} s {k} ({100 * x:.0f},{100 * y:.0f})" for t, x, y, z, k in c))
        if c:
            groups.setdefault((s["target"], s["exp"], c[0][-1]), []).append(s["Tf"])
    print("\nfirst contact and final T")
    for k, v in sorted(groups.items()):
        print(*k, len(v), "runs, mean T", round(np.mean(v), 2), np.round(sorted(v), 1))


if __name__ == "__main__":
    main()
