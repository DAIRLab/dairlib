#!/usr/bin/env python3
"""T-091: does the arm turn the roller as the planner commands, and clear of the dough?

Per run with a turning roller, from the arm controller's log:
  directions  share of the time (tool at rest) at each direction of the axis [deg from world x]
  turns       number of turns, median and maximum duration [s]
  error       |commanded - actual| direction, 95 % and maximum [deg], and at rest (maximum)
  tilt        maximum angle of the axis from horizontal [deg]
  clearance   smallest distance [mm] between roller and particles while it turns faster than
              0.1 rad/s (negative: it touches the dough during a turn)

Usage: tool_yaw.py <run_dir> ... [--jobs 6]
"""
import argparse
import glob
import multiprocessing as mp
import os.path as op
import re
import sys

import numpy as np

sys.path.insert(0, op.dirname(op.abspath(__file__)))
import analyze_run  # noqa: E402,F401  (sets the lcmtypes path)
import lcm  # noqa: E402
from dairlib import lcmt_material_points, lcmt_osc_output  # noqa: E402

RATE = 0.1  # [rad/s]


def roller(run):
    m = re.search(r"^sim_param: tool_roller: (\S+) (\S+) (\S+)",
                  open(op.join(run, "run_info.txt")).read(), re.M)
    return [float(x) for x in m.groups()] if m else None


def axis(quats, yaw0):
    """The roller's axis in the world for tip orientations (w, x, y, z)."""
    w, v = quats[:, :1], quats[:, 1:]
    a = np.array([np.cos(yaw0), np.sin(yaw0), 0.0])
    t = 2 * np.cross(v, a)
    return a + w * t + np.cross(v, t)


def tip_poses(run, step=0.02):
    """Times, tip positions, actual and commanded axis (unit vectors) of a run."""
    yaw0 = roller(run)[2]
    t, c, q, qd, last = [], [], [], [], -1
    for e in lcm.EventLog(glob.glob(op.join(run, "simlog-*"))[0], "r"):
        if e.channel != "OSC_DEBUG_FRANKA":
            continue
        m = lcmt_osc_output.decode(e.data)
        if m.utime * 1e-6 < last + step - 1e-6:
            continue
        last = m.utime * 1e-6
        d = dict(zip(m.tracking_data_names, m.tracking_data))
        rot = d["end_effector_orientation_target"]
        t.append(last)
        c.append(d["end_effector_target"].y)
        q.append(rot.y)
        qd.append(rot.y_des)
    q, qd = np.array(q), np.array(qd)
    return np.array(t), np.array(c), axis(q, yaw0), axis(qd, yaw0)


def study(run):
    r, length, _ = roller(run)
    t, c, a, ad = tip_poses(run)
    ok = np.linalg.norm(ad, axis=1) > 0.5
    t, c, a, ad = t[ok], c[ok], a[ok], ad[ok]
    yaw, cmd = (np.unwrap(np.arctan2(x[:, 1], x[:, 0])) for x in (a, ad))
    err = np.degrees(np.abs(cmd - yaw))
    rate = np.abs(np.gradient(yaw, t))
    turning = rate > RATE
    edges = np.flatnonzero(np.diff(np.r_[0, turning.astype(int), 0]))
    spans = [(i, j) for i, j in edges.reshape(-1, 2)
             if abs(yaw[min(j, len(yaw) - 1)] - yaw[i]) > 0.2]
    P = [lcmt_material_points.decode(e.data)
         for e in lcm.EventLog(glob.glob(op.join(run, "simlog-*"))[0], "r")
         if e.channel == "MPM_POINT_POSITIONS"]
    tp = np.array([m.utime * 1e-6 for m in P])
    gap = np.inf
    for i in np.flatnonzero(turning):
        X = np.array(P[np.argmin(np.abs(tp - t[i]))].points, float).reshape(-1, 3) - c[i]
        s = np.clip(X @ a[i], -length / 2, length / 2)
        gap = min(gap, np.linalg.norm(X - s[:, None] * a[i], axis=1).min() - r)
    rest = ~turning
    deg = np.round(np.degrees(cmd[rest])).astype(int)
    share = {int(d): round(float(np.mean(deg == d)), 2) for d in np.unique(deg)
             if np.mean(deg == d) > 0.01}
    T = [t[j - 1] - t[i] for i, j in spans]
    return (f"{op.basename(op.normpath(run))} directions {share} | turns {len(T)}"
            + (f", {np.median(T):.2f} s (max {max(T):.2f})" if T else "")
            + f" | error {np.percentile(err, 95):.1f}, {err.max():.1f}, at rest {err[rest].max():.1f} deg"
            + f" | tilt {np.degrees(np.arcsin(np.abs(a[:, 2]).max())):.1f} deg"
            + f" | clearance {1e3 * gap:.1f} mm")


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("runs", nargs="+")
    ap.add_argument("--jobs", type=int, default=6)
    a = ap.parse_args()
    with mp.Pool(a.jobs) as pool:
        for line in pool.imap(study, a.runs):
            print(line, flush=True)


if __name__ == "__main__":
    main()
