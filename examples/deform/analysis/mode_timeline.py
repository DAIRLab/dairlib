#!/usr/bin/env python3
"""Print the C3 / repositioning mode timeline of simulated runs.

Usage (from the dairlib root, after building the lcmtypes):
  python3 examples/deform/analysis/mode_timeline.py <run dir> [<run dir> ...] [--csv out.csv]

For each run, one line per mode segment: mode, start/end sim time, duration,
why the segment started (mode_switch_reason), and the mean / max node error
(cm, vs. the goal_params.yaml node targets) at its start and end, plus the
error drop per second while in it.  With several runs, a final table compares
C3 segments: how much of the C3 time was spent making progress (mean error
falling faster than 0.5 mm per s) vs. stalled, separately for runs that
succeeded and runs that did not.
"""
import argparse
import os.path as op
import sys

import numpy as np

sys.path.insert(0, op.dirname(op.abspath(__file__)))
from analyze_run import find_log, load_goal, read_log  # noqa: E402

REASONS = {0: "start", 1: "to C3: lower cost", 2: "to C3: reached repos target",
           3: "to repos: better sample", 4: "to repos: unproductive C3",
           5: "to C3: forced"}
STALL_RATE_CM_PER_S = 0.05  # mean-error drop slower than this = stalled


def segments(run_dir):
    log_path = find_log(run_dir)
    targets, threshold = load_goal(op.dirname(op.abspath(log_path)))
    nodes_t, nodes, _, dbg_t, dbg_c3, dbg_switch, _, _ = read_log(log_path)
    err = np.linalg.norm(nodes - targets[None], axis=2) * 100  # cm, (T, 8)
    mean_err, max_err = err.mean(axis=1), err.max(axis=1)
    succ = np.where(max_err < threshold * 100)[0]
    t_succ = nodes_t[succ[0]] if len(succ) else None

    def err_at(t):
        i = min(np.searchsorted(nodes_t, t), len(nodes_t) - 1)
        return mean_err[i], max_err[i]

    segs = []
    start = 0
    for i in range(1, len(dbg_t) + 1):
        if i == len(dbg_t) or dbg_c3[i] != dbg_c3[start]:
            t0, t1 = dbg_t[start], dbg_t[i - 1]
            if i < len(dbg_t):
                t1 = dbg_t[i]
            (m0, x0), (m1, x1) = err_at(t0), err_at(t1)
            segs.append(dict(c3=bool(dbg_c3[start]), t0=t0, t1=t1,
                             reason=int(dbg_switch[start]), m0=m0, m1=m1,
                             x0=x0, x1=x1))
            start = i
    return segs, t_succ


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("runs", nargs="+")
    ap.add_argument("--csv")
    ap.add_argument("--quiet", action="store_true", help="only the final table")
    args = ap.parse_args()

    rows = []
    stats = {True: [0.0, 0.0, 0.0, 0], False: [0.0, 0.0, 0.0, 0]}
    for run in args.runs:
        try:
            segs, t_succ = segments(run)
        except Exception as e:  # noqa: BLE001
            print(f"{run}: skipped ({e})")
            continue
        name = op.basename(run.rstrip("/"))
        ok = t_succ is not None
        if not args.quiet:
            print(f"\n{name}: success at {t_succ:.1f} s" if ok else
                  f"\n{name}: no success")
            print("  mode   t0     t1     dur   reason                       "
                  "mean0  mean1  max0  max1  drop/s")
        for s in segs:
            dur = s["t1"] - s["t0"]
            rate = (s["m0"] - s["m1"]) / dur if dur > 0 else 0.0
            # Only count time before success.
            t_end = min(s["t1"], t_succ) if ok else s["t1"]
            if s["c3"] and t_end > s["t0"]:
                st = stats[ok]
                d = t_end - s["t0"]
                st[0] += d
                if rate < STALL_RATE_CM_PER_S:
                    st[1] += d
                st[3] += 1
            elif not s["c3"] and t_end > s["t0"]:
                stats[ok][2] += t_end - s["t0"]
            rows.append((name, ok, s, dur, rate))
            if not args.quiet:
                print(f"  {'C3   ' if s['c3'] else 'repos'} {s['t0']:6.1f} "
                      f"{s['t1']:6.1f} {dur:5.1f}  {REASONS.get(s['reason'], s['reason']):28s} "
                      f"{s['m0']:5.2f}  {s['m1']:5.2f}  {s['x0']:4.2f}  {s['x1']:4.2f}  "
                      f"{rate:+.3f}")
    print("\nBefore success (or whole run if none):")
    print("  group      C3 time  stalled C3  repos time  C3 segments")
    for ok in (True, False):
        c3, stall, rep, n = stats[ok]
        print(f"  {'success' if ok else 'failure':9s} {c3:7.1f} s  {stall:7.1f} s"
              f"  {rep:8.1f} s  {n:5d}")
    if args.csv:
        with open(args.csv, "w") as f:
            f.write("run,success,mode,t0,t1,dur,reason,mean0,mean1,max0,max1,drop_per_s\n")
            for name, ok, s, dur, rate in rows:
                f.write(f"{name},{int(ok)},{'c3' if s['c3'] else 'repos'},"
                        f"{s['t0']:.2f},{s['t1']:.2f},{dur:.2f},{s['reason']},"
                        f"{s['m0']:.3f},{s['m1']:.3f},{s['x0']:.3f},{s['x1']:.3f},"
                        f"{rate:.4f}\n")


if __name__ == "__main__":
    main()
