#!/usr/bin/env python3
"""Standard shape metrics between the MPM dough particles and a target, for
the paper (comparable with particle-based dough-shaping work):

  CD   symmetric Chamfer distance [mm]: mean nearest-neighbour distance
       particles -> target points plus target points -> particles, halved
  EMD  earth mover's distance [mm]: mean distance of the optimal one-to-one
       matching between the particles and as many target points
  T    the two-sided surface/depth error of shape_distance.py [RMS mm]

Target points fill the target's volume uniformly (a jittered grid, seeded,
kept by the winding number), as many as there are particles.  The target is
the box of the run's goal node targets, or --target-mesh (T-009 OBJ).
Note: with the current MPM (495 particles, ~7.6 mm spacing) these metrics
have a floor of a few mm even for a well-matched target.

Shape-based success (T-019): with --every <s>, T is also tracked every <s>
of sim time and each run gets a summary line:
  T0 / Tf      surface RMS at 0.5 s (settled, untouched) and at the last message
  success_s    first sim time with T <= --success-rms (default 6.0 mm)
  gap_closed   (T0 - Tf) / (T0 - floor), the fraction of the reachable error
               removed; floor = --floor (default 4.5 mm, the RMS of a settled
               dough vs its own matched box, targets/box_settled.obj)
The node-based success of analyze_run.py (all 8 nodes within 1 cm) says
little about the shape; use this for the paper's success rate.

Usage:
  python3 examples/deform/analysis/shape_metrics.py <run_dir> [...]
      [--target-mesh targets/x.obj] [--times 0 1 40 80] [--csv out.csv]
      [--every 1 --success-rms 6.0 --floor 4.5]
Prints, per run, the metrics at the first particle message at or after each
requested sim time (default: 1 s, i.e. settled, and the last message).
"""

import argparse
import os.path as op
import sys

import numpy as np
from scipy.optimize import linear_sum_assignment
from scipy.spatial import cKDTree

sys.path.insert(0, op.dirname(op.abspath(__file__)))
import analyze_run  # noqa: E402  (sets the lcmtypes path)
import lcm  # noqa: E402
import shape_distance as sd  # noqa: E402
from dairlib import lcmt_material_points  # noqa: E402


def target_points(target, n, seed=0):
    """n points filling the target volume (jittered grid, then subsampled)."""
    rng = np.random.default_rng(seed)
    lo, hi = target.lo, target.hi
    if isinstance(target, sd.MeshTarget):
        volume = abs(np.einsum("ij,ij->i", target.tris[:, 0], np.cross(
            target.tris[:, 1], target.tris[:, 2])).sum()) / 6
    else:
        volume = np.prod(hi - lo)
    h = (volume / (4 * n)) ** (1 / 3)  # ~4x oversampled, then subsampled
    axes = [np.arange(a + h / 2, b, h) for a, b in zip(lo, hi)]
    grid = np.stack(np.meshgrid(*axes, indexing="ij"), -1).reshape(-1, 3)
    grid += rng.uniform(-h / 2, h / 2, grid.shape)
    if isinstance(target, sd.MeshTarget):
        grid = grid[sd.winding_number(grid, target.tris) > 0.5]
    else:
        grid = grid[np.all((grid >= lo) & (grid <= hi), axis=1)]
    return grid[rng.choice(len(grid), size=n, replace=len(grid) < n)]


def metrics(particles, target, tpts):
    d1, _ = cKDTree(tpts).query(particles)
    d2, _ = cKDTree(particles).query(tpts)
    cd = 0.5 * (d1.mean() + d2.mean())
    cost = np.linalg.norm(particles[:, None] - tpts[None], axis=2)
    rows, cols = linear_sum_assignment(cost)
    emd = cost[rows, cols].mean()
    t = np.sqrt(target.particle_distance(particles))
    return 1e3 * cd, 1e3 * emd, 1e3 * t


def particle_frames(log_path, times):
    """(t, particles) at the first message at or after each time; a time of
    -1 means the last message."""
    log = lcm.EventLog(log_path, "r")
    want = sorted(t for t in times if t >= 0)
    out, last = [], None
    for event in log:
        if event.channel != "MPM_POINT_POSITIONS":
            continue
        last = event.data
        if want:
            msg = lcmt_material_points.decode(event.data)
            t = msg.utime * 1e-6
            while want and t >= want[0]:
                want.pop(0)
                out.append((t, np.array(msg.points, float)))
    if -1 in times and last is not None:
        msg = lcmt_material_points.decode(last)
        out.append((msg.utime * 1e-6, np.array(msg.points, float)))
    return out


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("runs", nargs="+")
    parser.add_argument("--target-mesh")
    parser.add_argument("--times", type=float, nargs="+", default=[0.5, -1])
    parser.add_argument("--csv")
    parser.add_argument("--every", type=float,
                        help="also track T every this many sim seconds")
    parser.add_argument("--success-rms", type=float, default=6.0)
    parser.add_argument("--floor", type=float, default=4.5)
    args = parser.parse_args()
    times = list(args.times)
    if args.every:
        times = sorted(set(times) | set(np.arange(1, 1e4, args.every)))
    summary = []
    rows = []
    print(f"{'run':>7} {'t [s]':>6} {'CD':>6} {'EMD':>6} {'T':>6}  (mm)")
    for run in args.runs:
        log_path = analyze_run.find_log(run)
        if args.target_mesh:
            target = sd.MeshTarget(sd.load_obj(args.target_mesh))
        else:
            node_targets, _ = analyze_run.load_goal(op.dirname(log_path))
            target = sd.Target(node_targets)
        tpts = None
        name = op.basename(op.normpath(run))
        track = []
        printed = set()
        frames = particle_frames(log_path, times)
        for k, (t, particles) in enumerate(frames):
            last = k == len(frames) - 1 and -1 in args.times
            if args.every and not last and not any(
                    x <= t < x + 0.5 for x in args.times if x >= 0):
                tt = 1e3 * np.sqrt(target.particle_distance(particles))
                track.append((t, tt))
                continue
            if tpts is None or len(tpts) != len(particles):
                tpts = target_points(target, len(particles))
            cd, emd, tt = metrics(particles, target, tpts)
            track.append((t, tt))
            if t in printed:
                continue
            printed.add(t)
            print(f"{name:>7} {t:6.1f} {cd:6.2f} {emd:6.2f} {tt:6.2f}")
            rows.append((name, t, cd, emd, tt))
        if args.every and track:
            track.sort()
            ts, rms = np.array(track).T
            t0 = rms[np.searchsorted(ts, 0.5) if ts[-1] >= 0.5 else 0]
            hit = np.where(rms <= args.success_rms)[0]
            gap = (t0 - rms[-1]) / max(t0 - args.floor, 1e-9)
            summary.append((name, t0, rms[-1], rms.min(),
                            ts[hit[0]] if len(hit) else None, gap))
    if summary:
        print(f"\nshape success: T <= {args.success_rms} mm "
              f"(floor {args.floor} mm)")
        print(f"{'run':>7} {'T0':>6} {'Tf':>6} {'Tmin':>6} {'success_s':>9} "
              f"{'gap_closed':>10}")
        for name, t0, tf, tmin, ts_, gap in summary:
            st = "-" if ts_ is None else f"{ts_:.1f}"
            print(f"{name:>7} {t0:6.2f} {tf:6.2f} {tmin:6.2f} {st:>9} {gap:10.2f}")
        n = sum(x[4] is not None for x in summary)
        print(f"successes: {n}/{len(summary)}; mean gap_closed "
              f"{np.mean([x[5] for x in summary]):.2f}")
    if args.csv:
        with open(args.csv, "w") as f:
            f.write("run,t,chamfer_mm,emd_mm,surface_rms_mm\n")
            for row in rows:
                f.write(",".join(str(x) for x in row) + "\n")


if __name__ == "__main__":
    main()
