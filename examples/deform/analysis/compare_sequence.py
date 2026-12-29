#!/usr/bin/env python3
"""T-092: is a target harder when the dough starts from another shape?

Reads the score_sequence.json of finished runs (score_sequence.py writes it).
1. Each target of a sequence against the runs that shape only this target from
   the block (their score.json).  Seeds differ, so the groups are not paired.
   The first target of a sequence also starts from the block: it is the control.
2. SC3 against S2, paired by sequence, seed and target.
3. How much wider than the target the piece is at the end (mean over x and y of
   the 1st to 99th percentile of the particles, minus the target's box), and
   how it goes with T over the targets 2 to 4, each relative to its cell mean of
   the runs from the block: does the piece stay too wide once it has spread?
Differences come with a 95% bootstrap interval of the mean.  In 2 whole runs
are drawn again, because the four targets of one run depend on each other.

Usage: compare_sequence.py [--sc3 E-372 --s2 E-373]
"""
import argparse
import glob
import json
import multiprocessing as mp
import os.path as op

import numpy as np

import run_dirs
import shape_distance as sd
import shape_metrics as sm
from score_runs import TARGET_DIR

SINGLE = {"sc3": ["E-336"], "s2": ["E-280", "E-281", "E-282", "E-283"]}


def interval(draws):
    return "[{:+.2f}, {:+.2f}]".format(*np.percentile(draws, [2.5, 97.5]))


def widths(job):
    """[mm] too wide at each (time, target)."""
    run, todo = job
    frames = sm.particle_frames(glob.glob(op.join(run, "simlog-*"))[0],
                                [t for t, _ in todo])
    out = []
    for t, name in todo:
        P = min(frames, key=lambda f: abs(f[0] - t))[1]
        mesh = sd.load_obj(op.join(TARGET_DIR, name + ".obj")).reshape(-1, 3)
        ext = np.subtract(*np.percentile(P[:, :2], [99, 1], axis=0))
        out.append(1e3 * float(np.mean(ext - np.ptp(mesh[:, :2], axis=0))))
    return out


def width_table(single, runs, exps):
    jobs, labels = [], []
    for method, exp in exps.items():
        for s in single:
            if s["exp"] in SINGLE[method] and s["t_end"] >= 59:
                jobs.append((s["run"], [(s["t_end"] - 0.1, s["target"])]))
                labels.append([(method, "block", 0, s["target"], s["Tf"])])
        for r in runs:
            if r["exp"] == exp:
                ps = [p for p in r["phases"] if p["done"]]
                jobs.append((r["run"], [(p["start"] + 59.9, p["target"]) for p in ps]))
                labels.append([(method, r["config"][:4], k, p["target"], p["Tf"])
                               for k, p in enumerate(ps)])
    cells = {}
    with mp.Pool(8) as pool:
        for lab, wid in zip(labels, pool.map(widths, jobs)):
            for (*key, T), w in zip(lab, wid):
                cells.setdefault(tuple(key), []).append((w, T))
    print("\nwidth beyond the target at the end [mm]")
    for (method, seq, k, target), v in sorted(cells.items()):
        print(f"  {method:3} {seq:5} {k + 1} {target:14} "
              f"{np.mean(v, 0)[0]:+5.1f} (n={len(v)})")
    for method in exps:
        d = [np.subtract(x, np.mean(cells[method, "block", 0, key[3]], 0))
             for key, v in cells.items()
             if key[0] == method and key[1] != "block" and key[2] for x in v]
        if len(d) > 2:
            w, T = np.array(d).T
            print(f"  {method}: extra width {w.mean():+.1f} mm, extra T "
                  f"{T.mean():+.2f} mm, correlation {np.corrcoef(w, T)[0, 1]:.2f} "
                  f"(n={len(d)})")


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--sc3", default="E-372")
    ap.add_argument("--s2", default="E-373")
    ap.add_argument("--logs", default=run_dirs.LOGS)
    a = ap.parse_args()
    rng = np.random.default_rng(0)
    single = [json.load(open(f)) for f in run_dirs.files("score.json", a.logs)]
    runs = [json.load(open(f))
            for f in run_dirs.files("score_sequence.json", a.logs)]
    T = {}
    for method, exp in (("sc3", a.sc3), ("s2", a.s2)):
        mine = [r for r in runs if r["exp"] == exp]
        short = [r["run"] for r in mine
                 if len(r["phases"]) < 4 or not all(p["done"] for p in r["phases"])]
        print(f"\n{method} ({exp}): {len(mine)} runs, unfinished: {short or 'none'}")
        cells = {}
        for r in mine:
            seq = r["config"][:4]
            for k, p in enumerate(r["phases"]):
                if not p["done"]:
                    continue
                before = r["phases"][k - 1]["target"] if k else "block"
                cells.setdefault((seq, k, before, p["target"]), []).append(p)
                T[method, seq, r["seed"], k] = p["Tf"]
        later = []
        for (seq, k, before, target), ps in sorted(cells.items()):
            ref = [s for s in single if s["exp"] in SINGLE[method]
                   and s["target"] == target and s["t_end"] >= 59]
            x, y = (np.array([p["Tf"] for p in g]) for g in (ps, ref))
            d = (rng.choice(x, (10000, len(x))).mean(1)
                 - rng.choice(y, (10000, len(y))).mean(1))
            if k:
                later.append((x.mean() - y.mean(), d))
            hits = [sum(p["success"] is not None for p in g) for g in (ps, ref)]
            C = [np.mean([p["C"] for p in g]) for g in (ps, ref)]
            print(f"  {seq} {k + 1}. {before:>14} -> {target:14} T {x.mean():.2f} "
                  f"({hits[0]}/{len(x)}, C {C[0]:.2f}) | from the block "
                  f"{y.mean():.2f} ({hits[1]}/{len(y)}, C {C[1]:.2f}) | "
                  f"{x.mean() - y.mean():+.2f} {interval(d)}")
        if later:
            # The cells are treated as independent here.
            print(f"  targets 2 to 4, mean difference "
                  f"{np.mean([m for m, _ in later]):+.2f} "
                  f"{interval(np.mean([d for _, d in later], 0))}")
    pairs = {}
    for (method, *key), v in T.items():
        if method == "sc3" and ("s2", *key) in T:
            pairs.setdefault(tuple(key[:2]), {})[key[2]] = v - T[("s2", *key)]
    if pairs:
        print("\nSC3 minus S2, final T")
        D = [list(v.values()) for v in pairs.values()]
        idx = rng.integers(0, len(D), (10000, len(D)))
        sums, ns = np.array([sum(v) for v in D]), np.array([len(v) for v in D])
        flat = sum(D, [])
        print(f"  all {len(flat)} pairs of {len(D)} runs: {np.mean(flat):+.2f} "
              f"{interval(sums[idx].sum(1) / ns[idx].sum(1))}, SC3 lower in "
              f"{sum(v < 0 for v in flat)}")
        for k in range(4):
            v = [p[k] for p in pairs.values() if k in p]
            print(f"  target {k + 1}: {np.mean(v):+.2f} (n={len(v)})")
    width_table(single, runs, {"sc3": a.sc3, "s2": a.s2})


if __name__ == "__main__":
    main()
