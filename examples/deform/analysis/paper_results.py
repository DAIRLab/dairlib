#!/usr/bin/env python3
"""Tables of the paper (T-070), written from the scored runs.

Writes main.tex, ablations.tex and summary.txt into <out dir>.  Only runs that
reached 60 s count; a run repeated under the same note counts once (the last).
Cells without runs say \\pending{}, cells with fewer runs than planned carry the
number of runs.  Intervals are 95% bootstrap intervals of the mean; differences
are paired by seed or by starting condition.

Usage: paper_results.py <out dir> [--logs /home/bibit/logs/2026] [--jobs 2]
"""
import argparse
import glob
import multiprocessing as mp
import os
import os.path as op
import re
import sys

import numpy as np

sys.path.insert(0, op.dirname(op.abspath(__file__)))
from score_runs import score  # noqa: E402

MOVED = ["box_flat75_x3", "groove_d20_x3", "cross_d20_y3", "bowl_d20_xy25"]
CENTRED = ["box_flat75", "groove_d20", "cross_d20", "bowl_d20"]
# block title, targets, runs planned per cell, {method: experiments}
MAIN = [
    ("Ten random starts, moved targets", MOVED, 10,
     {"Ours": ["E-241", "E-242", "E-243", "E-244"],
      "Greedy press": ["E-245"], "Told push, then press": ["E-246"]}),
    ("Nominal start, moved targets", MOVED, 10,
     {"Ours": ["E-228", "E-229", "E-230", "E-231"],
      "Greedy press": ["E-235"], "Told push, then press": ["E-236"]}),
    ("Nominal start, centred targets", CENTRED, 5,
     {"Ours": ["E-232"], "Greedy press": ["E-237"]}),
]
SCRIPTED = {"E-235": 3, "E-236": 3, "E-237": 3}  # repeats of scripted runs
SEEDS = range(30, 35)
# config suffix -> name in the ablation table
ABLATIONS = [
    ("", "Full method"),
    ("_8node", "No ninth node"),
    ("_rigiddent", "Rigid ninth node"),
    ("_k1000", "Rigid network"),
    ("_k2", "Network at $2\\times$ material strength"),
    ("_k1", "Network at $1\\times$ material strength"),
    ("_oldmodel", "Reduced model not calibrated"),
    ("_geomonly", "Geometry only, no reduced model"),
    ("_nodecost", "Node cost"),
    ("_surfcost", "Surface cost of the 9 nodes"),
    ("_sumcost", "Cost summed over knots"),
    ("_noentry", "Pushes may enter the target"),
    ("_few", "4 or 5 instead of 13 locations"),
    ("_c3few", "4 or 5 locations, with C3 plans"),
]
ABLATION_EXPS = {"E-228", "E-229", "E-233", "E-234", "E-239", "E-240"}
WANTED = ABLATION_EXPS | {e for b in MAIN for es in b[3].values() for e in es}


def ci(v, n=10000):
    v = np.asarray(v, float)
    draws = np.random.default_rng(0).choice(v, (n, len(v))).mean(1)
    return np.percentile(draws, [2.5, 97.5])


def runs(logs):
    """One finished run per note, for the wanted experiments."""
    out = {}
    for info in sorted(glob.glob(op.join(logs, "12_2*_26", "*", "run_info.txt"))):
        d = op.dirname(info)
        note = re.search(r"^note: ((E-\d+).*)$", open(info).read(), re.M)
        sim = op.join(d, "proc_simulator.txt")
        if not note or note.group(2) not in WANTED or not op.exists(sim):
            continue
        if "reached end time 60" in open(sim, errors="replace").read():
            out[note.group(1)] = d
    return list(out.values())


def cell(rs, planned, key="Tf", digits=2):
    if not rs:
        return "\\pending{}"
    v = [r[key] for r in rs]
    s = f"{np.mean(v):.{digits}f}"
    if len(v) >= 5 and np.ptp(v) > 0.5 * 10 ** -digits:
        lo, hi = ci(v)
        s += f"\\,{{\\scriptsize[{lo:.{digits}f}, {hi:.{digits}f}]}}"
    if len(rs) < planned:
        s += f"\\,\\pending{{{len(rs)}/{planned}}}"
    return s


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("out")
    ap.add_argument("--logs", default="/home/bibit/logs/2026")
    ap.add_argument("--jobs", type=int, default=2)
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)
    found = runs(a.logs)
    with mp.Pool(a.jobs) as pool:
        res = pool.map(score, [(r, None, 1.0, False) for r in found], chunksize=1)
    bad = [r for r in res if "error" in r]
    res = [r for r in res if "error" not in r and r["t_end"] >= 59]
    summary = [f"{len(res)} finished runs"] + [f"NOT SCORED {r}" for r in bad]

    lines = []
    for title, targets, planned, methods in MAIN:
        lines.append(f"\\multicolumn{{8}}{{l}}{{\\emph{{{title}}}}} \\\\")
        for method, exps in methods.items():
            cells, ok, n = [], 0, 0
            for t in targets:
                rs = [r for r in res if r["exp"] in exps and r["target"] == t]
                want = SCRIPTED.get(exps[0], planned)
                cells.append(cell(rs, want))
                if "flat75" not in t:
                    cells.append(f"{np.mean([r['C'] for r in rs]):.2f}" if rs
                                 else "\\pending{}")
                hit = [r["success"] for r in rs if r["success"] is not None]
                if rs:
                    summary.append(
                        f"{title} | {method} | {t}: n={len(rs)} T {np.mean([r['Tf'] for r in rs]):.2f}"
                        f" gap {np.mean([r['gap'] for r in rs]):.2f}"
                        f" H {np.mean([r['H'] for r in rs]):.1f} success {len(hit)}/{len(rs)}"
                        + (f" median {np.median(hit):.0f} s" if hit else ""))
            lines.append(f"{method} & " + " & ".join(cells) + " \\\\")
        lines.append("\\midrule")
    open(op.join(a.out, "main.tex"), "w").write(
        "% written by dairlib examples/deform/analysis/paper_results.py\n"
        + "\n".join(lines[:-1]) + "\n")

    lines, by = [], {}
    for r in res:
        if r["exp"] in ABLATION_EXPS and r["seed"] in SEEDS:
            m = re.fullmatch(r"(flat75x3|groove_x3)_surf21_noc3_12(_\w+)?", r["config"])
            if m:
                by.setdefault((m[1], m[2] or ""), {})[r["seed"]] = r
    for suffix, name in ABLATIONS:
        cells = []
        for t in ("flat75x3", "groove_x3"):
            rs, ref = by.get((t, suffix), {}), by.get((t, ""), {})
            c = cell(list(rs.values()), len(SEEDS)).split("\\,{\\script")[0]
            d = [rs[k]["Tf"] - ref[k]["Tf"] for k in rs if k in ref]
            if suffix == "":
                diff = "--"
            elif not d:
                diff = "\\pending{}"
            else:
                lo, hi = ci(d)
                diff = f"${np.mean(d):+.2f}$\\,{{\\scriptsize[{lo:.2f}, {hi:.2f}]}}"
                summary.append(f"ablation {name} | {t}: n={len(d)} dT {np.mean(d):+.2f} [{lo:.2f}, {hi:.2f}]")
            cells += [c, diff]
        lines.append(f"{name} & " + " & ".join(cells) + " \\\\")
    open(op.join(a.out, "ablations.tex"), "w").write(
        "% written by dairlib examples/deform/analysis/paper_results.py\n"
        + "\n".join(lines) + "\n")
    open(op.join(a.out, "summary.txt"), "w").write("\n".join(summary) + "\n")
    print("\n".join(summary))


if __name__ == "__main__":
    main()
