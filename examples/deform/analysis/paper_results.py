#!/usr/bin/env python3
"""Tables of the paper (T-070), written from the scored runs.

Writes main.tex, ablations.tex, c3.tex, wall.tex and summary.txt into <out dir>.  Only runs that
reached 60 s count; a run repeated under the same note counts once (the last).
Cells without runs say \\pending{}, cells with fewer runs than planned carry the
number of runs.  Intervals are 95% bootstrap intervals of the mean; differences
are paired by seed or by starting condition.

Usage: paper_results.py <out dir> [--logs /home/bibit/logs] [--jobs 2] [--version surf21 | surf22 | sc3 | sc3_36]
"""
import argparse
import multiprocessing as mp
import os
import os.path as op
import re
import sys

import numpy as np

sys.path.insert(0, op.dirname(op.abspath(__file__)))
import run_dirs  # noqa: E402
from run_dirs import of  # noqa: E402
from score_runs import score  # noqa: E402

MOVED = ["box_flat75_x3", "groove_d20_x3", "cross_d20_y3", "bowl_d20_xy25"]
CENTRED = ["box_flat75", "groove_d20", "cross_d20", "bowl_d20"]
# Experiments of each version of the planner
EXPERIMENTS = {
    "surf21": dict(starts=["E-241", "E-242", "E-243", "E-244"],
                   nominal=["E-228", "E-229", "E-230", "E-231"], centred=["E-232"], cem=[],
                   ablations=["E-228", "E-229", "E-233", "E-234", "E-239", "E-240"],
                   seeds=range(30, 35)),
    "surf22": dict(starts=["E-285", "E-286", "E-287", "E-288"],
                   nominal=["E-280", "E-281", "E-282", "E-283"], centred=["E-284"],
                   cem=["E-292", "E-293", "E-294", "E-295"],
                   ablations=["E-280", "E-281", "E-289", "E-290"], seeds=range(50, 55)),
    # T-082: C3 at sampled locations; s2: the fixed strokes on the same seeds and starts
    "sc3": dict(starts=["E-337"], nominal=["E-336"], centred=["E-338"],
                cem=["E-292", "E-293", "E-294", "E-295"], ablations=["E-336", "E-339", "E-378", "E-390"],
                realtime=["E-348"],  # T-085: exact QPs, every plan one period late
                s2_realtime=["E-349"],  # T-085: the fixed strokes, every plan one period late
                s2=dict(starts=["E-285", "E-286", "E-287", "E-288"],
                        nominal=["E-280", "E-281", "E-282", "E-283"]),
                seeds=range(50, 55)),
    # T-097: 36 instead of 12 new start locations, for both planners.  "id:text": runs whose note has the text
    "sc3_36": dict(starts=["E-392:SC3 final"], nominal=["E-396:SC3 final"], centred=["E-397"],
                   cem=["E-292", "E-293", "E-294", "E-295"], ablations=["E-396:SC3 final", "E-400"],
                   realtime=["E-401"], s2_realtime=["E-402"],
                   s2=dict(starts=["E-392:S2 final"], nominal=["E-396:S2 final"]),
                   seeds=range(50, 55)),
}


def main_table(x):
    """block title, targets, runs planned per cell, {method: experiments}"""
    cem = {"Cross-entropy search": x["cem"]} if x["cem"] else {}
    rt = {"Ours, in real time": x["realtime"]} if x.get("realtime") else {}
    s2rt = {"Fixed strokes, in real time": x["s2_realtime"]} if x.get("s2_realtime") else {}
    s2 = {k: {"Fixed strokes": v} for k, v in x.get("s2", {}).items()}
    return [
        ("Ten random starts, moved targets", MOVED, 10,
         {"Ours": x["starts"], **s2.get("starts", {}), "Greedy press": ["E-245"], "Told push, then press": ["E-246"]}),
        ("Nominal start, moved targets", MOVED, 10,
         {"Ours": x["nominal"], **rt, **s2.get("nominal", {}), **s2rt, **cem, "Greedy press": ["E-235"],
          "Told push, then press": ["E-236"]}),
        ("Nominal start, centred targets", CENTRED, 5,
         {"Ours": x["centred"], "Greedy press": ["E-237"]}),
    ]


# runs planned, where it differs from the block: repeats of scripted runs, five seeds
PLANNED = {"E-235": 3, "E-236": 3, "E-237": 3, "E-292": 5}
# config suffix -> name in the ablation table
ABLATIONS = [
    ("", "Full method"),
    ("_noflow", "No flow field"),
    ("_nocen", "No centroid term"),
    ("_8node", "No ninth node"),
    ("_rigiddent", "Rigid ninth node"),
    ("_k1000", "Rigid network"),
    ("_k2", "Network at $2\\times$ material strength"),
    ("_k1", "Network at $1\\times$ material strength"),
    ("_oldmodel", "Model not calibrated"),
    ("_geomonly", "No node motion"),
    ("_nodecost", "Node cost"),
    ("_surfcost", "9-node surface cost"),
    ("_sumcost", "Cost summed over knots"),
    ("_noentry", "Pushes may enter the target"),
    ("_few", "4 or 5 instead of 13 locations"),
    ("_c3few", "4 or 5 locations, with C3 plans"),
]

# T-082: the same for C3 at sampled locations
ABLATIONS_SC3 = [
    ("", "Full method"),
    ("_8node", "No ninth node"),
    ("_rigiddent", "Rigid ninth node"),
    ("_elastic9", "Springs at the ninth node"),  # T-100
    ("_elastic", "Springs in all joints"),
    ("_k8", "Network at $8\\times$ material strength"),
    ("_k2", "Network at $2\\times$ material strength"),
    ("_k1", "Network at $1\\times$ material strength"),
    ("_onegoal", "One goal per location"),
    ("_tablepress", "May push into the table"),
    ("_force50", "Force limit $50$\\,N"),
    ("_noflow", "No flow field"),
    ("_geomonly", "No node motion"),
    ("_nocen", "No centroid term"),
    ("_nodecost", "Node cost"),
]


# T-078: how the plan at a location is found; seeds of the ablations, moved targets
C3 = [("Strokes", None), ("C3", "E-307"), ("Both", "E-308")]
# T-079: name, start of the run's note, runs planned
WALL = [
    ("Ours", "E-309: final, wall, planner knows it", 5),
    ("Ours, wall not in the model", "E-309: final, wall, planner does not know it", 5),
    ("Ours, no wall", "E-309: final, no wall", 5),
    ("Greedy press", "E-310", 1),
    ("Scripted squeeze", "E-305: T-079 scripted squeeze, wall", 1),
]
WALL_SC3 = [(n, w.replace("E-309: final", "E-340: SC3 final"), p) for n, w, p in WALL[:3]] + [
    ("Fixed strokes", WALL[0][1], 5)] + WALL[3:]


WALL_36 = [(n, w.replace("E-309: final", "E-399: SC3 final"), p) for n, w, p in WALL[:3]] + [
    ("Fixed strokes", "E-399: S2 final", 5)] + WALL[3:]


def ci(v, n=10000):
    v = np.asarray(v, float)
    draws = np.random.default_rng(0).choice(v, (n, len(v))).mean(1)
    return np.percentile(draws, [2.5, 97.5])


def runs(logs, wanted):
    """One finished run per note, for the wanted experiments."""
    out = {}
    for info in run_dirs.files("run_info.txt", logs):
        d = op.dirname(info)
        note = re.search(r"^note: ((E-\d+).*)$", open(info).read(), re.M)
        sim = op.join(d, "proc_simulator.txt")
        if not note or note.group(2) not in wanted or not op.exists(sim):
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
    ap.add_argument("--logs", default=run_dirs.LOGS)
    ap.add_argument("--jobs", type=int, default=2)
    ap.add_argument("--version", default="surf21", choices=EXPERIMENTS)
    ap.add_argument("--sc3", default="s6u10", help="version of SC3 (make_sc3_configs.sh)")
    a = ap.parse_args()
    x = EXPERIMENTS[a.version]
    seeds, table = x["seeds"], main_table(x)
    wanted = set(x["ablations"]) | {e for b in table for es in b[3].values() for e in es}
    wanted = {e.split(":")[0] for e in wanted}
    sc3 = a.version.startswith("sc3")
    wall_rows = {"sc3": WALL_SC3, "sc3_36": WALL_36}.get(a.version, WALL)
    if sc3:
        wanted |= {"E-305", "E-309", "E-310", "E-340", "E-399"}
    if a.version == "surf22":
        wanted |= {"E-305", "E-307", "E-308", "E-309", "E-310"}
    os.makedirs(a.out, exist_ok=True)
    found = runs(a.logs, wanted)
    with mp.Pool(a.jobs) as pool:
        res = pool.map(score, [(r, None, 1.0, False) for r in found], chunksize=1)
    bad = [r for r in res if "error" in r]
    res = [r for r in res if "error" not in r and r["t_end"] >= 59]
    summary = [f"{len(res)} finished runs"] + [f"NOT SCORED {r}" for r in bad]

    lines = []
    for title, targets, planned, methods in table:
        lines.append(f"\\multicolumn{{8}}{{l}}{{\\emph{{{title}}}}} \\\\")
        for method, exps in methods.items():
            cells, ok, n = [], 0, 0
            for t in targets:
                rs = [r for r in res if of(r, exps) and r["target"] == t]
                want = PLANNED.get(exps[0], planned)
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

    base = f"{a.version}_noc3_12"
    if sc3:
        base = f"surf22_noc3_12_c3only3c_{a.sc3}"
    more = "_n36" if a.version == "sc3_36" else ""
    lines, by = [], {}
    for r in res:
        if of(r, x["ablations"]) and r["seed"] in seeds:
            m = re.fullmatch(
                rf"(flat75x3|groove_x3)_{base}(_\w+?)?{more}", r["config"])
            if m:
                by.setdefault((m[1], m[2] or ""), {})[r["seed"]] = r
    for suffix, name in ABLATIONS_SC3 if sc3 else ABLATIONS:
        if a.version == "surf21" and suffix in ("_noflow", "_nocen"):
            continue
        cells = []
        for t in ("flat75x3", "groove_x3"):
            rs, ref = by.get((t, suffix), {}), by.get((t, ""), {})
            c = cell(list(rs.values()), len(seeds)).split("\\,{\\script")[0]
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
    if a.version == "surf22":
        lines = []
        for name, exp in C3:
            cells = []
            for t, nominal in zip(MOVED, x["nominal"]):
                rs = [r for r in res if r["exp"] == (exp or nominal)
                      and r["target"] == t and r["seed"] in seeds]
                cells.append(cell(rs, len(seeds)))
                if rs:
                    summary.append(f"C3 table | {name} | {t}: n={len(rs)} "
                                   f"T {np.mean([r['Tf'] for r in rs]):.2f}")
            lines.append(f"{name} & " + " & ".join(cells) + " \\\\")
        open(op.join(a.out, "c3.tex"), "w").write(
            "% written by dairlib examples/deform/analysis/paper_results.py\n"
            + "\n".join(lines) + "\n")
    if a.version != "surf21":
        lines = []
        for name, note, planned in wall_rows:
            rs = [r for r in res if r["note"].startswith(note)]
            hit = [r["success"] for r in rs if r["success"] is not None]
            lines.append(f"{name} & {cell(rs, planned)} & "
                         f"{cell(rs, 0, 'gap')} & " + (f"{len(hit)}/{len(rs)}" if rs else "\\pending{}")
                         + " & " + (f"{np.median(hit):.0f}" if hit else "--") + " \\\\")
            if rs:
                summary.append(f"wall | {name}: n={len(rs)} T {np.mean([r['Tf'] for r in rs]):.2f} "
                               f"gap {np.mean([r['gap'] for r in rs]):.2f} success {len(hit)}/{len(rs)}")
        open(op.join(a.out, "wall.tex"), "w").write(
            "% written by dairlib examples/deform/analysis/paper_results.py\n"
            + "\n".join(lines) + "\n")
    open(op.join(a.out, "summary.txt"), "w").write("\n".join(summary) + "\n")
    print("\n".join(summary))


if __name__ == "__main__":
    main()
