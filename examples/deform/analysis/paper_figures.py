#!/usr/bin/env python3
"""Result figures of the paper (T-070), from finished runs.

shapes.pdf: height maps, one row per moved target: target, settled dough, and
    the final dough of each method.  Shown is the run with the median final T.
error.pdf: shape error T over time, one panel per moved target: mean over the
    runs of each method, band = their range.

Sets: starts (ten random starts, E-241 to E-246), nominal (E-228 to E-231,
E-235, E-236), starts22 and nominal22 (the same with surf22, T-077), dev
(development runs, only to test this script).

wall.pdf (--set wall, or wall_dev for seed 20): the bar beside a wall (T-079),
height maps above T over time.

Usage: paper_figures.py <out dir> [--set starts22] [--logs DIR] [--jobs 2]
Clouds and T(t) of each run are cached in <run>/curve.npz.
"""
import argparse
import glob
import multiprocessing as mp
import os.path as op
import re
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
from scipy.spatial import cKDTree  # noqa: E402

sys.path.insert(0, op.dirname(op.abspath(__file__)))
import run_dirs  # noqa: E402
import shape_distance as sd  # noqa: E402
import shape_metrics as sm  # noqa: E402
from height_error import BIAS, HeightTarget  # noqa: E402
from score_runs import FLOOR, TARGET_DIR, T_START, score  # noqa: E402
from shape_figure import GRID, INK, INK2, SEQ, SERIES  # noqa: E402

TARGETS = [("box_flat75_x3", "Slab"), ("groove_d20_x3", "Groove"),
           ("cross_d20_y3", "Cross"), ("bowl_d20_xy25", "Bowl")]
SETS = {
    "starts": {"Ours": ["E-241", "E-242", "E-243", "E-244"],
               "Told push, then press": ["E-246"], "Greedy press": ["E-245"]},
    "nominal": {"Ours": ["E-228", "E-229", "E-230", "E-231"],
                "Told push, then press": ["E-236"], "Greedy press": ["E-235"]},
    "starts22": {"Ours": ["E-285", "E-286", "E-287", "E-288"],
                 "Told push, then press": ["E-246"], "Greedy press": ["E-245"]},
    "nominal22": {"Ours": ["E-280", "E-281", "E-282", "E-283"],
                  "Told push, then press": ["E-236"], "Greedy press": ["E-235"]},
    "starts_sc3": {"Ours": ["E-337"], "Told push, then press": ["E-246"], "Greedy press": ["E-245"]},
    "nominal_sc3": {"Ours": ["E-336"], "Fixed strokes": ["E-280", "E-281", "E-282", "E-283"],
                    "Told push, then press": ["E-236"], "Greedy press": ["E-235"]},
    "starts_sc3_36": {"Ours": ["E-392:SC3 final"], "Told push, then press": ["E-246"], "Greedy press": ["E-245"]},
    "nominal_sc3_36": {"Ours": ["E-396:SC3 final"], "Fixed strokes": ["E-396:S2 final"],
                       "Told push, then press": ["E-236"], "Greedy press": ["E-235"]},
    "dev": {"Ours": ["E-220", "E-221", "E-222", "E-223"],
            "Told push, then press": ["E-118"],
            "Greedy press": ["E-102", "E-109"]},
}
# T-079: name, start of the run's note
WALL = {
    "wall": [("Ours", "E-309: final, wall, planner knows it"),
             ("Wall not\nin model", "E-309: final, wall, planner does not know it"),
             ("No wall", "E-309: final, no wall"),
             ("Scripted\nsqueeze", "E-305: T-079 scripted squeeze, wall")],
    "wall_sc3": [("Ours", "E-340: SC3 final, wall, planner knows it"),
                 ("Wall not\nin model", "E-340: SC3 final, wall, planner does not know it"),
                 ("No wall", "E-340: SC3 final, no wall"),
                 ("Scripted\nsqueeze", "E-305: T-079 scripted squeeze, wall")],
    "wall_sc3_36": [("Ours", "E-399: SC3 final, wall, planner knows it"),
                    ("Wall not\nin model", "E-399: SC3 final, wall, planner does not know it"),
                    ("No wall", "E-399: SC3 final, no wall"),
                    ("Scripted\nsqueeze", "E-305: T-079 scripted squeeze, wall")],
    "wall_dev": [("Ours", "E-306: T-079 wall, planner knows it"),
                 ("Wall not\nin model", "E-306: T-079 wall, planner does not know it"),
                 ("No wall", "E-306: T-079 no wall"),
                 ("Scripted\nsqueeze", "E-305: T-079 scripted squeeze, wall")],
}
WALL_BOX = (0.28, 0.285, 0.48, 0.31)  # x_min, y_min, x_max, y_max [m]
T_GRID = np.arange(1.0, 61.0)


def curve(run):
    """T at T_START and every second, first and last cloud, target name."""
    s = score((run, None, 1.0, False))
    if "error" in s or s["t_end"] < 59:
        return None
    cache = op.join(run, "curve.npz")
    if op.exists(cache):
        c = dict(np.load(cache))
        if str(c["target"]) == s["target"]:
            return s, c
    if "T" not in s:  # scored before score_runs.py kept the curve
        s = score((run, None, 1.0, True))
    frames = sm.particle_frames(glob.glob(op.join(run, "simlog-*"))[0], [T_START, -1])
    c = dict(t=np.array(s["t"]), T=np.array(s["T"]), start=frames[0][1], end=frames[-1][1], target=s["target"])
    np.savez_compressed(cache, **c)
    return s, c


def collect(logs, exps, jobs):
    found, ids = {}, {e.split(":")[0] for e in exps}
    for info in run_dirs.files("run_info.txt", logs):
        d = op.dirname(info)
        note = re.search(r"^note: ((E-\d+).*)$", open(info).read(), re.M)
        sim = op.join(d, "proc_simulator.txt")
        if (note and note.group(2) in ids and op.exists(sim) and
                "reached end time 60" in open(sim, errors="replace").read()):
            found[note.group(1)] = d
    with mp.Pool(jobs) as pool:
        return [r for r in pool.map(curve, found.values(), chunksize=1) if r]


def style():
    plt.rcParams.update({"font.size": 7, "font.family": "serif",
                         "text.color": INK, "axes.labelcolor": INK2,
                         "xtick.color": INK2, "ytick.color": INK2,
                         "axes.edgecolor": GRID, "pdf.fonttype": 42,
                         # Compressed images of few colors (the flat slab)
                         # get black stripes in poppler.
                         "pdf.compression": 0})


def dough_map(P, XY, z0):
    near = cKDTree(P[:, :2]).query_ball_point(XY.reshape(-1, 2), 0.005)
    z = np.array([P[k, 2].max() + BIAS if k else np.nan for k in near])
    return 1e3 * (z - z0).reshape(XY.shape[:2])


def target_map(mesh, XY, step):
    T = HeightTarget(mesh, bias=BIAS)
    dist, near = cKDTree(T.xy).query(XY.reshape(-1, 2))
    return np.where(dist < step, 1e3 * (T.h_raw[near] - mesh.lo[2]),
                    np.nan).reshape(XY.shape[:2])


def height_bar(fig, im, rect):
    cb = fig.colorbar(im, cax=fig.add_axes(rect), orientation="horizontal")
    cb.outline.set_visible(False)
    cb.set_ticks([0, 25, 50], labels=["0", "25", "50+"])
    cb.ax.tick_params(length=0, pad=1, labelsize=6)
    cb.ax.text(1.04, 0.5, "height [mm]", transform=cb.ax.transAxes, va="center",
               fontsize=6, color=INK2)


def wall(out, methods, found):
    """One row of height maps (run with the median T) above T over time."""
    cols = ["Target", "Start", *[m for m, _ in methods]]
    fig = plt.figure(figsize=(3.45, 2.35))
    mesh = sd.MeshTarget(sd.load_obj(op.join(TARGET_DIR, "bar_x10_wall.obj")))
    step, half = 0.0025, (0.068, 0.068)
    mid = (0.38, 0.255)
    ax_x, ax_y = (np.arange(m - h, m + h, step) for m, h in zip(mid, half))
    XY = np.stack(np.meshgrid(ax_x, ax_y), -1)
    ext = 100 * np.array([ax_x[0], ax_x[-1], ax_y[0], ax_y[-1]])
    groups = {m: sorted((r for r in found if r[0]["note"].startswith(note)),
                        key=lambda r: r[0]["Tf"]) for m, note in methods}
    curves = fig.add_axes([0.105, 0.13, 0.88, 0.33])
    w = 0.98 / len(cols)
    im = None
    for j, col in enumerate(cols):
        ax = fig.add_axes([0.01 + j * w, 0.64, w * 0.95, w * 0.95 * 3.45 / 2.35])
        ax.set_xticks([]), ax.set_yticks([])
        ax.spines[:].set_color(GRID)
        ax.set_xlim(ext[:2]), ax.set_ylim(ext[2:]), ax.set_aspect("equal")
        rs = groups.get(col, [])
        shown = rs[(len(rs) - 1) // 2] if rs else None
        first = next((g[0] for g in groups.values() if g), None)
        grid = (target_map(mesh, XY, step) if col == "Target" else
                dough_map(first[1]["start"], XY, mesh.lo[2]) if col == "Start" and first else
                dough_map(shown[1]["end"], XY, mesh.lo[2]) if shown else None)
        if grid is not None:
            im = ax.imshow(grid, origin="lower", extent=ext, cmap=SEQ, vmin=0, vmax=50)
        if col != "No wall":
            b = 100 * np.array(WALL_BOX)
            ax.add_patch(plt.Rectangle(b[:2], *(b[2:] - b[:2]), color=INK2, lw=0))
        box = 100 * np.array([mesh.lo[:2], mesh.hi[:2]])
        ax.add_patch(plt.Rectangle(box[0], *(box[1] - box[0]), fill=False, ec=INK,
                                   lw=0.5, ls=(0, (3, 2))))
        if shown:
            ax.text(0.96, 0.04, f"{shown[0]['Tf']:.1f}", fontsize=6, ha="right",
                    va="bottom", transform=ax.transAxes)
        ax.set_title(col, fontsize=6, pad=2)
    height_bar(fig, im, [0.33, 0.575, 0.4, 0.018])
    t = np.array([T_START, *T_GRID])
    for (m, _), color in zip(methods, SERIES):
        if not groups[m]:
            continue
        Y = np.array([np.interp(t, c["t"], c["T"]) for _, c in groups[m]])
        curves.fill_between(t, Y.min(0), Y.max(0), color=color, alpha=0.15, lw=0)
        curves.plot(t, Y.mean(0), color=color, lw=1.3, label=m.replace("\n", " "))
    curves.axhline(6, color=INK2, lw=0.6, ls=(0, (3, 2)))
    curves.text(59, 5.7, "success", ha="right", va="top", fontsize=6, color=INK2)
    curves.set_xlim(0, 60), curves.set_ylim(4, 20)
    curves.set_xticks([0, 20, 40, 60]), curves.set_yticks([5, 10, 15, 20])
    curves.set_xlabel("time [s]", labelpad=1)
    curves.set_ylabel("$T$ [mm]", labelpad=2)
    curves.grid(axis="y", color=GRID, lw=0.5), curves.set_axisbelow(True)
    curves.spines[["top", "right", "left"]].set_visible(False)
    curves.tick_params(length=0)
    curves.legend(loc="upper right", ncol=2, frameon=False, fontsize=6,
                  handlelength=1.4, borderaxespad=0)
    for e in ("pdf", "png"):
        fig.savefig(op.join(out, "wall." + e), dpi=250)
    for m, _ in methods:
        print(f"{m!r:24} n={len(groups[m])}  T {[round(r[0]['Tf'], 2) for r in groups[m]]}")


def shapes(out, methods, groups):
    cols = ["Target", "Start", *methods]
    fig, axes = plt.subplots(len(TARGETS), len(cols), squeeze=False,
                             figsize=(3.45, 3.45 * len(TARGETS) / len(cols) + 0.45))
    fig.subplots_adjust(left=0.05, right=0.99, top=0.915, bottom=0.09,
                        wspace=0.04, hspace=0.04)
    half, step = 0.075, 0.0025
    for i, (name, label) in enumerate(TARGETS):
        mesh = sd.MeshTarget(sd.load_obj(op.join(TARGET_DIR, name + ".obj")))
        mid = (mesh.lo[:2] + mesh.hi[:2]) / 2
        # The window also holds the start, which lies up to 3.5 cm away.
        mid = mid + (np.array([0.38, 0.25]) - mid) * 0.5
        ax_x, ax_y = (np.arange(m - half, m + half, step) for m in mid)
        XY = np.stack(np.meshgrid(ax_x, ax_y), -1)

        maps = {"Target": target_map(mesh, XY, step)}
        for m in methods:
            rs = sorted(groups.get((m, name), []), key=lambda r: r[0]["Tf"])
            if rs:
                s, c = rs[(len(rs) - 1) // 2]
                maps[m] = dough_map(c["end"], XY, mesh.lo[2])
                maps[m + " T"] = s["Tf"]
                if m == "Ours":
                    maps["Start"] = dough_map(c["start"], XY, mesh.lo[2])
        for j, col in enumerate(cols):
            ax = axes[i, j]
            ax.set_xticks([]), ax.set_yticks([])
            ax.spines[:].set_color(GRID)
            ext = 100 * np.array([ax_x[0], ax_x[-1], ax_y[0], ax_y[-1]])
            ax.set_xlim(ext[:2]), ax.set_ylim(ext[2:]), ax.set_aspect("equal")
            if col in maps:
                im = ax.imshow(maps[col], origin="lower", extent=ext, cmap=SEQ,
                               vmin=0, vmax=50)
            box = 100 * np.array([mesh.lo[:2], mesh.hi[:2]])
            ax.add_patch(plt.Rectangle(box[0], *(box[1] - box[0]), fill=False,
                                       ec=INK, lw=0.5, ls=(0, (3, 2))))
            if col + " T" in maps:
                ax.text(0.96, 0.04, f"{maps[col + ' T']:.1f}", fontsize=6,
                        ha="right", va="bottom", transform=ax.transAxes)
            if i == 0:
                ax.set_title(col.replace(", then", ",\nthen"), fontsize=6.5, pad=2)
            if j == 0:
                ax.set_ylabel(label, fontsize=7, color=INK, labelpad=2)
    height_bar(fig, im, [0.33, 0.055, 0.4, 0.013])
    for ext in ("pdf", "png"):
        fig.savefig(op.join(out, "shapes." + ext), dpi=250)


def error(out, methods, groups):
    fig, axes = plt.subplots(1, len(TARGETS), figsize=(7.1, 1.65), sharey=True)
    fig.subplots_adjust(left=0.055, right=0.99, top=0.8, bottom=0.2, wspace=0.07)
    for ax, (name, label) in zip(axes, TARGETS):
        for m, color in zip(methods, SERIES):
            rs = groups.get((m, name), [])
            if not rs:
                continue
            Y = np.array([np.interp([T_START, *T_GRID], c["t"], c["T"]) for _, c in rs])
            t = np.array([T_START, *T_GRID])
            ax.fill_between(t, Y.min(0), Y.max(0), color=color, alpha=0.15, lw=0)
            ax.plot(t, Y.mean(0), color=color, lw=1.3, label=m)
        ax.axhline(FLOOR, color=INK2, lw=0.6, ls=(0, (3, 2)))
        ax.set_title(label, fontsize=7, pad=3)
        ax.set_xlim(0, 60), ax.set_ylim(0, 30)
        ax.set_xticks([0, 20, 40])
        ax.set_xlabel("time [s]", labelpad=1)
        ax.grid(axis="y", color=GRID, lw=0.5), ax.set_axisbelow(True)
        ax.spines[["top", "right", "left"]].set_visible(False)
        ax.tick_params(length=0)
    axes[0].text(59, FLOOR - 0.5, "best measurable", ha="right", va="top",
                 fontsize=6, color=INK2)
    axes[0].set_ylabel("shape error $T$ [mm]", labelpad=2)
    seen = {}
    for ax in axes:
        for h, l in zip(*ax.get_legend_handles_labels()):
            seen.setdefault(l, h)
    fig.legend(seen.values(), seen.keys(), loc="upper center", ncol=len(seen),
               frameon=False, fontsize=7, handlelength=1.4, borderaxespad=0.1)
    for ext in ("pdf", "png"):
        fig.savefig(op.join(out, "error." + ext), dpi=250)


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("out")
    ap.add_argument("--set", default="starts", choices=[*SETS, *WALL])
    ap.add_argument("--logs", default=run_dirs.LOGS)
    ap.add_argument("--jobs", type=int, default=2)
    a = ap.parse_args()
    if a.set in WALL:
        found = collect(a.logs, {n.split(":")[0] for _, n in WALL[a.set]}, a.jobs)
        style()
        return wall(a.out, WALL[a.set], found)
    methods = SETS[a.set]
    groups = {}
    for s, c in collect(a.logs, {e for v in methods.values() for e in v}, a.jobs):
        m = next((k for k, v in methods.items() if run_dirs.of(s, v)), None)
        if m is None:
            continue
        groups.setdefault((m, s["target"]), []).append((s, c))
    for (m, t), rs in sorted(groups.items()):
        print(f"{m:22} {t:14} n={len(rs)}  T {np.mean([s['Tf'] for s, _ in rs]):.2f}")
    style()
    shapes(a.out, list(methods), groups)
    error(a.out, list(methods), groups)


if __name__ == "__main__":
    main()
