#!/usr/bin/env python3
"""Paper figure: target and final dough height maps, and height error over
time, for several runs on one target (T-043).

Usage: shape_figure.py <out.pdf> --target-mesh <obj> "Label=<run_dir>" [...]
       (at most 3 runs; the first panel is the target, the second the settled
       dough of the first run)
Heights are read as in height_error.py: the highest particle within 8 mm of
each point, plus the 2.5 mm by which particles sit under the surface.
"""
import argparse
import glob
import os.path as op
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
from matplotlib.colors import LinearSegmentedColormap  # noqa: E402
from scipy.spatial import cKDTree  # noqa: E402

sys.path.insert(0, op.dirname(op.abspath(__file__)))
import shape_distance as sd  # noqa: E402
import shape_metrics as sm  # noqa: E402
from height_error import BIAS, HeightTarget  # noqa: E402

INK, INK2, GRID = "#191919", "#666666", "#e7e7e7"
SERIES = ["#257de0", "#f47230", "#00b894"]  # palette slots 1-3
SEQ = LinearSegmentedColormap.from_list("blue", ["#cce3fd", "#84b9f3", "#338ced", "#1b64be", "#0e3d7e"])


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("out")
    ap.add_argument("runs", nargs="+", help="Label=run_dir")
    ap.add_argument("--target-mesh", required=True)
    ap.add_argument("--every", type=float, default=1.0)
    a = ap.parse_args()
    assert len(a.runs) <= len(SERIES)
    mesh = sd.MeshTarget(sd.load_obj(a.target_mesh))
    T = HeightTarget(mesh, bias=BIAS)
    pad, step = 0.02, 0.0025
    ax_x, ax_y = (np.arange(mesh.lo[k] - pad, mesh.hi[k] + pad, step) for k in (0, 1))
    XY = np.stack(np.meshgrid(ax_x, ax_y), -1)

    def dough_map(P):
        near = cKDTree(P[:, :2]).query_ball_point(XY.reshape(-1, 2), 0.005)
        z = np.array([P[i, 2].max() + BIAS if i else np.nan for i in near])
        return 1e3 * (z - mesh.lo[2]).reshape(XY.shape[:2])

    tz = np.full(XY.shape[:2], np.nan)
    k = cKDTree(T.xy).query(XY.reshape(-1, 2))
    raw = np.array([h for h in T.h_raw])
    tz = np.where(k[0] < step, raw[k[1]], np.nan).reshape(tz.shape)
    panels, curves = [("Target", 1e3 * (tz - mesh.lo[2]))], []
    for i, spec in enumerate(a.runs):
        label, run = spec.split("=", 1)
        frames = sm.particle_frames(glob.glob(op.join(run, "simlog-*"))[0],
                                    [*np.arange(1, 61, a.every), -1])
        if i == 0:
            panels.append(("Start", dough_map(frames[0][1])))
        panels.append((label, dough_map(frames[-1][1])))
        curves.append((label, [t for t, _ in frames],
                       [T.score(P)[0] for _, P in frames]))

    plt.rcParams.update({"font.size": 7, "font.family": "serif",
                         "text.color": INK, "axes.labelcolor": INK2,
                         "xtick.color": INK2, "ytick.color": INK2,
                         "axes.edgecolor": GRID, "pdf.fonttype": 42})
    n = len(panels)
    fig = plt.figure(figsize=(7.1, 1.75))
    gs = fig.add_gridspec(1, n + 2, width_ratios=[1] * n + [0.06, 1.5], wspace=0.12,
                          left=0.01, right=0.965, bottom=0.2, top=0.88)
    ext = 100 * np.array([ax_x[0], ax_x[-1], ax_y[0], ax_y[-1]])
    box = 100 * np.array([mesh.lo[:2], mesh.hi[:2]])
    vmax = 50
    for i, (label, Z) in enumerate(panels):
        ax = fig.add_subplot(gs[0, i])
        im = ax.imshow(Z, origin="lower", extent=ext, cmap=SEQ, vmin=0, vmax=vmax)
        ax.add_patch(plt.Rectangle(box[0], *(box[1] - box[0]), fill=False,
                                   ec=INK, lw=0.6, ls=(0, (3, 2))))
        ax.set_title(label, fontsize=7, pad=3)
        ax.set_xticks([]), ax.set_yticks([])
    cb = fig.colorbar(im, cax=fig.add_subplot(gs[0, n]))
    cb.outline.set_visible(False)
    cb.set_ticks([0, 25, 50])
    cb.ax.set_title("mm", fontsize=6, color=INK2, pad=3)
    pos = gs[0, n + 1].get_position(fig)
    ax = fig.add_axes([pos.x0 + 0.075, pos.y0, pos.width - 0.06, pos.height])
    for (label, t, h), c in zip(curves, SERIES):
        ax.plot(t, h, color=c, lw=1.3, label=label)
    ax.set_xlabel("time [s]", labelpad=1)
    ax.set_ylabel("height error [mm]", labelpad=2)
    ax.set_xlim(0, 60), ax.set_ylim(0, None)
    ax.grid(axis="y", color=GRID, lw=0.5), ax.set_axisbelow(True)
    ax.spines[["top", "right", "left"]].set_visible(False)
    ax.tick_params(length=0)
    ax.legend(frameon=False, fontsize=6, handlelength=1.2, borderpad=0)
    fig.savefig(a.out)
    fig.savefig(op.splitext(a.out)[0] + ".png", dpi=220)


if __name__ == "__main__":
    main()
