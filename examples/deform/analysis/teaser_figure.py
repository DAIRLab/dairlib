#!/usr/bin/env python3
"""T-070: rendered snapshots of one run (the paper's first figure), from its
LCM log: the MPM dough as a smooth surface, the end effector, the target's
outline and the reduced model's nodes (the ninth node and its joints
highlighted).  Needs no display and no simulator: a small signed-distance ray
marcher in numpy.

The dough surface is the Zhu-Bridson surface of the particles (distance to the
locally averaged particle centre, minus a radius); nodes and joints are drawn
on top of the image, so they are visible inside the dough.

Usage (from ~/dairlib):
  python3 examples/deform/analysis/teaser_figure.py <run_dir> <out.pdf> \
      --times 1.6 2.2 5.7 57.5 --mesh bowl_d20_xy25 --width 800 --zoom 2.55 \
      --bare-result --labels "start, 1.6 s|push, 2.2 s|press, 5.7 s|result, 57.5 s"
"""
import argparse
import concurrent.futures
import glob
import os.path as op
import re
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
from scipy.ndimage import gaussian_filter, map_coordinates  # noqa: E402
from scipy.spatial import cKDTree  # noqa: E402

sys.path.insert(0, op.dirname(op.abspath(__file__)))
import analyze_run  # noqa: F401,E402  (lcmtypes path)
import lcm  # noqa: E402
from dairlib import (lcmt_elastoplastic_network, lcmt_material_points,  # noqa: E402
                     lcmt_osc_output)
from press_test import load_mesh, top_height  # noqa: E402

R_EE, R_PEG, TABLE = 0.0195, 0.0127, 0.10  # end_effector_full.urdf
DOUGH, STEEL, BOARD, WALL = [np.array(c) for c in (
    (0.93, 0.78, 0.55), (0.50, 0.53, 0.58), (0.93, 0.93, 0.92), (0.66, 0.70, 0.76))]
BLUE, ORANGE, INK = "#2a78d6", "#d1400f", "#1f1f1e"


def roller_of(run):
    """Half of the roller's axis as a vector (None for a spherical tool)."""
    f = op.join(run, "run_info.txt")
    m = op.exists(f) and re.search(r"^sim_param: tool_roller: (\S+) (\S+) (\S+)",
                                   open(f).read(), re.M)
    if not m:
        return None
    r, length, yaw = map(float, m.groups())
    assert r == R_EE, "the renderer knows one tool radius"
    return length / 2 * np.array([np.cos(yaw), np.sin(yaw), 0])


def read(run, times):
    """Per time: particles, end-effector position (both ends of the axis if the
    tool is a roller), latest reduced model."""
    half = roller_of(run)
    log = lcm.EventLog(glob.glob(op.join(run, "simlog-*"))[0], "r")
    mpm, ee, net = [], [], []
    for e in log:
        if e.channel == "MPM_POINT_POSITIONS":
            mpm.append(lcmt_material_points.decode(e.data))
        elif e.channel == "OSC_DEBUG_FRANKA":
            ee.append(lcmt_osc_output.decode(e.data))
        elif e.channel == "ELASTOPLASTIC_REDUCED_MODEL":
            net.append(lcmt_elastoplastic_network.decode(e.data))

    def last(msgs, t):
        before = [m for m in msgs if m.utime * 1e-6 <= t + 1e-3]
        return before[-1] if before else msgs[0]
    out = []
    for t in times:
        n = last(net, t) if net else None  # none in the scripted baselines
        d = last(ee, t)
        c = np.array(d.tracking_data[0].y)
        if half is not None:  # T-091: the roller may turn
            q = d.tracking_data[d.tracking_data_names.index(
                "end_effector_orientation_target")].y
            v = 2 * np.cross(q[1:], half)
            axis = half + q[0] * v + np.cross(q[1:], v)
            c = np.stack([c - axis, c + axis])
        out.append((t, np.array(last(mpm, t).points, float), c,
                    np.array(n.points, float) if n else None,
                    list(n.connections) if n else []))
    return out


def fill(V, F, h=0.007):
    """Points filling a height-field target, spaced like the particles, so
    that the target is drawn with the same smoothing as the dough."""
    lo, hi = V.min(0), V.max(0)
    axes = [np.linspace(a + h / 2, b - h / 2, int(round((b - a) / h)))
            for a, b in zip(lo[:2], hi[:2])]
    out = []
    for x in axes[0]:
        for y in axes[1]:
            top = top_height(V, F, np.array([x, y]))
            m = max(2, int(round((top - lo[2]) / h)))
            out += [(x, y, z) for z in
                    np.linspace(lo[2] + h / 2, top - h / 2, m)]
    return np.array(out)


class Dough:
    def __init__(self, P, h=0.002, radius=0.0055, margin=0.02):
        self.lo, self.h = P.min(0) - margin, h
        n = np.ceil((P.max(0) + margin - self.lo) / h).astype(int) + 1
        self.hi = self.lo + h * (n - 1)
        X = self.lo + h * np.stack(np.meshgrid(*map(np.arange, n),
                                               indexing="ij"), -1)
        d, k = cKDTree(P).query(X.reshape(-1, 3), k=24)
        w = np.maximum(1 - (d / 0.018) ** 2, 1e-6) ** 3
        c = (w[..., None] * P[k]).sum(1) / w.sum(1)[:, None]
        phi = np.linalg.norm(X.reshape(-1, 3) - c, axis=1) - radius
        # Far away the average overestimates the distance; a march needs a
        # lower bound.
        phi = np.minimum(phi, np.maximum(d[:, 0] - radius, 0.0065))
        self.phi = gaussian_filter(phi.reshape(n), 1.0)

    def __call__(self, x):
        q = np.clip(x, self.lo, self.hi)
        inside = map_coordinates(self.phi, ((q - self.lo) / self.h).T, order=1,
                                 mode="nearest")
        gap = np.linalg.norm(x - q, axis=1)
        # Outside the grid: a bound, since the surface lies within the box.
        return np.where(gap > 0, np.hypot(gap, np.maximum(inside, 0)), inside)


def tool(x, c):
    """Distance to the peg with a ball at c, or a roller between c[0] and c[1]."""
    c = np.atleast_2d(c)
    axis = c[-1] - c[0]
    s = np.clip((x - c[0]) @ axis / max(axis @ axis, 1e-12), 0, 1)
    ball = np.linalg.norm(x - c[0] - s[:, None] * axis, axis=1) - R_EE
    d = x - c.mean(0)
    peg = np.maximum(np.linalg.norm(d[:, :2], axis=1) - R_PEG, -d[:, 2])
    return np.minimum(ball, peg)


def render(dough, c, cam, look, up, f, W, H, top, wall=None):
    """RGB image (None without a dough) and the projection of points to
    pixels; the peg is cut off at the height `top`.  `wall`: x_min, y_min,
    x_max, y_max, z_max of a box on the board."""
    fwd = (look - cam) / np.linalg.norm(look - cam)
    right = np.cross(fwd, up)
    right /= np.linalg.norm(right)
    u = np.cross(right, fwd)

    def project(p):
        d = np.atleast_2d(p) - cam
        z = d @ fwd
        return np.stack([W / 2 + f * (d @ right) / z,
                         H / 2 - f * (d @ u) / z], -1)
    if dough is None:
        return None, project
    i, j = np.meshgrid(np.arange(W), np.arange(H))
    D = (fwd + ((i - W / 2) / f)[..., None] * right
         - ((j - H / 2) / f)[..., None] * u).reshape(-1, 3)
    D /= np.linalg.norm(D, axis=1)[:, None]

    def scene(x):
        d = [0.7 * dough(x), np.maximum(tool(x, c), x[:, 2] - top), x[:, 2] - TABLE]
        if wall is not None:
            lo, hi = np.array([*wall[:2], TABLE - 0.01]), np.array(wall[2:])
            q = np.abs(x - (lo + hi) / 2) - (hi - lo) / 2
            d.append(np.linalg.norm(np.maximum(q, 0), axis=1) + np.minimum(q.max(1), 0))
        return np.stack(d)

    def march(o, d, t, tmax, steps):
        live, near = np.arange(len(o)), np.full(len(o), np.inf)
        for _ in range(steps):
            s = scene(o[live] + t[live, None] * d[live]).min(0)
            near[live] = np.minimum(near[live], 10 * s / np.maximum(t[live], 1e-3))
            t[live] += s
            live = live[(s > 1e-4) & (t[live] < tmax)]
            if not len(live):
                break
        return t, near

    o = np.repeat(cam[None], len(D), 0)
    t, _ = march(o, D, np.full(len(D), 0.05), 3.0, 160)
    hit = t < 3.0
    x = o[hit] + t[hit, None] * D[hit]
    which = scene(x).argmin(0)
    e = 0.0012
    n = np.stack([scene(x + e * a) - scene(x - e * a) for a in np.eye(3)], -1)
    n = n[which, np.arange(len(x))]
    n /= np.linalg.norm(n, axis=1)[:, None] + 1e-12
    light = np.array([0.35, -0.45, 0.82])
    light /= np.linalg.norm(light)
    s0 = x + 0.0025 * n
    _, near = march(s0, np.repeat(light[None], len(x), 0),
                    np.full(len(x), 0.002), 0.2, 40)
    shadow = np.clip(near, 0, 1)
    ao = np.ones(len(x))
    for r in (0.004, 0.009, 0.016):
        ao -= 0.28 * np.clip(1 - scene(x + r * n).min(0) / r, 0, 1)
    base = np.stack([DOUGH, STEEL, BOARD, WALL])[which]
    diffuse = np.clip(n @ light, 0, 1) * shadow
    color = base * (0.42 * ao + 0.68 * diffuse)[:, None]
    half = light - D[hit]
    half /= np.linalg.norm(half, axis=1)[:, None]
    spec = np.clip((n * half).sum(1), 0, 1) ** 40 * shadow
    color += (0.35 * (which == 1) * spec)[:, None]
    # The board fades to white away from the dough.
    far = np.linalg.norm(x[:, :2] - look[:2], axis=1)
    fade = np.where(which == 2, np.clip((far - 0.06) / 0.08, 0, 1), 0)[:, None]
    img = np.ones((W * H, 3))
    img[hit] = np.clip(color, 0, 1) * (1 - fade) + fade
    return img.reshape(H, W, 3), project


def panel(args):
    P, c, view = args
    img, _ = render(Dough(P), c, *view)
    return img


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("run")
    ap.add_argument("out")
    ap.add_argument("--times", type=float, nargs="+", required=True)
    ap.add_argument("--mesh", required=True)
    ap.add_argument("--labels", default="")
    ap.add_argument("--width", type=int, default=560, help="[px] per panel")
    ap.add_argument("--azimuth", type=float, default=-60)
    ap.add_argument("--elevation", type=float, default=48)
    ap.add_argument("--bare-result", action="store_true",
                    help="no nodes, joints and tool at the last time")
    ap.add_argument("--zoom", type=float, default=2.45)
    a = ap.parse_args()
    frames = read(a.run, a.times)
    V, F = load_mesh(op.join(op.dirname(op.abspath(__file__)), "../targets",
                             a.mesh + ".obj"))
    lo, hi = V.min(0), V.max(0)
    W, H = a.width, int(0.86 * a.width)
    look = np.array([*((lo + hi)[:2] / 2 + frames[0][1].mean(0)[:2]) / 2,
                     TABLE + 0.030])
    az, el = np.radians([a.azimuth, a.elevation])
    cam = look + 0.55 * np.array([np.cos(el) * np.cos(az),
                                  np.cos(el) * np.sin(az), np.sin(el)])
    plt.rcParams.update({"font.family": "serif", "font.size": 8,
                         "mathtext.fontset": "cm"})
    if a.bare_result:
        t, P, *_ = frames[-1]
        frames[-1] = (t, P, np.array([0, 0, 10.0]), None, [])
    frames.append((None, fill(V, F), np.array([0, 0, 10.0]), None, []))
    n = len(frames)
    fig, axes = plt.subplots(1, n, figsize=(7.1, 7.1 / n * 0.86 + 0.2),
                             squeeze=False)
    labels = a.labels.split("|") if a.labels else [""] * n
    labels = labels[:n - 1] + ["target"]
    box = np.array([[lo[0], lo[1]], [hi[0], lo[1]], [hi[0], hi[1]],
                    [lo[0], hi[1]], [lo[0], lo[1]]])
    view = (cam, look, np.array([0, 0, 1.0]), a.zoom * W, W, H, TABLE + 0.085)
    _, project = render(None, None, *view)
    with concurrent.futures.ProcessPoolExecutor(3) as pool:
        images = pool.map(panel, [(f[1], f[2], view) for f in frames])
    for ax, img, (t, P, c, nodes, joints), label in zip(
            axes[0], images, frames, labels):
        ax.imshow(img, interpolation="lanczos")
        q = project(np.c_[box, np.full(5, TABLE)])
        ax.plot(*q.T, "--", color=BLUE, lw=0.9)
        if nodes is None:
            nodes = np.empty((0, 3))
        q = project(nodes)
        for i, j in joints:
            ninth = max(i, j) == 8
            ax.plot(*q[[i, j]].T, color=ORANGE if ninth else INK,
                    lw=0.9 if ninth else 0.4, alpha=0.95 if ninth else 0.35,
                    zorder=3 if ninth else 2)
        ax.plot(*q[:8].T, "o", color=INK, ms=2.6, mec="white", mew=0.4, zorder=4)
        if len(q) > 8:
            ax.plot(*q[8:].T, "o", color=ORANGE, ms=4.2, mec="white", mew=0.5, zorder=5)
        ax.set_xlim(0, W)
        ax.set_ylim(H, 0)
        ax.axis("off")
        ax.set_title(label or f"{t:g} s", pad=2, fontsize=8)
    fig.subplots_adjust(0.002, 0.0, 0.998, 0.92, wspace=0.02)
    fig.savefig(a.out, dpi=300)
    fig.savefig(op.splitext(a.out)[0] + ".png", dpi=200)


if __name__ == "__main__":
    main()
