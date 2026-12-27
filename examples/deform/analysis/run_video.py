#!/usr/bin/env python3
"""T-081: video of several runs side by side, rendered from their LCM logs with
the ray marcher of teaser_figure.py (no display, no simulator).  One row per
method; last row: the targets, from the same camera.  A wall of the simulation
(run_info.txt) is drawn; T comes from the run's curve.npz (paper_figures.py).

Usage (from ~/dairlib):
  python3 examples/deform/analysis/run_video.py out.mp4 \\
      <run_dir>:box_flat75_x3:Slab <run_dir>:groove_d20_x3:Groove \\
      --speed 2 --fps 15 --end 60 --width 480 --jobs 6
  More rows: --row "Greedy press" <run_dir>:<mesh>:<label> ...
  supplement_video.py makes the whole supplementary video with this.
"""
import argparse
import multiprocessing as mp
import os
import os.path as op
import re
import subprocess
import sys

os.environ.setdefault("OMP_NUM_THREADS", "1")
import cv2  # noqa: E402
import numpy as np  # noqa: E402

sys.path.insert(0, op.dirname(op.abspath(__file__)))
from teaser_figure import TABLE, Dough, fill, load_mesh, read, render  # noqa: E402

INK, BLUE, ORANGE = (30, 31, 31), (214, 120, 42), (15, 64, 209)  # BGR


def view_of(P0, V, W, H, zoom):
    look = np.array([*((V.min(0) + V.max(0))[:2] / 2 + P0.mean(0)[:2]) / 2, TABLE + 0.030])
    az, el = np.radians([-60, 48])
    cam = look + 0.55 * np.array([np.cos(el) * np.cos(az), np.cos(el) * np.sin(az), np.sin(el)])
    return cam, look, np.array([0, 0, 1.0]), zoom * W, W, H, TABLE + 0.25


def panel(job):
    """One image: dough, tool, target outline, and the reduced model if asked."""
    P, c, nodes, joints, V, view = job
    img, project = render(Dough(P), c, *view)
    img = np.ascontiguousarray((255 * img[..., ::-1]).astype(np.uint8))

    def px(p):
        return [tuple(int(round(16 * x)) for x in q) for q in project(p)]
    lo, hi = V.min(0), V.max(0)
    box = px(np.array([[lo[0], lo[1], TABLE], [hi[0], lo[1], TABLE],
                       [hi[0], hi[1], TABLE], [lo[0], hi[1], TABLE]]))
    for a, b in zip(box, box[1:] + box[:1]):
        cv2.line(img, a, b, BLUE, 1, cv2.LINE_AA, 4)
    if nodes is not None:
        q = px(nodes)
        for i, j in joints:
            if max(i, j) == 8:
                cv2.line(img, q[i], q[j], ORANGE, 1, cv2.LINE_AA, 4)
        for k, p in enumerate(q):
            cv2.circle(img, p, 16 * (4 if k == 8 else 3), ORANGE if k == 8 else INK, -1,
                       cv2.LINE_AA, 4)
    return img


def write(img, text, org, scale=0.6, color=INK):
    cv2.putText(img, text, org, cv2.FONT_HERSHEY_SIMPLEX, scale, color, 1, cv2.LINE_AA)


def wall_of(run):
    m = re.search(r"^sim_param: walls: \[\[(.*?)\]\]", open(op.join(run, "run_info.txt")).read(), re.M)
    if not m:
        return None
    b = [float(x) for x in m.group(1).split(",")]
    return (b[0], b[1], b[3], b[4], b[5])


def error_of(run, t):
    f = op.join(run, "curve.npz")
    if not op.exists(f):
        return None
    c = np.load(f)
    return float(np.interp(t, c["t"], c["T"])) if t >= c["t"][0] else None


def main():
    p = argparse.ArgumentParser(description=__doc__,
                                formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("out")
    p.add_argument("runs", nargs="*", help="<run_dir>:<target mesh>:<label>")
    p.add_argument("--row", nargs="+", action="append", default=[],
                   metavar=("NAME", "RUN"), help="a further row, with its name")
    p.add_argument("--speed", type=float, default=2)
    p.add_argument("--fps", type=int, default=15)
    p.add_argument("--start", type=float, default=0)
    p.add_argument("--end", type=float, default=60)
    p.add_argument("--width", type=int, default=480)
    p.add_argument("--zoom", type=float, default=2.3)
    p.add_argument("--nodes", action="store_true", help="draw the reduced model")
    p.add_argument("--no-target", action="store_true", help="no row of targets")
    p.add_argument("--jobs", type=int, default=6)
    p.add_argument("--still", type=float, help="write one image at this time")
    a = p.parse_args()
    W, H, bar = a.width, int(0.8 * a.width) // 2 * 2, 40
    times = np.arange(a.start, a.end + 1e-6, a.speed / a.fps)
    if a.still is not None:
        times = np.array([a.still])
    rows = ([["", *a.runs]] if a.runs else []) + a.row
    n = max(len(r) - 1 for r in rows)
    jobs, info, targets, views = [], [], [None] * n, [None] * n
    for name, *runs in rows:
        for k, r in enumerate(runs):
            d, mesh, label = r.split(":")
            frames = read(d, times)
            V, F = load_mesh(op.join(op.dirname(op.abspath(__file__)), "../targets", mesh + ".obj"))
            if views[k] is None:  # one camera per column
                first = read(d, [0])[0][1] if a.start or a.still else frames[0][1]
                views[k] = view_of(first, V, W, H, a.zoom)
                targets[k] = (fill(V, F), np.array([0, 0, 10.0]), None, [], V,
                              (*views[k], wall_of(d)))
            view = (*views[k], wall_of(d))
            jobs.append([(P, c, q if a.nodes else None, j, V, view) for _, P, c, q, j in frames])
            info.append((name, label, d))
        jobs += [None] * (n - len(runs))
        info += [None] * (n - len(runs))
    n_rows = len(rows) + (not a.no_target)
    size = (n_rows * (H + bar), n * W, 3)
    blank = np.full((H, W, 3), 255, np.uint8)
    ff = None if a.still is not None else subprocess.Popen(
        ["ffmpeg", "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt",
         "bgr24", "-s", f"{size[1]}x{size[0]}", "-r", str(a.fps), "-i", "-",
         "-c:v", "libx264", "-crf", "20", "-pix_fmt", "yuv420p", a.out],
        stdin=subprocess.PIPE)
    with mp.Pool(a.jobs) as pool:
        low = pool.map(panel, targets)
        work = pool.imap(panel, [f for row in zip(*[j for j in jobs if j]) for f in row],
                         chunksize=1)
        for t in times:
            page = np.full(size, 255, np.uint8)
            for m, job in enumerate(jobs):
                y, x = m // n * (H + bar), m % n * W
                page[y + bar:y + bar + H, x:x + W] = next(work) if job else blank
                if not job:
                    continue
                name, label, d = info[m]
                write(page, f"{label}   {name}" if name and label else name or label,
                      (x + 12, y + 27), 0.55)
                T = error_of(d, t)
                if T is not None:
                    write(page, f"T = {T:.1f} mm", (x + W - 125, y + bar + H - 12), 0.5)
            if not a.no_target:
                for k in range(n):
                    y = len(rows) * (H + bar)
                    page[y + bar:, k * W:(k + 1) * W] = low[k]
                    write(page, "Target", (k * W + 12, y + 27), 0.55)
            write(page, f"{t:4.1f} s   ({a.speed:g}x)", (n * W - 135, 27), 0.5)
            if ff:
                ff.stdin.write(page.tobytes())
            else:
                cv2.imwrite(a.out, page)
    if ff:
        ff.stdin.close()
        sys.exit(ff.wait())


if __name__ == "__main__":
    main()
