#!/usr/bin/env python3
"""T-081: video of several runs side by side, rendered from their LCM logs with
the ray marcher of teaser_figure.py (no display, no simulator).  Upper row: the
runs; lower row: their targets, from the same camera.

Usage (from ~/dairlib):
  python3 examples/deform/analysis/run_video.py out.mp4 \\
      <run_dir>:box_flat75_x3:Slab <run_dir>:groove_d20_x3:Groove \\
      --speed 2 --fps 15 --end 60 --width 480 --jobs 6
"""
import argparse
import multiprocessing as mp
import os
import os.path as op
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


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("out")
    p.add_argument("runs", nargs="+", help="<run_dir>:<target mesh>:<label>")
    p.add_argument("--speed", type=float, default=2)
    p.add_argument("--fps", type=int, default=15)
    p.add_argument("--end", type=float, default=60)
    p.add_argument("--width", type=int, default=480)
    p.add_argument("--zoom", type=float, default=2.3)
    p.add_argument("--nodes", action="store_true", help="draw the reduced model")
    p.add_argument("--jobs", type=int, default=6)
    a = p.parse_args()
    W, H, bar = a.width, int(0.8 * a.width) // 2 * 2, 40
    times = np.arange(0, a.end + 1e-6, a.speed / a.fps)
    jobs, targets, labels = [], [], []
    for r in a.runs:
        d, mesh, label = r.split(":")
        frames = read(d, times)
        V, F = load_mesh(op.join(op.dirname(op.abspath(__file__)), "../targets", mesh + ".obj"))
        view = view_of(frames[0][1], V, W, H, a.zoom)
        jobs.append([(P, c, n if a.nodes else None, j, V, view) for _, P, c, n, j in frames])
        targets.append((fill(V, F), np.array([0, 0, 10.0]), None, [], V, view))
        labels.append(label)
    n = len(labels)
    ff = subprocess.Popen(["ffmpeg", "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt",
                           "bgr24", "-s", f"{n * W}x{2 * (H + bar)}", "-r", str(a.fps), "-i", "-",
                           "-c:v", "libx264", "-crf", "20", "-pix_fmt", "yuv420p", a.out],
                          stdin=subprocess.PIPE)
    with mp.Pool(a.jobs) as pool:
        low = np.hstack(pool.map(panel, targets))
        work = pool.imap(panel, [f for row in zip(*jobs) for f in row], chunksize=1)
        for t in times:
            top = np.hstack([next(work) for _ in range(n)])
            page = np.full((2 * (H + bar), n * W, 3), 255, np.uint8)
            page[bar:bar + H], page[2 * bar + H:] = top, low
            for k, label in enumerate(labels):
                write(page, label, (k * W + 12, 27))
                write(page, "Target", (k * W + 12, bar + H + 27))
            write(page, f"{t:4.1f} s   (video at {a.speed:g}x)", (n * W - 250, 27))
            ff.stdin.write(page.tobytes())
    ff.stdin.close()
    sys.exit(ff.wait())


if __name__ == "__main__":
    main()
