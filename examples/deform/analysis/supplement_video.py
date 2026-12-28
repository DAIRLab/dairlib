#!/usr/bin/env python3
"""T-081: the supplementary video, from the logs of the final runs.  Each part
is one call of run_video.py; title cards go in between.

For the moved targets and the wall the run with the median final T is shown,
chosen as in Fig. "shapes" of the paper (paper_figures.py), so no run is picked
by eye.

Usage (from ~/dairlib):
  python3 examples/deform/analysis/supplement_video.py <out_dir> [--jobs 14] [--still 20]
"""
import argparse
import os
import os.path as op
import subprocess
import sys

import cv2
import numpy as np

HERE = op.dirname(op.abspath(__file__))
sys.path.insert(0, HERE)
import run_dirs  # noqa: E402
from paper_figures import SETS, TARGETS, WALL, collect  # noqa: E402

SIZE = (1440, 1312)  # w, h of the video


def card(path, lines):
    img = np.full((SIZE[1], SIZE[0], 3), 255, np.uint8)
    y = SIZE[1] // 2 - 45 * len(lines) // 2
    for k, text in enumerate(lines):
        scale, thick = (1.3, 2) if k == 0 else (0.75, 1)
        (w, _), _ = cv2.getTextSize(text, cv2.FONT_HERSHEY_SIMPLEX, scale, thick)
        cv2.putText(img, text, ((SIZE[0] - w) // 2, y), cv2.FONT_HERSHEY_SIMPLEX,
                    scale, (30, 31, 31), thick, cv2.LINE_AA)
        y += 70 if k == 0 else 42
    cv2.imwrite(path, img)


def median(runs):
    r = sorted(runs, key=lambda r: r[0]["Tf"])
    return r[(len(r) - 1) // 2]


def main():
    p = argparse.ArgumentParser(description=__doc__,
                                formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("out")
    p.add_argument("--logs", default=run_dirs.LOGS)
    p.add_argument("--jobs", type=int, default=14, help="processes, over all parts")
    p.add_argument("--still", type=float, help="only one image per part, at this time")
    a = p.parse_args()
    os.makedirs(a.out, exist_ok=True)

    sets = SETS["starts_sc3"]
    found = collect(a.logs, {e for v in sets.values() for e in v} | {"E-340", "E-305"}, a.jobs)
    rows = []
    for method, exps in sets.items():
        row = []
        for mesh, label in TARGETS:
            rs = [r for r in found if r[0]["target"] == mesh and
                  r[0]["note"].split(":")[0] in exps]
            assert len(rs) == 10, (method, mesh, len(rs))
            row.append(f"{median(rs)[0]['run']}:{mesh}:{label}")
        rows.append((method, row))
    walls = [f"{median([r for r in found if r[0]['note'].startswith(note)])[0]['run']}"
             f":bar_x10_wall:{name}" for name, note in
             [(m.replace("\n", " "), n) for m, n in WALL["wall_sc3"] if m != "Wall not\nin model"]]

    parts = [
        (["Shaping from random starts",
          "Four targets beside the dough, one set of parameters.",
          "For each method: the run with the median final error of ten random starts,",
          "so the starts differ between the rows.",
          "T: distance to the target shape; 4.5 mm is the best that can be measured."],
         [x for m, r in rows for x in ["--row", m, *r]] + ["--width", "360"]),
        (["The reduced model during a run",
          "Eight nodes give the extent of the dough.",
          "The ninth node (orange) follows the point closest to the tool and dents plastically."],
         [rows[0][1][3], rows[0][1][1], "--nodes", "--width", "720"]),
        (["A wall as a second contact",
          "The wall is one more contact in the same complementarity system.",
          "The run with the median final error of five; the scripted squeeze ran once."],
         [*walls, "--width", "480"]),
    ]
    clips, running = [], []
    share = [7, 4, 3]  # work of the parts, which are rendered at the same time
    for k, (lines, args) in enumerate(parts):
        out = op.join(a.out, f"part{k}." + ("png" if a.still is not None else "mp4"))
        cmd = [sys.executable, op.join(HERE, "run_video.py"), out, *args,
               "--jobs", str(max(1, a.jobs * share[k] // sum(share)))]
        if a.still is not None:
            cmd += ["--still", str(a.still)]
        print(" ".join(cmd), flush=True)
        running.append(subprocess.Popen(cmd))
        c = op.join(a.out, f"card{k}")
        card(c + ".png", lines)
        subprocess.run(["ffmpeg", "-y", "-loglevel", "error", "-loop", "1", "-t", "4", "-r", "15",
                        "-i", c + ".png", "-c:v", "libx264", "-pix_fmt", "yuv420p", c + ".mp4"],
                       check=True)
        clips += [c + ".mp4", out]
    if any([r.wait() for r in running]):  # wait for all of them
        sys.exit("a part failed")
    if a.still is not None:
        return
    fit = (f"scale={SIZE[0]}:{SIZE[1]}:force_original_aspect_ratio=decrease,"
           f"pad={SIZE[0]}:{SIZE[1]}:(ow-iw)/2:(oh-ih)/2:white,setsar=1")
    graph = ";".join(f"[{i}:v]{fit}[v{i}]" for i in range(len(clips)))
    graph += ";" + "".join(f"[v{i}]" for i in range(len(clips))) + f"concat=n={len(clips)}:v=1[v]"
    subprocess.run(["ffmpeg", "-y", "-loglevel", "error", *[x for c in clips for x in ("-i", c)],
                    "-filter_complex", graph, "-map", "[v]", "-c:v", "libx264", "-crf", "21",
                    "-pix_fmt", "yuv420p", op.join(a.out, "supplement.mp4")], check=True)


if __name__ == "__main__":
    main()
