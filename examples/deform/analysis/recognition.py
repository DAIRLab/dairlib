#!/usr/bin/env python3
"""T-095: can the final shape of a run be recognized?

Five shapes are placed at the final dough: the four targets (slab, groove,
cross, bowl) and "block", a flat block with the footprint and the volume of the
carved targets, i.e. a dough of the right size that nobody carved.  (Without
it, any such block is named "bowl".)  Each is centred on the dough's footprint,
then shifted in x and y (no turn, no scaling) to its lowest error.  A run is
RECOGNIZED by an error if its own target has the lowest one.  Chance: one in
five.  Two errors:
  T   two-sided surface error of shape_distance.py [RMS mm]
  H   height error as in height_error.py, but over the same 95 x 95 mm window
      for every shape, with the table outside its footprint [RMS mm]; over its
      own footprint only, the smallest shape would win too often
At the target's true place (no shift):
  IoU  volume overlap; the dough is the union of balls around the particles,
       with the radius that gives the settled dough its true volume
  CD   symmetric Chamfer distance of shape_metrics.py [mm]
  C    carving contrast of height_error.py (0 flat, 1 as deep as the target)
A final shape is CLEAN (the yardstick of T-096 and T-097, fixed on Dec 29, 2026,
before any of their runs) if H recognizes it, T <= 6 mm, and, for a carved
target, C >= 2/3.
"ideal" rows give the same numbers for particles that fill a target: what the
measures say about a perfect shape at this resolution, and about a perfect flat
slab where a carved target was wanted.

Usage: recognition.py E-336 [E-337 ...] [--jobs 6] [--csv out.csv] [--cache dir]
"""
import argparse
import csv
import functools
import hashlib
import json
import multiprocessing as mp
import os
import os.path as op
import sys

os.environ.setdefault("OPENBLAS_NUM_THREADS", "1")
os.environ.setdefault("OMP_NUM_THREADS", "1")
import numpy as np  # noqa: E402
from scipy.interpolate import RegularGridInterpolator  # noqa: E402
from scipy.spatial import cKDTree  # noqa: E402

sys.path.insert(0, op.dirname(op.abspath(__file__)))
import analyze_run  # noqa: E402
import run_dirs  # noqa: E402
from run_dirs import of  # noqa: E402
import shape_distance as sd  # noqa: E402
import shape_metrics as sm  # noqa: E402
from height_error import BIAS, HeightTarget  # noqa: E402

TARGETS = op.join(op.dirname(op.abspath(__file__)), "../targets")
SHAPES = {"slab": "box_flat75_x3", "groove": "groove_d20_x3",
          "cross": "cross_d20_y3", "bowl": "bowl_d20_xy25", "block": "block"}
CARVED = ("groove", "cross", "bowl")
SHIFT = 0.012  # largest shift from centred footprints [m]
VOXEL = 0.002
WINDOW = 0.0475  # half the side of the window for H [m]
TABLE = 0.1  # height of the table [m]; the lowest particles lie on it
GRIDS = "/home/bibit/logs/recognition_cache/grids"


def shape_of(target):
    for s in ("slab", *CARVED):
        if target.startswith("box_flat75" if s == "slab" else s):
            return s
    return None


def load(name):
    """Triangles of a target mesh, or of the flat block."""
    if not name.startswith("block"):
        return sd.load_obj(op.join(TARGETS, name + ".obj"))
    fine = name[len("block"):]
    volume = np.mean([mesh_volume(SHAPES[s] + fine) for s in CARVED])
    g = load(SHAPES["groove"] + fine).reshape(-1, 3)
    side = (g.max(0) - g.min(0))[:2]
    return sd.box_triangles(np.r_[0, 0, TABLE], np.r_[side, TABLE + volume / np.prod(side)])


class Placed:
    """A target in its own frame: footprint centred at 0, table at z = 0."""

    def __init__(self, name):
        tris = load(name)
        lo, hi = tris.reshape(-1, 3).min(0), tris.reshape(-1, 3).max(0)
        self.origin = np.r_[(lo[:2] + hi[:2]) / 2, lo[2]]
        self.mesh = sd.MeshTarget(tris - self.origin)
        self.height = HeightTarget(self.mesh, bias=BIAS)
        ax = np.arange(-WINDOW + 0.00125, WINDOW, 0.0025)
        self.window = np.stack(np.meshgrid(ax, ax, indexing="ij"), -1).reshape(-1, 2)
        self.wanted = self.probed(np.c_[self.height.xy, self.height.h_raw])
        lo, hi = self.mesh.lo - 0.03, self.mesh.hi + 0.03
        self.axes = [np.arange(a, b, VOXEL) for a, b in zip(lo, hi)]
        g = np.stack(np.meshgrid(*self.axes, indexing="ij"), -1)
        p = g.reshape(-1, 3)
        # The grids take 20 s per target, so they are kept; moved copies of a
        # target share one file.
        key = hashlib.md5(np.round(self.mesh.tris, 6).tobytes()).hexdigest()[:12]
        f = op.join(GRIDS, key + ".npz")
        if not op.exists(f):
            os.makedirs(GRIDS, exist_ok=True)
            inside = sd.winding_number(p, self.mesh.tris) > 0.5
            depth = np.zeros(len(p))
            depth[~inside] = sd.point_triangle_distance(p[~inside], self.mesh.tris)
            tmp = f"{f[:-4]}.{os.getpid()}.npz"
            np.savez(tmp, inside=inside, depth=depth)
            os.replace(tmp, f)
        z = np.load(f)
        self.inside, depth = z["inside"], z["depth"]
        self.grid = p
        self.depth = RegularGridInterpolator(
            self.axes, depth.reshape(g.shape[:3]), bounds_error=False,
            fill_value=0.05)

    def T(self, P):
        d, _ = cKDTree(P).query(self.mesh.points)
        return 1e3 * np.sqrt(np.average(d ** 2, weights=self.mesh.weights)
                             + np.mean(self.depth(P) ** 2))

    def probed(self, P):
        """Highest point within the probe of each place in the window."""
        near = cKDTree(P[:, :2]).query_ball_point(self.window, self.height.probe)
        return np.array([P[i, 2].max() if i else 0.0 for i in near])

    def H(self, P):
        h = self.probed(P)
        # particles sit under the surface, less so if they are smaller
        h[h > 0] += BIAS * (495 / len(P)) ** (1 / 3)
        return 1e3 * np.sqrt(np.mean((h - self.wanted) ** 2))

    def best(self, P, err):
        """Lowest error over the shifts: 4 mm steps, then 2, then 1."""
        c = (P[:, :2].min(0) + P[:, :2].max(0)) / 2
        f = functools.lru_cache(None)(
            lambda i, j: err(P - [c[0] + i * 1e-3, c[1] + j * 1e-3, 0]))
        n = round(SHIFT * 1e3)
        cand = [(i, j) for i in range(-n, n + 1, 4) for j in range(-n, n + 1, 4)]
        at = min(cand, key=lambda s: f(*s))
        for h in (2, 1):
            at = min([(at[0] + a, at[1] + b) for a in (-h, 0, h) for b in (-h, 0, h)
                      if max(abs(at[0] + a), abs(at[1] + b)) <= n], key=lambda s: f(*s))
        return f(*at)


@functools.lru_cache(None)
def placed(name):
    return Placed(name)


def ball_radius(P, volume):
    """Radius of the balls around the particles whose union has `volume`."""
    lo, hi = P.min(0) - 0.012, P.max(0) + 0.012
    g = np.stack(np.meshgrid(*[np.arange(a, b, VOXEL) for a, b in zip(lo, hi)],
                             indexing="ij"), -1).reshape(-1, 3)
    g = g[g[:, 2] > TABLE]
    d = np.sort(cKDTree(P).query(g)[0])
    return d[min(int(volume / VOXEL ** 3), len(d) - 1)]


def measure(P, own, radius):
    """P in world coordinates, own: name of the run's target."""
    t = placed(own)
    Q = P - t.origin
    occ = cKDTree(Q).query(t.grid)[0] < radius
    occ &= t.grid[:, 2] > 0
    tin = t.inside & (t.grid[:, 2] > 0)
    pts = sm.target_points(t.mesh, len(Q), seed=1)
    cd = 0.5e3 * (cKDTree(pts).query(Q)[0].mean() + cKDTree(Q).query(pts)[0].mean())
    out = dict(T=t.T(Q), IoU=(occ & tin).sum() / (occ | tin).sum(), CD=cd)
    out["H"] = t.H(Q)
    _, out["C"], out["spill"] = t.height.score(Q)
    fine = "_fine" if own.endswith("_fine") else ""  # the fine dough has another volume
    for s, name in SHAPES.items():
        q = placed(name + fine)
        out["T_" + s] = q.best(P - [0, 0, t.origin[2]], q.T)
        out["H_" + s] = q.best(P - [0, 0, t.origin[2]], q.H)
    for e in "TH":
        out[e + "_says"] = min(SHAPES, key=lambda s: out[f"{e}_{s}"])
    return out


def last_frame(run, cache):
    f = op.join(cache, run.strip("/").replace("/", "_") + ".npz")
    if op.exists(f):
        z = np.load(f)
        return z["P0"], z["P"]
    log = analyze_run.find_log(run)
    P0 = sm_first(log)
    P = None
    for back in (20e6, 80e6, 1e12):  # the last particle message, from the end
        P = tail_frame(log, back)
        if P is not None:
            break
    np.savez(f, P0=P0, P=P)
    return P0, P


def decode(data):
    m = sm.lcmt_material_points.decode(data)
    return m.utime * 1e-6, np.array(m.points, float)


def sm_first(log):
    for e in sm.lcm.EventLog(log, "r"):
        if e.channel == "MPM_POINT_POSITIONS":
            t, P = decode(e.data)
            if t >= 0.5:
                return P


def tail_frame(path, back):
    log = sm.lcm.EventLog(path, "r")
    log.seek(int(max(0, op.getsize(path) - back)))
    last = None
    while True:
        e = log.read_next_event()
        if e is None:
            break
        if e.channel == "MPM_POINT_POSITIONS":
            last = e.data
    return None if last is None else decode(last)[1]


def job(a):
    s, cache = a
    P0, P = last_frame(s["run"], cache)
    volume = VOLUME
    r = measure(P, s["target"], ball_radius(P0, volume))
    return dict(run=s["run"], exp=s["exp"], note=s["note"], config=s["config"], seed=s["seed"],
                own=shape_of(s["target"]), Tf=s["Tf"], **r, clean=clean(dict(r, own=shape_of(s["target"]))))


def mesh_volume(name):
    t = load(name)
    return abs(np.einsum("ij,ij->i", t[:, 0], np.cross(t[:, 1], t[:, 2])).sum()) / 6


VOLUME = mesh_volume("box_settled")


def clean(r):
    return r["H_says"] == r["own"] and r["T"] <= 6.0 and not r["C"] < 2 / 3


def table(rows, title):
    print(f"\n{title}")
    print(f"{'target':>7} {'n':>3} {'T':>6} {'H':>6} {'C':>5} {'IoU':>5} {'CD':>5}"
          f" | recognized by T, by H, both | clean | named by T / by H (slab groove cross bowl block)")
    for own in [*SHAPES, None]:
        rs = [r for r in rows if own in (None, r["own"])]
        if not rs:
            continue
        m = {k: np.nanmean([r[k] for r in rs]) if k != "C" or any(np.isfinite(r[k]) for r in rs) else np.nan
             for k in ("T", "H", "C", "IoU", "CD")}
        ok = {e: [r[e + "_says"] == r["own"] for r in rs] for e in "TH"}
        both = sum(a and b for a, b in zip(ok["T"], ok["H"]))
        named = " / ".join(" ".join(str(sum(r[e + "_says"] == s for r in rs)) for s in SHAPES)
                           for e in "TH")
        print(f"{own or 'all':>7} {len(rs):3d} {m['T']:6.2f} {m['H']:6.2f} {m['C']:5.2f} "
              f"{m['IoU']:5.2f} {m['CD']:5.2f} | {sum(ok['T']):3d} {sum(ok['H']):3d} {both:3d}"
              f" | {sum(clean(r) for r in rs):3d}"
              f" | {named}")


def ideal(a):
    """Particles that fill the shape `fill`, at the place of the target `own`."""
    fill, own = a
    dst = placed(SHAPES[own])
    P = sm.target_points(placed(SHAPES[fill]).mesh, 495) + dst.origin
    return dict(own=own, fill=fill, **measure(P, SHAPES[own], ball_radius(P, mesh_volume(SHAPES[fill]))))


# rows of the paper's table: name, experiments
PAPER = [("Ours, nominal start", ["E-396:SC3 final"]),
         ("Fixed strokes, nominal start", ["E-396:S2 final"]),
         ("Ours, random starts", ["E-392:SC3 final"]),
         ("Fixed strokes, random starts", ["E-392:S2 final"]),
         ("Told push, random starts", ["E-246"]),
         ("Ours, centred targets", ["E-397"]),
         ("Ours, finer simulation", ["E-342"])]  # still with 12 start locations


def write_tex(path, rows):
    lines = ["% written by dairlib examples/deform/analysis/recognition.py"]
    for name, exps in PAPER:
        rs = [r for r in rows if of(r, exps)]
        cells = [f"${np.mean([r['IoU'] for r in rs]):.2f}$"]
        for own in ("slab", *CARVED):
            q = [r for r in rs if r["own"] == own]
            cells.append(f"${sum(r['T_says'] == own for r in q)}$, ${sum(r['H_says'] == own for r in q)}$, "
                         f"${sum(clean(r) for r in q)}$ / ${len(q)}$")
        lines.append(f"{name} & " + " & ".join(cells) + " \\\\")
    with open(path, "w") as f:
        f.write("\n".join(lines) + "\n")


def settled(run, cache):
    """The untouched dough of a run against its own box: the best that real
    particles of the simulator can score."""
    P = last_frame(run, cache)[0]
    t = placed("box_settled")
    c = (P[:, :2].min(0) + P[:, :2].max(0)) / 2
    Q = np.c_[P[:, :2] - c, P[:, 2] - TABLE]
    occ = (cKDTree(Q).query(t.grid)[0] < ball_radius(P, VOLUME)) & (t.grid[:, 2] > 0)
    tin = t.inside & (t.grid[:, 2] > 0)
    pts = sm.target_points(t.mesh, len(Q), seed=1)
    cd = 0.5e3 * (cKDTree(pts).query(Q)[0].mean() + cKDTree(Q).query(pts)[0].mean())
    print(f"\nsettled dough against its box: T {t.T(Q):.2f} H {t.H(Q):.2f} "
          f"IoU {(occ & tin).sum() / (occ | tin).sum():.2f} CD {cd:.2f}")


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("exps", nargs="*")
    ap.add_argument("--jobs", type=int, default=6)
    ap.add_argument("--csv")
    ap.add_argument("--tex", help="write the paper's table; needs all experiments of PAPER")
    ap.add_argument("--cache", default="/home/bibit/logs/recognition_cache")
    ap.add_argument("--max-seed", type=int, default=10 ** 9)
    a = ap.parse_args()
    os.makedirs(a.cache, exist_ok=True)
    runs = {}
    for f in run_dirs.files("score.json"):
        s = json.load(open(f))
        s["run"] = op.dirname(f)
        if s.get("exp") and of(s, a.exps) and s["t_end"] >= 59 and shape_of(s["target"]) \
                and op.exists(op.join(TARGETS, s["target"] + ".obj")):
            runs[s["note"]] = s  # a repeated run counts once, the last
    names = sorted({*SHAPES.values(), "box_settled", *(s["target"] for s in runs.values()),
                    *(n + "_fine" for n in SHAPES.values()
                      if any(s["target"].endswith("_fine") for s in runs.values()))})
    with mp.Pool(a.jobs) as pool:
        pool.map(Placed, names, chunksize=1)  # makes the missing grids
    for n in names:  # before the fork
        placed(n)
    with mp.Pool(a.jobs) as pool:
        ide = pool.map(ideal, [(s, s) for s in SHAPES] + [("block", s) for s in CARVED])
        rows = pool.map(job, [(s, a.cache) for s in runs.values()], chunksize=2)
    table([r for r in ide if r["fill"] == r["own"]], "ideal: each target filled with 495 particles")
    table([r for r in ide if r["fill"] != r["own"]], "not carved: the flat block in place of the target")
    if runs:
        settled(next(iter(runs.values()))["run"], a.cache)
    for e in a.exps:
        table([r for r in rows if of(r, [e])], e)
    if a.tex:
        write_tex(a.tex, rows)
    if a.csv:
        with open(a.csv, "w") as f:
            w = csv.DictWriter(f, rows[0].keys())
            w.writeheader()
            w.writerows(rows)


if __name__ == "__main__":
    main()
