#!/usr/bin/env python3
"""T-096: what limits the final shape?  Shaping with a perfect model.

The MPM simulator itself chooses the strokes.  From the settled dough of a
logged run, each step draws candidate strokes, simulates all of them with
stroke_oracle (elastoplastic_drake), keeps the one with the lowest cost, and
goes on from its result, for as many strokes as a run of 60 s has visits (30).
stroke_oracle restarts the dough free of stress, so it sinks a little; every
result is therefore taken relative to holding still from the same start.
`replay` runs the chosen strokes once more, in one go and without restarts:
its final shape is the result that counts.

Variants (--variant):
  short   presses straight down, and pushes from the side of up to 40 mm:
          the strokes of S2, but with many locations and a perfect model.
          While the dough is off its place, up to 3 of 4 pushes aim at the target
  long    the same number of candidates, half of them strokes that travel up
          to 85 mm along the target's surface, e.g. through a whole groove
  beam    like short, but the 4 best sequences are kept (looks further ahead)
  tip15   like short, with a tip of 15 instead of 19.5 mm radius
Cost (--cost):
  T       the planner's: T^2 + squared centroid offset [mm^2]
  TH      the same plus H^2, the height error (recognition.py: T hardly sees
          whether a target is carved, H does)
No stroke goes deeper into the target than --over allows.

Usage: oracle_shaping.py plan   --out <dir> --target groove --variant short --cost T [--seed 0]
       oracle_shaping.py replay --out <dir>          (all finished plans)
       oracle_shaping.py table  --out <dir>
"""
import argparse
import glob
import os
import os.path as op
import sys
import time

import numpy as np
from scipy.interpolate import RegularGridInterpolator

sys.path.insert(0, op.dirname(op.abspath(__file__)))
import oracle_study as os_  # noqa: E402
import recognition as rec  # noqa: E402

KP, KD, MASS = 2000, 200, 10  # the robot model of the planner's rollouts
SPEED = 0.10                  # speed of a stroke [m/s]
GAP = 0.0022                  # a tool this far from a particle touches the dough
START = "/home/bibit/logs/2026/12_24_26/000018"  # any nominal run: same start
ENTRY = 0.015                 # push_max_target_entry of the planner [m]
TRAVEL = 0.8                  # time from one stroke to the next in a replay [s]


class Shaper:
    def __init__(self, target, radius):
        self.name = rec.SHAPES[target]
        self.t = rec.placed(self.name)
        self.o = self.t.origin
        self.R = radius
        # lowest height of the tool centre that does not enter the target
        h = self.t.height
        n = int(round(np.sqrt(len(h.xy))))
        ax = np.arange(-0.10, 0.1001, 0.0025)
        X = np.stack(np.meshgrid(ax, ax, indexing="ij"), -1).reshape(-1, 2)
        z = np.full(len(X), radius)
        for (x, y), top in zip(h.xy, h.h_raw):
            d2 = ((X - [x, y]) ** 2).sum(1)
            m = d2 < radius ** 2
            z[m] = np.maximum(z[m], top + np.sqrt(radius ** 2 - d2[m]))
        self.floor = RegularGridInterpolator((ax, ax), z.reshape(len(ax), -1),
                                             bounds_error=False, fill_value=radius)
        assert n * n == len(h.xy)

    def cost(self, P, kind):
        Q = P - self.o
        J = self.t.T(Q) ** 2 + 1e6 * (Q[:, :2].mean(0) ** 2).sum()
        return J + self.t.H(Q) ** 2 if kind == "TH" else J

    def touch(self, Q, x, y):
        """Height of the tool centre at which it first touches the dough."""
        r = self.R + GAP
        d2 = ((Q[:, :2] - [x, y]) ** 2).sum(1)
        m = d2 < r ** 2
        return (Q[m, 2] + np.sqrt(r ** 2 - d2[m])).max() if m.any() else None

    def spots(self, Q, rng):
        """A place over the dough or the target's footprint."""
        while True:
            if rng.random() < 0.5:
                p = Q[rng.integers(len(Q)), :2] + rng.uniform(-0.01, 0.01, 2)
            else:
                p = rng.uniform(self.t.mesh.lo[:2] - 0.005, self.t.mesh.hi[:2] + 0.005)
            z = self.touch(Q, *p)
            if z is not None and z - self.floor(p)[0] > 0.001:
                return p, z

    def press(self, Q, rng, over):
        p, z = self.spots(Q, rng)
        low = self.floor(p)[0]
        end = max(self.R, low - over * rng.random()) if rng.random() < 0.7 else rng.uniform(low, z)
        return np.array([[*p, z + 0.002], [*p, end]])

    def push(self, Q, rng, over):
        a = rng.uniform(0, 2 * np.pi)
        off = -Q[:, :2].mean(0)  # the target's footprint is centred on 0
        if rng.random() < min(0.75, np.linalg.norm(off) / 0.01):
            a = np.arctan2(off[1], off[0]) + rng.normal(0, 0.3)
        u = np.array([np.cos(a), np.sin(a)])
        side = np.array([-u[1], u[0]])
        w = (Q[:, :2] - Q[:, :2].mean(0)) @ side
        c = Q[:, :2].mean(0) + side * rng.uniform(0.7 * w.min(), 0.7 * w.max())
        z = self.R + rng.choice([0.001, 0.008, 0.016])
        # first contact along the line c + s u, coming from outside
        d = Q - np.r_[c, z]
        s = d[:, :2] @ u
        off = np.maximum((self.R + GAP) ** 2 - (d ** 2).sum(1) + s ** 2, -1)
        if not (off > 0).any():
            return None
        s0 = (s - np.sqrt(np.maximum(off, 0)))[off > 0].min()
        L = np.arange(0.002, 0.0401, 0.002)
        path = c + (s0 + L)[:, None] * u
        ok = z > self.floor(path) - over
        # as in the planner, a push may enter the target by ENTRY
        reach = L[-1] if ok.all() else min(L[-1], (L[np.argmin(ok) - 1] if ok[0] else 0) + ENTRY)
        if reach < 0.004:
            return None
        far = rng.uniform(0.004, reach)
        return np.array([[*(c + (s0 - 0.002) * u), z], [*(c + (s0 + far) * u), z]])

    def long(self, Q, rng, over):
        """Down at one place, then along the target's surface to another."""
        p, z = self.spots(Q, rng)
        a = rng.choice([0, 0.5, 1, 1.5]) * np.pi if rng.random() < 0.5 else rng.uniform(0, 2 * np.pi)
        d = rng.uniform(0.03, 0.085)
        q = p + np.linspace(0, d, 9)[:, None] * [np.cos(a), np.sin(a)]
        lift = -over * rng.random() if rng.random() < 0.6 else rng.uniform(0, 0.012)
        zz = np.maximum(self.R, self.floor(q) + lift)
        return np.vstack([[*p, max(z, zz[0]) + 0.002], np.c_[q, zz]])

    def candidates(self, Q, rng, n, variant, over):
        out = []
        while len(out) < n:
            r = rng.random()
            f = self.long if variant == "long" and r < 0.5 else \
                self.press if rng.random() < 0.5 else self.push
            c = f(Q, rng, over)
            if c is not None:
                out.append(c)
        return out


def rows_of(way, t0=0.0):
    """Knots t, x, v, f of a stroke in world coordinates: along the way at
    SPEED, 0.05 s still, then back out of the dough."""
    way = np.asarray(way)
    seg = np.linalg.norm(np.diff(way, axis=0), axis=1)
    t = np.r_[0, np.cumsum(np.maximum(seg / SPEED, 0.01))]
    end = way[-1].copy()
    flat = len(way) == 2 and abs(way[1, 2] - way[0, 2]) < 1e-6
    out = way[0] if flat else np.r_[end[:2], max(way[0, 2], end[2]) + 0.01]
    X = np.vstack([way, end, out])
    t = np.r_[t, t[-1] + 0.05, t[-1] + 0.05 + max(0.05, np.linalg.norm(out - end) / 0.4)]
    v = np.vstack([np.zeros(3), np.diff(X, axis=0) / np.diff(t)[:, None]])
    return np.column_stack([t + t0, X, v, np.zeros((len(X), 3))])


def plan(a):
    radius = 0.015 if a.variant == "tip15" else 0.0195
    S = Shaper(a.target, radius)
    name = f"{a.target}_{a.variant}_{a.cost}_s{a.seed}"
    f = op.join(a.out, name + ".npz")
    if op.exists(f):
        return print(f, "exists")
    rng = np.random.default_rng(a.seed)
    P0 = rec.last_frame(START, a.cache)[0]
    # The dough of a nominal run starts at the same place for every target.
    beam = [(S.cost(P0, a.cost), P0, [])]
    width = 4 if a.variant == "beam" else 1
    flags = f"--tip_radius={radius}"
    log = []
    for step in range(a.strokes):
        t0, jobs, info = time.time(), [], []
        for b, (J, P, ways) in enumerate(beam):
            ws = S.candidates(P - S.o, rng, a.n // len(beam), a.variant, a.over)
            jobs_b = [rows_of(w + S.o) for w in ws]
            for w, r in zip(ws, jobs_b):
                info.append((b, w))
                jobs.append([P, r])
        # Jobs that run side by side need one duration: short ones, long ones.
        T = np.array([r[-1, 0] + 0.05 for _, r in jobs])
        cls = np.where(T <= 0.6, 0.6, 1.2)
        res = [None] * len(jobs)
        for c in np.unique(cls):
            idx = np.nonzero(cls == c)[0]
            up = [[0, *(S.o + [0, 0, 0.12]), *np.zeros(6)]]
            js = [(P, c, MASS, KP, KD, np.array(up)) for _, P, _ in beam]
            js += [(jobs[i][0], c, MASS, KP, KD, jobs[i][1]) for i in idx]
            out = os_.simulate(js, a.out, f"tmp_{name}", flags)
            for i, (Ps, _) in zip(idx, out[len(beam):]):
                b = info[i][0]
                res[i] = beam[b][1] + (Ps - out[b][0])
        new = []
        for (b, w), P in zip(info, res):
            P = P.copy()
            P[:, 2] = np.maximum(P[:, 2], rec.TABLE)
            new.append((S.cost(P, a.cost), P, beam[b][2] + [w]))
        new += beam  # nothing helps: stay
        new.sort(key=lambda x: x[0])
        beam = new[:width]
        J, P, ways = beam[0]
        m = rec.measure(P, S.name, rec.ball_radius(P0, rec.VOLUME)) if step % 5 == 4 else {}
        log.append([J, S.t.T(P - S.o), S.t.H(P - S.o), S.t.height.score(P - S.o)[1], len(ways)])
        print(f"{name} {step + 1:2d}: J {J:7.1f} T {log[-1][1]:5.2f} H {log[-1][2]:5.2f} "
              f"C {log[-1][3]:5.2f} strokes {len(ways)} {m.get('T_says', '')} {m.get('H_says', '')}"
              f" ({time.time() - t0:.0f} s)", flush=True)
    np.savez(f, P0=P0, P=P, log=np.array(log), n=len(ways), radius=radius,
             **{f"w{i}": w for i, w in enumerate(ways)})


def replay(a):
    """All chosen strokes in one go, without restarts."""
    groups = {}
    for f in sorted(glob.glob(op.join(a.out, "*_s[0-9]*.npz"))):
        if not f.endswith("_replay.npz") and not op.exists(f[:-4] + "_replay.npz"):
            z = np.load(f)
            groups.setdefault(float(z["radius"]), []).append((f, z))
    for radius, fs in groups.items():
        jobs = []
        for f, z in fs:
            o = rec.placed(rec.SHAPES[op.basename(f).split("_")[0]]).origin
            K, t = [], 0.0
            for i in range(int(z["n"])):
                r = rows_of(z[f"w{i}"] + o, t)
                high = lambda x: np.r_[x[:2], rec.TABLE + 0.10]
                over = [[t - TRAVEL * 0.7, *high(K[-1][-1, 1:4])], [t - TRAVEL * 0.35, *high(r[0, 1:4])]] \
                    if K else []
                for s in over:
                    K.append(np.array([[*s, 0, 0, 0, 0, 0, 0]]))
                K.append(r)
                t = r[-1, 0] + TRAVEL
            K = np.vstack(K)
            K = K[np.r_[True, np.diff(K[:, 0]) > 1e-6]]
            K[1:, 4:7] = np.diff(K[:, 1:4], axis=0) / np.diff(K[:, 0])[:, None]
            jobs.append([z["P0"], K])
        T = np.ceil(max(k[-1, 0] for _, k in jobs) + 0.5)
        out = os_.simulate([(P, T, MASS, KP, KD, k) for P, k in jobs], a.out, "tmp_replay",
                           f"--tip_radius={radius}")
        for (f, _), (P, path) in zip(fs, out):
            np.savez(f[:-4] + "_replay.npz", P=P, path=path)
    table(a)


def table(a):
    print(f"{'plan':28s} strokes |  planned T, H, C     | replayed T, H, C, named by T, H, clean")
    for f in sorted(glob.glob(op.join(a.out, "*_replay.npz"))):
        z, r, g = np.load(f.replace("_replay", "")), np.load(f), op.basename(f)[:-11]
        own = g.split("_")[0]
        m = rec.measure(r["P"], rec.SHAPES[own], rec.ball_radius(z["P0"], rec.VOLUME))
        l = z["log"][-1]
        print(f"{g:28s} {int(z['n']):7d} | {l[1]:5.2f} {l[2]:5.2f} {l[3]:5.2f} | {m['T']:5.2f} "
              f"{m['H']:5.2f} {m['C']:5.2f} {m['T_says']:>6} {m['H_says']:>6} "
              f"{'clean' if rec.clean(dict(m, own=own)) else '-'}")


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("stage", choices=["plan", "replay", "table"])
    ap.add_argument("--out", required=True)
    ap.add_argument("--target", default="groove", choices=[*rec.SHAPES])
    ap.add_argument("--variant", default="short", choices=["short", "long", "beam", "tip15"])
    ap.add_argument("--cost", default="T", choices=["T", "TH"])
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--n", type=int, default=48, help="candidates per step")
    ap.add_argument("--strokes", type=int, default=30)
    ap.add_argument("--over", type=float, default=0.005,
                    help="how far the reference may go below the target's surface [m]")
    ap.add_argument("--cache", default="/home/bibit/logs/recognition_cache")
    args = ap.parse_args()
    os.makedirs(args.out, exist_ok=True)
    dict(plan=plan, replay=replay, table=table)[args.stage](args)
