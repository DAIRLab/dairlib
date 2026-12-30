#!/usr/bin/env python3
"""T-098, step 1: does a network with plastic joints predict the bending of a roll?

A roll of dough lies on the table along x; the tool pushes it sideways (+y) at
several places along its length.  The truth comes from the MPM simulator
(stroke_oracle, relative to holding still).  The same pushes are predicted by
reduced models that differ only in how the body between the tool and the table
can deform:
  rigid   one hex block of 8 nodes, joints 1000 times as strong as the dough
  1 x m   the same block, joints m times as strong (m = 1, 2, 8)
  c x m   a chain of c blocks along the roll (4 (c + 1) nodes), joints m times
          as strong
All have the plastic dent at the tool (pressure times contact area), the same
table friction and masses, and move the particles in the same way (each particle
keeps its place in its block, trilinear), followed by the tool's imprint.
A step minimizes inertia + dissipation in joints, table and dent, which is
the time step of the paper's model with the table's normal forces fixed to the
weight above.  The constants are those of the controller, nothing is fitted.

THE RULE, fixed on Dec 29, 2026, before any result: GO, if for pushes of at
least 20 mm in the outer half of the roll
  (a) the roll really bends: the best rigid motion of all particles leaves more
      than 2 mm (RMS), and
  (b) some network of blocks at 1 or 2 times the dough's strength has at least
      25% less RMS error of the particle motion than the rigid block, and the
      95% interval of the difference over the pushes excludes 0.
A chain also has more points on the table than one block.  So chains that do
not yield (c x 1000) are controls: if they are as good, the gain is not due to
plastic joints, and it is no GO (added before any result, too).

RESULT for round rolls (Dec 29): NO GO.  A roll that is pushed sideways rolls, by 40
to 90 degrees, and hardly bends; no model here can roll.
SECOND TEST, --bars (written down before its result, same rule, same models): flat
bars of 16 x 4.5 x 3 cm and 20 x 3.6 x 3 cm, which cannot roll.  There is no third
test of side pushes on a free body.
RESULT for flat bars (Dec 29): GO.  3 x 1 has 31% less error than the rigid block
(5.0 against 7.3 mm, 95% interval of the difference -3.6 to -1.1) and 25% less than
the same chain without yielding.  It bends by 12.3 degrees, the simulator by 14.0.
The data are from the third simulation.  In the first, bars stood too close
together (-30%), in the second, one bar stood at the edge of the grid (-24%, below
the rule); see apart().  The third agrees with bars simulated alone to 0.16 mm for
all pushes that the rule uses.  Rule, models and pushes never changed.

Usage: bend_study.py simulate|table --out <dir> [--bars]
"""
import argparse
import itertools
import os
import os.path as op
import sys

import numpy as np

sys.path.insert(0, op.dirname(op.abspath(__file__)))
import oracle_study as os_  # noqa: E402
from node_motion_study import contact_area  # noqa: E402
from skin_cost_study import imprint  # noqa: E402

R, TABLE, SPEED, G = 0.0195, 0.1, 0.10, 9.81
VOLUME, RHO, SIGMA_Y = 2.16e-4, 1000.0, 1e3
MU, PRESSURE = 0.78, 1.8e3  # NEW in node_motion_study.py
ROLLS = {"short": 0.10, "long": 0.16}  # length [m], same volume
PLACES = (0.0, 0.15, 0.3, 0.42)        # from the middle, in lengths
TRAVEL = (0.01, 0.02, 0.03, 0.04)      # after first contact [m]
DT, EPS = 0.02, 2e-4
XY = np.array([0.40, 0.25])
BARS = {"bar16": (0.16, 0.045, 0.03), "bar20": (0.20, 0.036, 0.03)}


def fill(length):
    """About 495 particles in a cylinder along x that lies on the table."""
    r = np.sqrt(VOLUME / (np.pi * length))
    h = (VOLUME / 495) ** (1 / 3)
    x = np.arange(-length / 2 + h / 2, length / 2, h)
    g = np.arange(-r, r + h, h * 0.98)
    Y, Z = np.meshgrid(g - g.mean(), g - g.mean())
    m = Y ** 2 + Z ** 2 < r ** 2
    c = np.column_stack([Y[m], Z[m]])
    P = np.array([(a, *b) for a in x for b in c])
    return P + [*XY, TABLE + r], r


def apart(jobs, cell=0.016, cells=64):
    """Flag of stroke_oracle for a layout in which the copies of a scene touch
    neither each other nor the edge of the grid.  The default (17.6 cm apart) is
    meant for compact dough: long bars overlap, and with a wider spacing a copy
    can stand so close to the edge, which stops all motion outward within 3
    cells, that its bar cannot move freely.  Both happened (Dec 29)."""
    clouds = np.array([[P[:, :2].min(0), P[:, :2].max(0)] for P, *_ in jobs])
    lo, hi = clouds[:, 0].min(0), clouds[:, 1].max(0)
    far = np.max([np.abs(r[:, 1:3] - r[0, 1:3]).max() for *_, r in jobs])
    reach_lo = np.min([lo - far, *(r[:, 1:3].min(0) - R for *_, r in jobs)], axis=0)
    reach_hi = np.max([hi + far, *(r[:, 1:3].max(0) + R for *_, r in jobs)], axis=0)
    need = max(11, int(np.ceil((reach_hi - reach_lo).max() / cell)) + 2)
    for n in range(need, cells):
        # the offsets that stroke_oracle uses (function Offsets)
        o = np.arange(-cells, cells + 1, n) + cells % n
        ok = []
        for l, h in zip(lo, hi):  # each axis on its own, as in Offsets
            k = np.array([k for k in o * cell if l + k > 0.07 and h + k < cells * cell - 0.07])
            ok.append(len(k) and (l + k).min() - far > 5 * cell and (h + k).max() + far < (cells - 5) * cell)
        if all(ok):
            return f"--spacing={n}"
    raise ValueError("no layout keeps the copies away from the edge")


def lengths(a):
    return {k: b[0] for k, b in BARS.items()} if a.bars else ROLLS


def bar(size):
    """About 495 particles in a flat bar on the table."""
    h = (VOLUME / 495) ** (1 / 3)
    n = [round(s / h) for s in size]
    ax = [(np.arange(k) + 0.5) * s / k - s / 2 for k, s in zip(n, size)]
    return np.stack(np.meshgrid(*ax, indexing="ij"), -1).reshape(-1, 3) + [*XY, TABLE + size[2] / 2]


def simulate(a):
    os.makedirs(a.out, exist_ok=True)
    up = np.array([[0, *XY, 0.25, *np.zeros(6)]])
    rolls = [bar(b) for b in BARS.values()] if a.bars else [fill(L)[0] for L in ROLLS.values()]
    data = {}
    for (name, L), P in zip(lengths(a).items(), rolls):  # the counts differ
        P0 = os_.simulate([(P, 0.4, 10, 2000, 200, up)], a.out, "tmp")[0][0]
        jobs, info = {}, []
        z = max(TABLE + R + 0.001, TABLE + 0.45 * (P0[:, 2].max() - TABLE))
        for s, d in itertools.product(PLACES, TRAVEL):
            x = XY[0] + s * L
            q = P0 - [x, 0, z]
            m = q[:, 0] ** 2 + q[:, 2] ** 2 < R ** 2
            y0 = (P0[m, 1] - np.sqrt(R ** 2 - q[m, 0] ** 2 - q[m, 2] ** 2)).min()
            A, B = np.array([x, y0 - 0.001, z]), np.array([x, y0 + d, z])
            T = (d + 0.001) / SPEED
            v = (B - A) / T
            # a stiff robot, so that the path is the same for all models
            rows = np.array([[0, *A, *v, 0, 0, 0], [T, *B, *v, 0, 0, 0], [T + 0.05, *B, 0, 0, 0, 0, 0, 0]])
            jobs.setdefault(round(T + 0.05, 3), []).append((P0, round(T + 0.05, 3), 10, 2e4, 900, rows))
            info.append((s, d, A, B, round(T + 0.05, 3), len(jobs[round(T + 0.05, 3)])))
        res = {}
        for T, js in jobs.items():
            js = [(P0, T, 10, 2000, 200, up)] + js
            res[T] = os_.simulate(js, a.out, "tmp", apart(js))
        for s, d, A, B, T, i in info:
            Ps, path = res[T][i]
            data[f"{name}_{s}_{d}"] = np.stack([P0, P0 + Ps - res[T][0][0]])
            data[f"{name}_{s}_{d}_ee"] = np.stack([path[0], path[-1]])
        print(name, len(P0), "particles, settled height",
              round(1e3 * (P0[:, 2].max() - TABLE), 1), "mm", flush=True)
    np.savez(op.join(a.out, "truth.npz"), **data)


# --------------------------------------------------------------- the model
HEX = np.array(list(itertools.product((0, 1), (0, 1), (0, 1))))  # x, y, z
TETS = [[0, 3, 5, 6], [1, 0, 3, 5], [2, 0, 3, 6], [4, 0, 5, 6], [7, 3, 5, 6]]


class Chain:
    def __init__(s, P0, blocks, strength):
        lo, hi = P0.min(0), P0.max(0)
        s.c = blocks
        X, id_ = [], {}
        for i, j, k in itertools.product(range(blocks + 1), (0, 1), (0, 1)):
            id_[i, j, k] = len(X)
            X.append([lo[0] + (hi[0] - lo[0]) * i / blocks, [lo[1], hi[1]][j], [TABLE, hi[2]][k]])
        s.X0 = np.array(X)
        s.cells = np.array([[id_[b + i, j, k] for i, j, k in HEX] for b in range(blocks)])
        n = len(X)
        true_mass = RHO * VOLUME
        s.m, k_e = np.zeros(n), {}
        for cell in s.cells:
            for t in TETS:
                v = s.X0[cell[t]]
                V = abs(np.linalg.det(v[1:] - v[0])) / 6
                s.m[cell[t]] += V / 4
                l_eq = (12 / np.sqrt(2) * V) ** (1 / 3)
                for a, b in itertools.combinations(cell[t], 2):
                    e = (min(a, b), max(a, b))
                    k_e[e] = k_e.get(e, 0) + 2 * np.sqrt(2) / 25 * l_eq
        s.m *= true_mass / s.m.sum()
        s.E = np.array(list(k_e))
        L = np.linalg.norm(s.X0[s.E[:, 0]] - s.X0[s.E[:, 1]], axis=1)
        s.Y = strength * SIGMA_Y * np.array(list(k_e.values())) * L
        s.low = np.where(s.X0[:, 2] < TABLE + 1e-6)[0]
        N = np.zeros(n)
        for cell in s.cells:  # the weight of a block rests on its low corners
            share = np.isin(cell, s.low)
            N[cell[share]] += true_mass * G / blocks / share.sum()
        s.N = N
        s.W = s.weights(P0)

    def weights(s, P):
        """Trilinear weights (len(P) x nodes) of points in the undeformed body."""
        lo, hi = s.X0.min(0), s.X0.max(0)
        u = np.clip((P - lo) / (hi - lo), 0, 1)
        b = np.minimum((u[:, 0] * s.c).astype(int), s.c - 1)
        u[:, 0] = u[:, 0] * s.c - b
        W = np.zeros((len(P), len(s.X0)))
        for c, h in enumerate(HEX):
            W[np.arange(len(P)), s.cells[b, c]] += np.prod(np.where(h, u, 1 - u), axis=1)
        return W

    def step(s, X, V, v_ee, w_p, F_dent):
        """The next node velocities: Newton on the smoothed potential."""
        n = len(X)
        d = X[s.E[:, 0]] - X[s.E[:, 1]]
        d /= np.linalg.norm(d, axis=1, keepdims=True)
        J = np.zeros((len(s.E), 3 * n))
        for r, (a, b) in enumerate(s.E):
            J[r, 3 * a:3 * a + 3], J[r, 3 * b:3 * b + 3] = d[r], -d[r]
        M = np.repeat(s.m, 3) / DT
        grav = np.zeros(3 * n)
        grav[2::3] = s.m * G
        B = np.kron(w_p, np.eye(3))  # body velocity at p
        fixed = 3 * s.low + 2        # low nodes stay on the table
        free = np.setdiff1d(np.arange(3 * n), fixed)
        old = V.ravel()

        def phi(v):
            a = np.sqrt((J @ v) ** 2 + EPS ** 2)
            t = np.sqrt((v.reshape(-1, 3)[s.low, :2] ** 2).sum(1) + EPS ** 2)
            r = np.sqrt(((v_ee - B @ v) ** 2).sum() + EPS ** 2)
            return (0.5 * M @ (v - old) ** 2 + grav @ v + s.Y @ a
                    + MU * s.N[s.low] @ t + F_dent * r), a, t, r

        v = np.where(np.isin(np.arange(3 * n), fixed), 0, old)
        f, a, t, r = phi(v)
        for _ in range(200):
            g = M * (v - old) + grav + J.T @ (s.Y * (J @ v) / a)
            H = np.diag(M) + J.T @ ((s.Y * EPS ** 2 / a ** 3)[:, None] * J)
            for i, ti in zip(s.low, t):
                k = slice(3 * i, 3 * i + 2)
                c = MU * s.N[i]
                g[k] += c * v[k] / ti
                H[k, k] += c * (np.eye(2) / ti - np.outer(v[k], v[k]) / ti ** 3)
            e = v_ee - B @ v
            g -= F_dent * B.T @ e / r
            H += F_dent * B.T @ (np.eye(3) / r - np.outer(e, e) / r ** 3) @ B
            dv = np.zeros(3 * n)
            dv[free] = -np.linalg.solve(H[np.ix_(free, free)], g[free])
            h = 1.0
            while True:
                new = phi(v + h * dv)
                if new[0] <= f + 1e-4 * h * (g @ dv) or h < 1e-6:
                    break
                h /= 2
            v, gain = v + h * dv, f - new[0]
            f, a, t, r = new
            if gain < 1e-10 * max(1, abs(f)):
                break
        return v.reshape(-1, 3)

    def predict(s, P0, ee):
        X, V = s.X0.copy(), np.zeros_like(s.X0)
        T = np.linalg.norm(ee[-1] - ee[0]) / SPEED
        K = max(1, round(T / DT))
        path = np.linspace(ee[0], ee[-1], K + 1)
        e = (ee[-1] - ee[0]) / np.linalg.norm(ee[-1] - ee[0])
        near = np.argmin(np.linalg.norm(P0 - path[0], axis=1))
        w_p = s.weights(P0[near:near + 1])[0]
        for k in range(K):
            P = s.W @ X + (P0 - s.W @ s.X0)
            F = max(PRESSURE * contact_area(P, path[k + 1], e), 0.05)
            V = s.step(X, V, (path[k + 1] - path[k]) / DT, w_p, F)
            X = X + DT * V
        P = P0 + s.W @ (X - s.X0)
        return imprint(P, np.array([path[0] + (path[-1] - path[0]) * i / 5 for i in range(6)])), X


def rigid_rest(P0, P1):
    """RMS motion that the best rigid motion leaves [mm]."""
    a, b = P0 - P0.mean(0), P1 - P1.mean(0)
    U, _, Vt = np.linalg.svd(a.T @ b)
    D = np.diag([1, 1, np.sign(np.linalg.det(U @ Vt))])
    return 1e3 * np.sqrt(((a @ U @ D @ Vt - b) ** 2).sum(1).mean())


def bend(P0, P1):
    """Angle between the two halves of the roll, about the vertical [deg]."""
    x = P0[:, 0] - (P0[:, 0].min() + P0[:, 0].max()) / 2
    ang = []
    for m in (x < 0, x >= 0):
        q = P1[m][:, :2] - P1[m][:, :2].mean(0)
        x_ = x[m] - x[m].mean()
        ang.append(np.arctan2(x_ @ q[:, 1], x_ @ q[:, 0]))
    return np.degrees(ang[1] - ang[0])


MODELS = {"rigid": (1, 1000)} | {f"{c}x{m}": (c, m) for c in (1, 2, 3, 4)
                                for m in (1, 2, 8, 1000) if c > 1 or m < 1000}


def table(a):
    z = np.load(op.join(a.out, "truth.npz"))
    rows = []
    for name, s, d in itertools.product(lengths(a), PLACES, TRAVEL):
        P0, P1 = z[f"{name}_{s}_{d}"]
        # The first file of Dec 29 holds only every 20th tool position, without the
        # end.  The tool is stiff and follows its reference: d + 1 mm along y.
        ee = z[f"{name}_{s}_{d}_ee"][:1] + [[0, 0, 0], [0, d + 0.001, 0]]
        row = dict(roll=name, s=s, d=d, rest=rigid_rest(P0, P1), bend=bend(P0, P1),
                   move=1e3 * np.sqrt(((P1 - P0) ** 2).sum(1).mean()))
        for m, (c, k) in MODELS.items():
            Q, _ = Chain(P0, c, k).predict(P0, ee)
            row["err_" + m] = 1e3 * np.sqrt(((Q - P1) ** 2).sum(1).mean())
            row["bend_" + m] = bend(P0, Q)
        rows.append(row)
        print(f"{name:5s} at {s:4.2f} L, {1e3 * d:2.0f} mm: moves {row['move']:5.1f} mm, bends "
              f"{row['bend']:5.1f} deg, not rigid {row['rest']:4.1f} mm | error (bend): "
              + "  ".join(f"{m} {row['err_' + m]:.1f} ({row['bend_' + m]:.0f})"
                          for m in ("rigid", "1x1", "2x1", "3x1", "3x2", "3x8", "3x1000")), flush=True)
    rng = np.random.default_rng(0)
    for name in (*lengths(a), "both"):
        q = [r for r in rows if name in ("both", r["roll"]) and r["s"] >= 0.25 and r["d"] >= 0.02]
        base = np.array([r["err_rigid"] for r in q])
        print(f"\n{name}: outer half, 20 mm or more, n = {len(q)}; not rigid "
              f"{np.mean([r['rest'] for r in q]):.1f} mm, bend {np.mean([r['bend'] for r in q]):.1f} deg")
        for m in MODELS:
            e = np.array([r["err_" + m] for r in q])
            dr = (e - base)[rng.integers(len(q), size=(10000, len(q)))].mean(1)
            print(f"  {m:6s} error {e.mean():5.2f} mm ({100 * (e.mean() / base.mean() - 1):+4.0f} %), difference "
                  f"[{np.quantile(dr, .025):+.2f}, {np.quantile(dr, .975):+.2f}], bend "
                  f"{np.mean([r['bend_' + m] for r in q]):5.1f} deg")


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("stage", choices=["simulate", "table"])
    ap.add_argument("--out", required=True)
    ap.add_argument("--bars", action="store_true")
    a = ap.parse_args()
    dict(simulate=simulate, table=table)[a.stage](a)
