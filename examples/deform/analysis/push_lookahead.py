#!/usr/bin/env python3
"""T-107: is the best first push on a flat bar still the best after a second one?

The closed-loop runs on the 20 cm L that first pushed on the end of the bar,
along it, crumpled it and ended at 9 to 12 mm; those that first pushed on its
long side ended below 6 mm.  Yet right after the first push the error is lower
for the end push.  Here the simulator (stroke_oracle) scores random first
pushes, and random second pushes after each of --keep first ones: the best
--best of each kind (end, side) and random others.  If the best pair starts with
a side push and the best single push is an end push, then the choice of one push
at a time is the cause, whatever the model.
Kind: "end" if the tool starts beyond an end of the bar and moves within 45
degrees of its axis, "side" otherwise.
Errors are the paper's T against the target mesh.

RULE, fixed on Dec 30, 2026, before the first run: lookahead is worth building
if the best pair has a side push first, and its error is at least 2 mm lower
than that of the best pair that starts with the best single push.

RESULT (~/logs/push_lookahead/L20, --second 40 --best 3 --others 2): met by the
letter, 10.8 against 17.8 mm, but weak: the best single push is a side push as
well, and by the median of the best five second pushes the order is reversed
(20.8 against 19.2 mm).  The logged runs show the effect better, see T-107.

Usage: push_lookahead.py --out <dir> [--first 96] [--second 48] [--seed 0]
"""
import argparse
import os
import os.path as op
import sys
import time

import numpy as np

sys.path.insert(0, op.dirname(op.abspath(__file__)))
import bend_study as b  # noqa: E402
import oracle_study as os_  # noqa: E402
import shape_distance as sd  # noqa: E402
import shape_metrics as sm  # noqa: E402

BACK, HOLD = 0.4, 0.05
UP = np.array([[0, *b.XY, 0.25, *np.zeros(6)]])


def pushes(P, rng, n, longest):
    """Horizontal pushes through the bar in random directions, tool centre just
    above its radius; half of them short (up to 40 mm), half up to `longest`."""
    out, z = [], b.TABLE + b.R + 0.001
    for i in range(n):
        a = rng.uniform(0, 2 * np.pi)
        u = np.array([np.cos(a), np.sin(a), 0])
        c = np.r_[P[rng.integers(len(P)), :2], z]
        d = P - c
        s = d @ u
        lat = (b.R + 0.0022) ** 2 - (d ** 2).sum(1) + s ** 2
        s0 = (s[lat > 0] - np.sqrt(lat[lat > 0])).min()
        A = c + (s0 - 0.002) * u
        out.append(np.array([A, A + rng.uniform(0.01, 0.04 if i % 2 else longest) * u]))
    return out


def kind(P, w):
    d = (w[1] - w[0])[:2]
    beyond = w[0][0] > P[:, 0].max() or w[0][0] < P[:, 0].min()
    return "end" if beyond and abs(d[0]) > abs(d[1]) else "side"


def rows(w):
    D = np.linalg.norm(w[1] - w[0]) / b.SPEED
    v = (w[1] - w[0]) / D
    k = np.array([[0, *w[0], *v], [D, *w[1], *v], [D + HOLD, *w[1], *(0 * v)],
                  [D + HOLD + D * b.SPEED / BACK, *w[0], *(-v * BACK / b.SPEED)]])
    return np.column_stack([k, np.zeros((4, 3))])


def simulate(jobs, out, name):
    """jobs: (particles, push).  Results relative to holding still."""
    # jobs side by side need one duration: three classes of push length
    L = np.array([np.linalg.norm(w[1] - w[0]) for _, w in jobs])
    cls = np.digitize(L, [0.04, 0.075])
    res = [None] * len(jobs)
    for c in np.unique(cls):
        idx = np.nonzero(cls == c)[0]
        T = L[idx].max() * (1 / b.SPEED + 1 / BACK) + HOLD + 0.02
        starts = list({id(jobs[i][0]): jobs[i][0] for i in idx}.values())
        js = [(P, T, 10, 2000, 200, UP) for P in starts]
        js += [(jobs[i][0], T, 10, 2000, 200, rows(jobs[i][1])) for i in idx]
        r = os_.simulate(js, out, name, b.apart(js))
        still = {id(P): r[k][0] for k, P in enumerate(starts)}
        for i, (Q, _) in zip(idx, r[len(starts):]):
            P = jobs[i][0]
            res[i] = P + Q - still[id(P)]
            res[i][:, 2] = np.maximum(res[i][:, 2], b.TABLE)
    return res


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--out", required=True)
    ap.add_argument("--run", default="/home/bibit/logs/2026/12_30_26/000018", help="gives the settled bar")
    ap.add_argument("--target", default="bar20_L")
    ap.add_argument("--first", type=int, default=96)
    ap.add_argument("--second", type=int, default=48)
    ap.add_argument("--best", type=int, default=4)
    ap.add_argument("--others", type=int, default=4)
    ap.add_argument("--longest", type=float, default=0.11)
    ap.add_argument("--seed", type=int, default=0)
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)
    import glob
    P0 = sm.particle_frames(glob.glob(op.join(a.run, "simlog-*"))[0], [0.5])[0][1]
    mesh = sd.MeshTarget(sd.load_obj(op.join(op.dirname(op.abspath(__file__)), "../targets", a.target + ".obj")))
    T = lambda P: 1e3 * float(np.sqrt(mesh.particle_distance(P)))
    rng, t0 = np.random.default_rng(a.seed), time.time()
    W1 = pushes(P0, rng, a.first, a.longest)
    Q1 = simulate([(P0, w) for w in W1], a.out, "tmp_first")
    T1, K = np.array([T(Q) for Q in Q1]), np.array([kind(P0, w) for w in W1])
    print(f"start {T(P0):.1f} mm; {(K == 'end').sum()} end, {(K == 'side').sum()} side pushes ({time.time() - t0:.0f} s)")
    keep = []
    for k in ("end", "side"):
        keep += list(np.nonzero(K == k)[0][np.argsort(T1[K == k])[:a.best]])
    rest = [i for i in range(a.first) if i not in keep and T1[i] < T(P0) - 1]
    keep += list(rng.choice(rest, min(a.others, len(rest)), replace=False))
    jobs = [(i, w) for i in keep for w in pushes(Q1[i], rng, a.second, a.longest)]
    Q2 = simulate([(Q1[i], w) for i, w in jobs], a.out, "tmp_second")
    T2 = np.array([T(Q) for Q in Q2]).reshape(len(keep), -1)
    np.savez(op.join(a.out, f"{a.target}_s{a.seed}.npz"), P0=P0, W1=W1, Q1=Q1, T1=T1, K=K, keep=keep, T2=T2,
             W2=np.array([w for _, w in jobs]), Q2=Q2)
    print("first push: kind, travel [mm], angle | T after it, best T after a second push, median of the best five")
    for i, t in zip(keep, T2):
        d = W1[i][1] - W1[i][0]
        print(f"  {K[i]:4s} {1e3 * np.linalg.norm(d):4.0f} {np.degrees(np.arctan2(d[1], d[0])):5.0f} | "
              f"{T1[i]:5.1f} {t.min():5.1f} {np.median(np.sort(t)[:5]):5.1f}")
    s, p = keep[int(np.argmin(T1[keep]))], int(np.argmin(T2.min(1)))
    print(f"best single push: {K[s]}, {T1[s]:.1f} mm, then {T2[keep.index(s)].min():.1f}; "
          f"best pair starts with: {K[keep[p]]}, {T1[keep[p]]:.1f} mm, then {T2[p].min():.1f}  ({time.time() - t0:.0f} s)")


if __name__ == "__main__":
    main()
