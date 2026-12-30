#!/usr/bin/env python3
"""T-107: a script that is told how to bend a flat bar (baseline).

For each bend, the tool goes beside the arm that has to turn, on the outside
of the bend, 70 % of the way from the bend to the end of the bar, and sweeps
it around the bend: along the arc on which that point of a perfect bar moves.
Then every sweep is repeated once, from halfway, to correct what sprang back
or slid.  Open loop: it does not look at the dough.  Same speeds and height as
the pushes of the other scripts.  Design fixed before the first run.

Usage: told_bend.py <out.txt> --bar 0.20 0.036 --places 0 --angles 90 [--fix start]
The knots (t, x, y, z) are followed by press_test.py --knots.
"""
import argparse

import numpy as np

R, TABLE = 0.0195, 0.10
SPEED, TRAVEL, HOLD = 0.10, 0.18, 0.25
ABOVE = TABLE + 0.03 + R + 0.015


def middle_line(L, places, angles, arc, start):
    g = np.linspace(-L / 2, L / 2, 2001)
    th = sum(np.clip((g - p) / arc + 0.5, 0, 1) * np.radians(q) for p, q in zip(places, angles))
    k = 0 if start else 1000
    th = th - th[k]
    d = np.diff(g)
    m = 0.5 * (th[1:] + th[:-1])
    x, y = np.r_[0, np.cumsum(np.cos(m) * d)], np.r_[0, np.cumsum(np.sin(m) * d)]
    return g, x - x[k] + g[k], y - y[k], th


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("out")
    ap.add_argument("--bar", type=float, nargs=2, default=[0.20, 0.036])
    ap.add_argument("--places", type=float, nargs="+", default=[0])
    ap.add_argument("--angles", type=float, nargs="+", default=[90])
    ap.add_argument("--arc", type=float, default=0.05)
    ap.add_argument("--fix", choices=["start", "middle"], default="middle")
    ap.add_argument("--center-xy", type=float, nargs=2, default=[0.40, 0.25])
    a = ap.parse_args()
    L, W = a.bar
    knots = [(0.0, np.array([0.40, 0.22, 0.26]))]

    def to(q, v):
        t, p = knots[-1]
        q = np.asarray(q, float)
        knots.append((t + max(np.linalg.norm(q - p) / v, 0.05), q))

    def sweep(i, first):
        """The arm beyond bend i, from the turned fraction `first` to 1."""
        right = a.places[i] >= 0
        s = a.places[i] + 0.7 * ((L / 2 if right else -L / 2) - a.places[i])
        # outside of the bend: a left turn of the right arm is pushed from its
        # right side; seen from the middle, the left arm turns the other way
        side = -np.sign(a.angles[i]) if right else -np.sign(a.angles[i])
        path = []
        for f in np.linspace(first, 1, 13):
            now = [q * (f if j == i else (1 if j < i else 0)) for j, q in enumerate(a.angles)]
            g, x, y, th = middle_line(L, a.places, now, a.arc, a.fix == "start")
            X, Y, T = (np.interp(s, g, q) for q in (x, y, th))
            off = side * (W / 2 + R + (0.012 if not path else 0))
            path.append([X - off * np.sin(T) + a.center_xy[0], Y + off * np.cos(T) + a.center_xy[1],
                         TABLE + R + 0.001])
        to([*knots[-1][1][:2], ABOVE], TRAVEL)
        to([*path[0][:2], ABOVE], TRAVEL)
        to(path[0], TRAVEL)
        for q in path[1:]:
            to(q, SPEED)
        knots.append((knots[-1][0] + HOLD, knots[-1][1]))
        to(path[-2], TRAVEL)
        to([*path[-2][:2], ABOVE], TRAVEL)

    to([0.40, 0.22, 0.2], TRAVEL)
    knots.append((3.0, knots[-1][1]))  # the dough settles, as in the other scripts
    for first in (0, 0.5):
        for i in range(len(a.places)):
            sweep(i, first)
    np.savetxt(a.out, [[t, *q] for t, q in knots], fmt="%.4f")
    print(f"{a.out}: {len(knots)} knots, ends at {knots[-1][0]:.1f} s")


if __name__ == "__main__":
    main()
