#!/usr/bin/env python3
"""T-068: ten random starting conditions of the dough, the same for all methods.

Drawn once from a fixed seed (Dec 22, before any run with them): the block's
center is up to 1.5 cm off the nominal (0.38, 0.25) m in x and in y, it is
turned about the vertical by up to 45 degrees (every orientation, by symmetry),
and its sides are 5 to 7.2 cm at the nominal volume of 216 cm^3.  Its underside
starts at the nominal height.

T-089: ball0..ball4 and roll0..roll4 (drawn Dec 27 from another fixed seed, also
before any run with them) have the same volume but a round shape: a ball of 7.4 cm
diameter, and a roll of 10 cm length and 5.2 cm diameter.  Same range of centers;
the roll points in any direction.

T-108: bar0..bar9 (drawn Dec 30 from another fixed seed, before any run with them)
are flat bars of the same volume, 3 cm high and 17 to 21 cm long, to be bent.  Their
center is up to 1.5 cm off (0.40, 0.25) m in x and in y and they are turned by up to
25 degrees from the x axis.

Usage: start_conditions.py <k>   prints, one per line, the simulator parameters of
                                 start k (0 to 9, ball0, roll0, ...) for
                                 run_sim_headless.sh --sim-param
       start_conditions.py       prints a table
"""
import sys

import numpy as np

N, SEED = 10, 68
CENTER, SIDE, BOTTOM = np.array([0.38, 0.25]), 0.06, 0.12
BAR_BOTTOM = 0.102


def starts():
    rng = np.random.default_rng(SEED)
    out = []
    while len(out) < N:
        xy = CENTER + rng.uniform(-0.015, 0.015, 2)
        yaw = rng.uniform(-np.pi / 4, np.pi / 4)
        a, b = np.exp(rng.uniform(np.log(0.05), np.log(0.072), 2))
        c = SIDE ** 3 / (a * b)
        if 0.05 <= c <= 0.072:
            out.append((xy, yaw, np.array([a, b, c])))
    return out


def round_starts():
    rng = np.random.default_rng(89)
    ball = np.full(3, (6 * SIDE ** 3 / np.pi) ** (1 / 3))
    length = 0.10
    d = np.sqrt(4 * SIDE ** 3 / (np.pi * length))
    out = {}
    for k in range(5):
        for name, shape, s in [("ball", "ellipsoid", ball),
                               ("roll", "cylinder", np.array([length, d, d]))]:
            xy = CENTER + rng.uniform(-0.015, 0.015, 2)
            yaw = rng.uniform(-np.pi / 2, np.pi / 2)
            out[f"{name}{k}"] = (xy, yaw, s, shape)
    return out


def bar_starts():
    rng = np.random.default_rng(108)
    height, out = 0.03, {}
    for k in range(10):
        xy = np.array([0.40, 0.25]) + rng.uniform(-0.015, 0.015, 2)
        yaw = np.radians(rng.uniform(-25, 25))
        length = rng.uniform(0.17, 0.21)
        out[f"bar{k}"] = (xy, yaw, np.array([length, SIDE ** 3 / (length * height),
                                             height]), "box")
    return out


def main():
    S = {str(k): (*v, "box") for k, v in enumerate(starts())} | round_starts()
    S |= bar_starts()
    if len(sys.argv) < 2:
        for k, (xy, yaw, s, shape) in S.items():
            print(f"{k}: center ({100 * xy[0]:.1f}, {100 * xy[1]:.1f}) cm, yaw "
                  f"{np.degrees(yaw):5.1f} deg, sides "
                  + " x ".join(f"{100 * v:.1f}" for v in s) + f" cm, {shape}")
        return
    xy, yaw, s, shape = S[sys.argv[1]]
    # The bars of T-107 start 1.5 cm lower than the block.
    bottom = BAR_BOTTOM if sys.argv[1].startswith("bar") else BOTTOM
    print(f"q_init_object: [{np.cos(yaw / 2):.6f}, 0, 0, {np.sin(yaw / 2):.6f}, "
          f"{xy[0]:.5f}, {xy[1]:.5f}, {bottom + s[2] / 2:.5f}]")
    print("object_half_widths: [" + ", ".join(f"{v / 2:.5f}" for v in s) + "]")
    if shape != "box":
        print(f"object_shape: {shape}")


if __name__ == "__main__":
    main()
