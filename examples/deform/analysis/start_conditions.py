#!/usr/bin/env python3
"""T-068: ten random starting conditions of the dough, the same for all methods.

Drawn once from a fixed seed (Dec 22, before any run with them): the block's
center is up to 1.5 cm off the nominal (0.38, 0.25) m in x and in y, it is
turned about the vertical by up to 45 degrees (every orientation, by symmetry),
and its sides are 5 to 7.2 cm at the nominal volume of 216 cm^3.  Its underside
starts at the nominal height.

Usage: start_conditions.py <k>   prints, one per line, the simulator parameters
                                 of start k (0 to 9) for run_sim_headless.sh --sim-param
       start_conditions.py       prints a table
"""
import sys

import numpy as np

N, SEED = 10, 68
CENTER, SIDE, BOTTOM = np.array([0.38, 0.25]), 0.06, 0.12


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


def main():
    S = starts()
    if len(sys.argv) < 2:
        for k, (xy, yaw, s) in enumerate(S):
            print(f"{k}: center ({100 * xy[0]:.1f}, {100 * xy[1]:.1f}) cm, yaw "
                  f"{np.degrees(yaw):5.1f} deg, sides "
                  + " x ".join(f"{100 * v:.1f}" for v in s) + " cm")
        return
    xy, yaw, s = S[int(sys.argv[1])]
    print(f"q_init_object: [{np.cos(yaw / 2):.6f}, 0, 0, {np.sin(yaw / 2):.6f}, "
          f"{xy[0]:.5f}, {xy[1]:.5f}, {BOTTOM + s[2] / 2:.5f}]")
    print("object_half_widths: [" + ", ".join(f"{v / 2:.5f}" for v in s) + "]")


if __name__ == "__main__":
    main()
