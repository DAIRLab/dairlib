#!/usr/bin/env python3
"""T-032 offline: would candidate press inputs beat holding under the sample
ranking cost?  For LCS dumps from a 9th-vertex run (DEFORM_LCS_DUMP_DIR), roll
out PD-tracked presses (EE reference descending by a depth over the
horizon, plus a feedforward force F) through the dumped planning LCS with a true LCP solve (Lemke), and score each
rollout two ways:
  node   : the 8 hex nodes' position cost (what cost_type 5 ranks today; p is
           left out of it, so a dent at p can never win),
  shape  : the two-sided surface distance of the 9-node reduced shape (hex
           nodes + p's tent) to the target box, summed over the knots (T-008).

Usage: t032_press_candidates.py <run_dir> [--every 10] [--forces 0,1,2,3]
"""
import argparse
import glob
import os.path as op
import re

import numpy as np

import analyze_run
import lcs_lcp as lc
import shape_distance as sd


KP, KD = 100.0, 0.5   # Kp/Kd_for_ee_pd_rollout


def rollout(L, x0, F, depth, N=5):
    """PD-tracked press, as CalcCost's impedance rollout executes a plan: the
    EE reference descends linearly by depth (m) over the horizon, with a
    feedforward force -F (N) on top of the PD force."""
    dt = L["dt"]
    v_ref = -depth / (N * dt)
    xs = [x0]
    x = x0
    us = []
    for k in range(N):
        z_ref = x0[2] - depth * k / N
        u = np.zeros(3)
        u[:2] = KP * (x0[:2] - x[:2]) + KD * (0 - x[30:32])
        u[2] = KP * (z_ref - x[2]) + KD * (v_ref - x[32]) - F
        x, _, _ = lc.step(L, x, u)
        if x is None:
            return None
        xs.append(x)
        us.append(u[2])
    return xs


def scores(xs, tgt, target, w_node=45 * 200):
    node, shape = 0.0, 0.0
    for x in xs:
        nodes = x[3:27].reshape(-1, 3)
        p = x[27:30]
        node += w_node * np.sum((nodes - tgt) ** 2)
        shape += target.shape_distance(sd.surface_triangles(nodes, p))
    return node, shape


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("run_dir")
    ap.add_argument("--every", type=int, default=10)
    ap.add_argument("--forces", default="0,1,1.5,2,2.5,3,4")
    ap.add_argument("--depths", default="0,0.005,0.01,0.02")
    a = ap.parse_args()
    tgt, _ = analyze_run.load_goal(a.run_dir)
    target = sd.Target(tgt)
    forces = [float(f) for f in a.forces.split(",")]
    knots = [float(k) for k in a.depths.split(",")]
    files = sorted(glob.glob(op.join(a.run_dir, "lcs_dumps", "lcs_*.txt")),
                   key=lambda f: int(re.findall(r"(\d+)\.txt", f)[0]))
    wins_shape, wins_node, n = 0, 0, 0
    for f in files[::a.every]:
        L = lc.load(f)
        x0 = L["x0"]
        ee, p = x0[:3], x0[27:30]
        res = {}
        for K in knots:
            for F in forces:
                xs = rollout(L, x0, F, K)
                if xs is None:
                    continue
                res[(F, K)] = (*scores(xs, tgt, target),
                               (xs[-1][29] - x0[29]) * 1e3)
        hold = res[(0.0, 0.0)]
        best_s = min(res, key=lambda k: res[k][1])
        best_n = min(res, key=lambda k: res[k][0])
        n += 1
        wins_shape += best_s != (0.0, 0.0)
        wins_node += best_n != (0.0, 0.0)
        print(f"{op.basename(f):12} EE-p gap {np.linalg.norm(ee - p)*1e3:5.1f} mm "
              f"p z {p[2]*100:5.2f} cm | hold node {hold[0]:7.2f} shape "
              f"{np.sqrt(hold[1]/6)*1e3:5.2f} mm | best shape F={best_s[0]} d={best_s[1]*1e3:.0f}mm: "
              f"{np.sqrt(res[best_s][1]/6)*1e3:5.2f} mm (p dz {res[best_s][2]:+.1f} mm, "
              f"{100*(1-res[best_s][1]/hold[1]):+.1f}%) | best node F={best_n[0]} "
              f"({100*(1-res[best_n][0]/hold[0]):+.2f}%)")
    print(f"press wins: shape cost {wins_shape}/{n}, node cost {wins_node}/{n}")


if __name__ == "__main__":
    main()
