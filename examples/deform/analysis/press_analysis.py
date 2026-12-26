#!/usr/bin/env python3
"""T-029: force-indentation table of a press test (press_test.py) or of any
lockstep run logged with the MPM_BODY_FORCES channel (elastoplastic_drake
907cfca or later).

Per lockstep interval: mean MPM contact force on the EE (tip + peg + flange
bodies, by the names the sim prints in proc_simulator.txt), the EE position
(OSC_DEBUG_FRANKA end_effector_target y) and its target, the indentation
below the initial dough top (top0 + EE radius - EE z) and the dough height
under the EE (highest particle within 1.5 cm in xy).

Usage (from ~/dairlib):
  python3 examples/deform/analysis/press_analysis.py <run_dir> [--every 2] [--csv out.csv]
"""
import argparse
import bisect
import glob
import os.path as op
import re
import struct
import sys

import numpy as np

sys.path.insert(0, op.dirname(op.abspath(__file__)))
import analyze_run  # noqa: F401,E402
import lcm  # noqa: E402
from dairlib import lcmt_material_points, lcmt_osc_output  # noqa: E402

R_EE = 0.0195


def decode_scope(b):
    ut, = struct.unpack_from(">q", b, 8)
    n, = struct.unpack_from(">i", b, 16)
    return ut, np.array(struct.unpack_from(">%dd" % n, b, 20)).reshape(-1, 3)


def body_ids(run):
    ids = {}
    for line in open(op.join(run, "proc_simulator.txt"), errors="ignore"):
        m = re.match(r"MPM_BODY_FORCES body (\d+): (\S+)", line)
        if m:
            ids[m.group(2)] = int(m.group(1))
    return ids


def load(run):
    log = sorted(glob.glob(op.join(run, "simlog-*")))[0]
    forces, osc_t, osc_y, osc_yd, pts_t, pts = [], [], [], [], [], []
    for e in lcm.EventLog(log, "r"):
        if e.channel == "MPM_BODY_FORCES":
            forces.append(decode_scope(e.data))
        elif e.channel == "OSC_DEBUG_FRANKA":
            m = lcmt_osc_output.decode(e.data)
            for td in m.tracking_data:
                if td.name == "end_effector_target":
                    osc_t.append(m.utime); osc_y.append(td.y); osc_yd.append(td.y_des)
        elif e.channel == "MPM_POINT_POSITIONS":
            m = lcmt_material_points.decode(e.data)
            P = np.array(m.points)
            pts_t.append(m.utime); pts.append(P if P.shape[0] == 3 else P.T)
    return forces, np.array(osc_t), np.array(osc_y), np.array(osc_yd), pts_t, pts


def main():
    global R_EE
    p = argparse.ArgumentParser()
    p.add_argument("run")
    p.add_argument("--every", type=int, default=2, help="print every n-th interval")
    p.add_argument("--csv", default=None)
    p.add_argument("--radius", type=float, default=R_EE)
    a = p.parse_args()
    R_EE = a.radius
    ids = body_ids(a.run)
    ee = [ids[n] for n in ("end_effector_tip", "end_effector_peg",
                           "end_effector_flange") if n in ids]
    forces, ot, oy, oyd, pt, pts = load(a.run)
    i0 = next(i for i, t in enumerate(pt) if t >= 1e6)
    top0 = pts[i0][2].max()
    rows = []
    for ut, F in forces:
        k = min(bisect.bisect_left(ot, ut), len(ot) - 1)
        y, yd = oy[k], oyd[k]
        j = min(bisect.bisect_left(pt, ut), len(pt) - 1)
        P = pts[j]
        near = np.linalg.norm(P[:2] - np.array(y[:2])[:, None], axis=0) < 0.015
        h = P[2, near].max() - P[2].min() if near.any() else np.nan
        f = F[ee].sum(0)
        rows.append([ut * 1e-6, f[0], f[1], f[2], y[0], y[1], y[2], yd[2],
                     (top0 + R_EE - y[2]) * 1e3, h * 1e3, F[ids.get("box", 0)][2]])
    R = np.array(rows)
    print(f"initial top {top0 * 100:.2f} cm; EE bodies {ee}")
    print("    t    Fx     Fy     Fz   | EE z   z_des [cm] | indent [mm] | height under EE [mm] | platform Fz")
    for r in R[::a.every]:
        print(f"{r[0]:6.2f} {r[1]:+6.2f} {r[2]:+6.2f} {r[3]:+6.2f} | {r[6]*100:6.2f} {r[7]*100:6.2f} | "
              f"{r[8]:+7.1f} | {r[9]:6.1f} | {r[10]:+6.2f}")
    if a.csv:
        np.savetxt(a.csv, R, delimiter=",", header="t,fx,fy,fz,x,y,z,z_des,indent_mm,height_mm,platform_fz")


if __name__ == "__main__":
    main()
