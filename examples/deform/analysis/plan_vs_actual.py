#!/usr/bin/env python3
"""Plan vs. actual motion per control step in C3 mode (T-027 diagnostic).

For each lockstep plan (C3_DEBUG_CURR, c3::lcmt_output) while in C3 mode,
compares the plan's predicted change over one control step (0.25 s = the
5-knot horizon at dt 0.05) with what the next plan's initial state shows:
EE z, and the z of the 4 top nodes (indices 0-3).  Prints medians over C3
steps where the plan's EE contact force exceeds --fmin, so a model that is
too stiff (dough moves more than planned) or too soft (EE stopped short)
shows up as a bias.

Usage (from ~/dairlib): python3 examples/deform/analysis/plan_vs_actual.py <run dirs> [--fmin 0.3]
"""
import argparse, glob, os.path as op, sys
import numpy as np
sys.path.insert(0, op.dirname(op.abspath(__file__)))
import analyze_run  # noqa: F401 (lcmtypes path)
import lcm
from dairlib import lcmt_c3_forces, lcmt_sampling_c3_debug
from c3_replay import decode_c3_output


def run(d, fmin):
    log = sorted(glob.glob(op.join(d, "simlog-*")))[0]
    plans, forces, mode = {}, {}, {}
    for e in lcm.EventLog(log, "r"):
        if e.channel == "C3_DEBUG_CURR":
            m = decode_c3_output(e.data); plans[m["utime"]] = m["x"]
        elif e.channel == "C3_FORCES_CURR":
            m = lcmt_c3_forces.decode(e.data)
            f = np.array([x.contact_force for x in m.forces[:4]])
            forces[m.utime] = float(-f.sum(0)[2]) if len(f) else 0.0
        elif e.channel == "ELASTOPLASTIC_SC3_DEBUG":
            m = lcmt_sampling_c3_debug.decode(e.data); mode[m.utime] = m.is_c3_mode
    ts = sorted(plans)
    rows = []
    for a, b in zip(ts[:-1], ts[1:]):
        if not mode.get(a, False):
            continue
        x0, x1 = plans[a], plans[b]
        pe = x0[2, -1] - x0[2, 0]; ae = x1[2, 0] - x0[2, 0]
        pn = x0[[5, 8, 11, 14], -1] - x0[[5, 8, 11, 14], 0]
        an = x1[[5, 8, 11, 14], 0] - x0[[5, 8, 11, 14], 0]
        fz = forces.get(a, 0.0)
        rows.append((fz, pe, ae, pn.min(), an.min(), x0.shape[1]))
    r = np.array(rows)
    if len(r) == 0:
        print(d, "no C3 steps"); return
    push = r[np.abs(r[:, 0]) > fmin]
    print(f"{op.basename(d)}: {len(r)} C3 steps, knots/plan {int(r[0,5])}, |Fz| > {fmin} N in {len(push)}")
    for name, s in (("all C3", r), ("pushing", push)):
        if len(s) == 0: continue
        print(f"  {name:8} median Fz {np.median(s[:,0]):+.2f} N | EE dz plan {np.median(s[:,1])*1e3:+.1f} actual {np.median(s[:,2])*1e3:+.1f} mm "
              f"| lowest top-node dz plan {np.median(s[:,3])*1e3:+.1f} actual {np.median(s[:,4])*1e3:+.1f} mm "
              f"| sum top-node dz plan {s[:,3].sum()*1e3:+.0f} actual {s[:,4].sum()*1e3:+.0f} mm")


if __name__ == "__main__":
    p = argparse.ArgumentParser(); p.add_argument("runs", nargs="+"); p.add_argument("--fmin", type=float, default=0.3)
    a = p.parse_args()
    for d in a.runs:
        run(d, a.fmin)
