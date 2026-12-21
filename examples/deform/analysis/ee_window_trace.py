#!/usr/bin/env python3
# Usage: ee_window_trace.py <run_dir> [window_s]  (T-040: EE contact fraction, force, x position, dough x-range per window)
"""EE position, mode, and dough particle x-range per window of a run."""
import sys, os.path as op, glob, numpy as np
sys.path.insert(0, '/home/bibit/dairlib/bazel-bin/lcmtypes')
import lcm
sys.path.insert(0, '/home/bibit/dairlib/examples/deform/analysis')
from press_analysis import decode_scope, body_ids
from dairlib import lcmt_c3_state, lcmt_sampling_c3_debug, lcmt_material_points
run = sys.argv[1]; win = float(sys.argv[2]) if len(sys.argv) > 2 else 10
log = lcm.EventLog(glob.glob(op.join(run, 'simlog-*'))[0], 'r')
ee, mode, parts, frc = [], {}, [], []
ids = body_ids(run); eeb = [ids[n] for n in ('end_effector_tip','end_effector_peg','end_effector_flange') if n in ids]
for e in log:
    if e.channel == 'C3_ACTUAL':
        m = lcmt_c3_state.decode(e.data); ee.append((m.utime*1e-6, *m.state[:3]))
    elif e.channel == 'ELASTOPLASTIC_SC3_DEBUG':
        m = lcmt_sampling_c3_debug.decode(e.data); mode[round(m.utime*1e-6, 2)] = m.is_c3_mode
    elif e.channel == 'MPM_BODY_FORCES':
        ut, F = decode_scope(e.data); f = F[eeb].sum(0); frc.append((ut*1e-6, *f))
    elif e.channel == 'MPM_POINT_POSITIONS':
        m = lcmt_material_points.decode(e.data)
        P = np.array(m.points, float)
        if P.ndim == 1: P = P.reshape(-1, 3)
        if P.shape[0] == 3 and P.shape[1] != 3: P = P.T
        parts.append((m.utime*1e-6, P[:, 0].min(), P[:, 0].max(), P[:, 0].mean(), P[:, 2].max()))
ee = np.array(ee); parts = np.array(parts); frc = np.array(frc)
T = ee[-1, 0]
for t0 in np.arange(0, T, win):
    s = (ee[:, 0] >= t0) & (ee[:, 0] < t0 + win)
    p = parts[(parts[:, 0] >= t0) & (parts[:, 0] < t0 + win)]
    x = ee[s]
    # where is the EE relative to the dough: west side (x < dough xmin), east, or above
    xmin, xmax = p[:, 1].mean(), p[:, 2].mean()
    west = np.mean(x[:, 1] < xmin + 0.005); east = np.mean(x[:, 1] > xmax - 0.005)
    low = np.mean(x[:, 3] < p[:, 4].mean())
    f = frc[(frc[:, 0] >= t0) & (frc[:, 0] < t0 + win)]
    con = np.linalg.norm(f[:, 1:], axis=1) > 0.2
    fx = f[con, 1]
    fstr = f'contact {con.mean():.2f} Fx+ {np.mean(fx > 0.2) if len(fx) else 0:.2f} Fx- {np.mean(fx < -0.2) if len(fx) else 0:.2f} |F| {np.linalg.norm(f[con,1:],axis=1).mean() if con.any() else 0:.2f}'
    c3 = np.mean([v for k, v in mode.items() if t0 <= k < t0 + win])
    print(f"{t0:5.0f}-{t0+win:<4.0f} c3 {c3:.2f} {fstr}  EE x {100*x[:,1].mean():5.1f} z {100*x[:,3].mean():5.1f}  dough x [{100*xmin:.1f},{100*xmax:.1f}] mean {100*p[:,3].mean():.2f} top {100*p[:,4].mean():.1f}")
