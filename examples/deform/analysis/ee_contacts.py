#!/usr/bin/env python3
"""Usage: ee_contacts.py <run_dir>: every MPM_BODY_FORCES sample with EE force > 0.3 N, with the EE position, its height above the dough bottom, and side/top (T-040)."""
import sys, glob, os.path as op, numpy as np
sys.path.insert(0, '/home/bibit/dairlib/bazel-bin/lcmtypes'); sys.path.insert(0, '/home/bibit/dairlib/examples/deform/analysis')
import lcm
from dairlib import lcmt_c3_state, lcmt_material_points
from press_analysis import decode_scope, body_ids
run = sys.argv[1]
ids = body_ids(run); eeb = [ids[n] for n in ('end_effector_tip','end_effector_peg','end_effector_flange') if n in ids]
ee = {}; out = []; zb = None
for e in lcm.EventLog(glob.glob(op.join(run, 'simlog-*'))[0], 'r'):
    if e.channel == 'C3_ACTUAL':
        m = lcmt_c3_state.decode(e.data); ee[round(m.utime*1e-6, 2)] = m.state[:3]
    elif e.channel == 'MPM_POINT_POSITIONS' and zb is None:
        m = lcmt_material_points.decode(e.data)
        if m.utime > 1e6:
            P = np.array(m.points, float); P = P if P.shape[0] == 3 else P.T; zb = P[2].min(); zt = P[2].max()
    elif e.channel == 'MPM_BODY_FORCES':
        ut, F = decode_scope(e.data); f = F[eeb].sum(0)
        t = round(ut*1e-6, 2)
        if np.linalg.norm(f) > 0.3 and ee:
            ks = np.array(list(ee.keys())); k = ks[np.argmin(abs(ks - t))]
            out.append((t, *ee[k], *f))
print(f"dough bottom {100*zb:.2f} top {100*zt:.2f} cm")
for r in out:
    t, x, y, z, fx, fy, fz = r
    kind = 'side' if abs(fz) < np.hypot(fx, fy) else 'top'
    print(f"t {t:6.2f} EE ({100*x:.1f},{100*y:.1f},{100*z:.1f}) h_above_bottom {100*(z-zb):.1f} cm  F ({fx:.2f},{fy:.2f},{fz:.2f}) {kind}")
