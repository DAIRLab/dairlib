#!/usr/bin/env python3
"""analyze.py <run_dir> [...] [--timeline]: block_ramp trial metrics.

Per run (first 10 s after C3's first plan):
  pos_err  final cube position error to the goal (m)
  min_err  smallest position error reached
  t_succ   first time the cube was within 2 cm and 0.1 rad of the goal (the
           controller's success thresholds); '-' if never
  hold     fraction of the last 2 s spent within success thresholds
  rot      final orientation error (deg); tilt = max roll/pitch (deg)
  contact  fraction of solves with the EE ball within 3 mm of the cube
  ee_min_z lowest EE ball center (m)
  lam_ee   mean planned stage-0 EE-cube normal-ish force (sum of 4 rays, N)
  lam_ramp mean planned stage-0 cube-ramp force (sum of rays, N)
  u        mean |u0| (N)
"""
import sys

import numpy as np
import yaml
from scipy.spatial.transform import Rotation

HERE = '/home/ericcui/dairlib/examples/sampling_c3/block_ramp/test'
POS_TOL, ROT_TOL = 0.02, 0.1


def quat_wxyz_to_rot(q):
    return Rotation.from_quat(np.c_[q[:, 1:4], q[:, 0]])


def ee_cube_gap(ee, quat, pos):
    R = quat_wxyz_to_rot(quat)
    local = R.inv().apply(ee - pos)
    out = np.maximum(np.abs(local) - 0.03, 0)
    return np.linalg.norm(out, axis=1) - 0.01 - 0.0195


def load(run):
    d = dict(np.load(f'{run}/run.npz'))
    # A trial killed mid-message can leave the per-solve series one short.
    n = min(len(d[k]) for k in ('act_t', 'act', 'plan_lam', 'plan_u',
                                'plan_x'))
    for k in ('act_t', 'act', 'plan_t', 'plan_lam', 'plan_u', 'plan_x'):
        d[k] = d[k][:n]
    stage = open(f'{run}/stage').read().strip()
    st = yaml.safe_load(open(f'{HERE}/stages/{stage}/stage.yaml'))
    d['goal_quat'] = np.array(st.get('goal_quat_wxyz', [1.0, 0, 0, 0]))
    d['duration'] = st.get('duration')
    return d, stage, np.array(st['goal'])


def metrics(run, dur=None):
    d, stage, goal = load(run)
    t0 = d['plan_t'][0]
    dur = dur or d['duration'] or (15.0 if stage.startswith('c') else 10.0)
    m = (d['act_t'] >= t0) & (d['act_t'] <= t0 + dur)
    t = d['act_t'][m] - t0
    a = d['act'][m]
    ee, quat, pos = a[:, 0:3], a[:, 3:7], a[:, 7:10]
    perr = np.linalg.norm(pos - goal, axis=1)
    R = quat_wxyz_to_rot(quat)
    R_goal = quat_wxyz_to_rot(d['goal_quat'][None, :])
    rerr = (R_goal.inv() * R).magnitude()
    rpy = R.as_euler('xyz')
    ok = (perr < POS_TOL) & (rerr < ROT_TOL)
    gap = ee_cube_gap(ee, quat, pos)
    lam = d['plan_lam'][m][:, :, 0]
    u = d['plan_u'][m][:, :, 0]
    last2 = t > t[-1] - 2
    v = a[:, 10:13]  # EE velocity; jitter = RMS of v minus its 10-solve mean
    sm = np.array([np.convolve(v[:, i], np.ones(10) / 10, 'same')
                   for i in range(3)]).T
    jit = np.sqrt(((v - sm) ** 2).mean(0)) * 1000  # mm/s per axis
    xdev = np.abs(pos[:, 0] - goal[0]).max()
    return dict(
        stage=stage, run='/'.join(run.rstrip('/').split('/')[-2:]),
        pos_err=perr[-1], min_err=perr.min(),
        t_succ=t[ok][0] if ok.any() else np.nan,
        hold=ok[last2].mean(), rot=np.rad2deg(rerr[-1]),
        tilt=np.rad2deg(np.abs(rpy[:, :2]).max()),
        yaw=np.rad2deg(np.unwrap(rpy[:, 2]))[-1],
        max_yaw=np.rad2deg(np.abs(np.unwrap(rpy[:, 2]))).max(),
        contact=(gap < 0.003).mean(), ee_min_z=ee[:, 2].min(),
        lam_ee=lam[:, 0:4].sum(1).mean(), lam_gnd=lam[:, 4:20].sum(1).mean(),
        lam_ramp=lam[:, 20:36].sum(1).mean(),
        u=np.linalg.norm(u, axis=1).mean(), final=pos[-1],
        solves=m.sum(), c3=d['dbg_c3'].mean(), jit=jit, xdev=xdev)


def fmt(r):
    ts = '-' if np.isnan(r['t_succ']) else f"{r['t_succ']:.1f}"
    f = r['final']
    return (f"{r['stage']} {r['run']:<28} err {r['pos_err']*100:5.1f}cm "
            f"min {r['min_err']*100:5.1f} t_succ {ts:>4} hold {r['hold']:.2f} "
            f"rot {r['rot']:5.1f} tilt {r['tilt']:5.1f} yaw {r['yaw']:6.1f} "
            f"maxyaw {r['max_yaw']:5.1f} "
            f"cont {r['contact']:.2f} eez {r['ee_min_z']:.3f} "
            f"lam ee/g/r {r['lam_ee']:5.1f}/{r['lam_gnd']:5.1f}/"
            f"{r['lam_ramp']:5.1f} u {r['u']:4.1f} "
            f"final ({f[0]:.3f},{f[1]:.3f},{f[2]:.3f}) "
            f"jit x/z {r['jit'][0]:4.1f}/{r['jit'][2]:4.1f} "
            f"xdev {r['xdev']*1000:4.1f}mm")


def timeline(run, step=0.5):
    d, stage, goal = load(run)
    t0 = d['plan_t'][0]
    t = d['act_t'] - t0
    a = d['act']
    gap = ee_cube_gap(a[:, 0:3], a[:, 3:7], a[:, 7:10])
    rpy = np.rad2deg(quat_wxyz_to_rot(a[:, 3:7]).as_euler('xyz'))
    print(f'  t    ee(x,y,z)             cube(x,y,z)           rpy          '
          f'gap   u0               lam_ee lam_r  plan_dcube')
    for ts in np.arange(0, min(10, t[-1]) + 1e-9, step):
        i = np.argmin(np.abs(t - ts))
        u = d['plan_u'][i][:, 0]
        lam = d['plan_lam'][i][:, 0]
        px = d['plan_x'][i]
        dc = px[7:10, -1] - px[7:10, 0]
        print(f'{t[i]:5.2f} ({a[i,0]:.3f},{a[i,1]:.3f},{a[i,2]:.3f}) '
              f'({a[i,7]:.3f},{a[i,8]:.3f},{a[i,9]:.3f}) '
              f'({rpy[i,0]:4.0f},{rpy[i,1]:4.0f},{rpy[i,2]:4.0f}) '
              f'{gap[i]*1000:5.1f} ({u[0]:5.1f},{u[1]:5.1f},{u[2]:5.1f}) '
              f'{lam[0:4].sum():5.1f} {lam[20:36].sum():5.1f} '
              f'({dc[0]*1000:4.0f},{dc[1]*1000:4.0f},{dc[2]*1000:4.0f})mm')


if __name__ == '__main__':
    args = [a for a in sys.argv[1:] if not a.startswith('--')]
    for run in args:
        try:
            r = metrics(run)
            print(fmt(r))
            if '--timeline' in sys.argv:
                timeline(run)
        except Exception as e:  # noqa
            print(run, 'ERROR', e)
