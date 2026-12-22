#!/usr/bin/env python3
"""T-057 study: dough ahead of a pushing sphere is compressed, not only the
part the sphere sweeps.  Predicts whole push strokes as

  imprint, then every particle ahead of the sphere moves forward by
  D(l) exp(-s / L),  D(l) = D max(0, 1 - (l / W)^2)

with D the push depth, s the distance ahead of the sphere's front and l the
sideways distance from its path.  Calibration: scripted horizontal rim strokes
(E-183, 0 and 30 deg).  Test: SC3's own sideways C3-mode segments after 5 s.

Result (Dec 22): it ranks the calibration strokes better (0.88 vs 0.78 for
imprint only) but SC3's pushes worse (0.68 at best vs 0.76), so it is not used.
The slide rule gets the mean gain of the strokes right (-0.95 vs -0.86 mm^2).

Usage: push_flow_study.py --strokes <run> [...] --sc3 <run> [...]
"""
import argparse

from scipy.stats import spearmanr

import shape_metrics as sm
from skin_cost_study import (R_EE, at, glob, imprint, lcm,
                             lcmt_material_points, lcmt_sampling_c3_debug, mp,
                             np, op, re, sd, slide, sr)
from dairlib import lcmt_c3_state

L_ = (0.01, 0.02, 0.03, 0.045)
W_ = (0.02, 0.03, 0.045)


def ahead(P, E, L, W, r=R_EE):
    e = E[-1] - E[0]
    h = np.r_[e[:2], 0] / np.linalg.norm(e[:2])
    q = P - E[-1]
    s = q @ h
    f2 = r * r - ((q ** 2).sum(1) - s ** 2)
    k = (f2 > 0) & (s > -np.linalg.norm(e))
    D = max(0, (np.sqrt(f2[k]) - s[k]).max()) if k.any() else 0
    if D <= 0:
        return P, 0
    l = q[:, 0] * h[1] - q[:, 1] * h[0]
    start = E[-1] @ h + r - D  # where the sphere's front met the dough
    gap = np.maximum(P @ h - start, 0)
    amount = D * np.clip(1 - (l / W) ** 2, 0, None) * np.exp(-gap / L)
    amount[(P @ h) < start - 0.002] = 0
    return imprint(P + amount[:, None] * h, E), D


def preds(P, E, t2, b):
    out = [t2(imprint(P, E)) - b, t2(imprint(slide(P, E), E)) - b]
    out += [t2(ahead(P, E, L, W)[0]) - b for L in L_ for W in W_]
    return out


NAMES = ["imprint only", "slide rule (now)"] + [
    f"flow L {1e3*L:.0f} W {1e3*W:.0f} mm" for L in L_ for W in W_]


def target_of(name):
    return sd.MeshTarget(sd.load_obj(op.join(sr.TARGET_DIR, name + ".obj")))


def strokes(d):
    tx = open(op.join(d, "proc_sampling_c3.txt")).read()
    al = np.radians(float(re.search(r"strokes at (\d+) deg", open(op.join(d, "run_info.txt")).read()).group(1)))
    S = [(float(a), float(b), int(f), np.array([float(v) for v in e.split(",")])) for a, b, f, e in re.findall(
        r"rim stroke \d+ from t ([\d.]+) to ([\d.]+): face (\d+), end \[(.*?)\]", tx)]
    F = [P for _, P in sm.particle_frames(glob.glob(op.join(d, "simlog-*"))[0], [S[0][0]] + [s[1] for s in S])]
    T = target_of("box_flat75_x3")
    t2 = lambda P: 1e6 * T.particle_distance(P)
    rows = []
    for s, P, P1 in zip(S, F, F[1:]):
        n = np.array([np.cos(np.radians(s[2])), np.sin(np.radians(s[2])), 0]).round()
        E = np.linspace(s[3] + .045 * (n * np.cos(al) + np.array([0, 0, np.sin(al)])), s[3], 8)
        b = t2(P)
        rows.append([t2(P1) - b, *preds(P, E, t2, b)])
    return rows


def sc3(d):
    _, _, config, _, _ = sr.describe(d)
    T = target_of(sr.TARGETS[re.sub(r"_(surf|nv).*", "", config)])
    t2 = lambda P: 1e6 * T.particle_distance(P)
    mode, times, frames, ee = {}, [], [], {}
    for e in lcm.EventLog(glob.glob(op.join(d, "simlog-*"))[0], "r"):
        if e.channel == "ELASTOPLASTIC_SC3_DEBUG":
            m = lcmt_sampling_c3_debug.decode(e.data)
            mode[m.utime * 1e-6] = m.is_c3_mode
        elif e.channel == "C3_ACTUAL":
            m = lcmt_c3_state.decode(e.data)
            ee[m.utime * 1e-6] = np.array(m.state[:3])
        elif e.channel == "MPM_POINT_POSITIONS":
            m = lcmt_material_points.decode(e.data)
            times.append(m.utime * 1e-6)
            frames.append(np.array(m.points, float))
    times, te = np.array(times), np.array(sorted(ee))
    X = [ee[t] for t in te]
    rows, a = [], None
    U = sorted(mode)
    for u, v in zip(U, U[1:]):
        if mode[u] and a is None:
            a = u
        if a is not None and not mode[v]:
            A, B = at(te, X, a), at(te, X, v)
            e = B - A
            if a > 5 and v <= times[-1] and np.linalg.norm(e[:2]) > 5e-3 and abs(e[2]) < 0.5 * np.linalg.norm(e):
                P, P1 = at(times, frames, a), at(times, frames, v)
                b = t2(P)
                E = np.array([at(te, X, t) for t in np.linspace(a, v, 8)])
                rows.append([t2(P1) - b, *preds(P, E, t2, b)])
            a = None
    return rows


def report(label, A):
    y = A[:, 0]
    print(f"\n{label}: {len(A)} strokes, true mean {y.mean():.2f}")
    for i, n in enumerate(NAMES):
        p = A[:, 1 + i]
        print(f"  {n:22} mean {p.mean():6.2f}  rms error {((p-y)**2).mean()**.5:5.2f}  rank corr {spearmanr(p, y).statistic:5.2f}")


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--strokes", nargs="+")
    ap.add_argument("--sc3", nargs="+")
    a = ap.parse_args()
    with mp.Pool(12) as pool:
        r1 = pool.map_async(strokes, a.strokes, chunksize=1)
        r2 = pool.map_async(sc3, a.sc3, chunksize=1)
        report("calibration: scripted strokes", np.array([r for v in r1.get() for r in v]))
        report("test: SC3 pushes after 5 s", np.array([r for v in r2.get() for r in v]))


if __name__ == "__main__":
    main()
