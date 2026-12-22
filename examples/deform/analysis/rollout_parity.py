#!/usr/bin/env python3
"""T-063: do the controller's rollouts match a Python rollout of the same LCS?

Replays logged C3-mode states with diagnostics on, dumps the current location's
LCS, and repeats the winning stroke at that location in Python: PD tracking,
exact LCP, p's yield force following the contact area along the stroke
(WithDentYield).  Prints the largest hex node motion of both.  The controller
rolls out at a 4x finer step, so expect agreement to about 10%.
Usage: rollout_parity.py <run> --config <c3 params> --times 1.75 ... [--port N]
"""
import argparse
import os
import subprocess
import sys
import tempfile

import lcs_lcp as lc
from node_motion_study import contact_area, lemke, load_run, np, op, re

KP, KD, N, PRESSURE = 2000.0, 200.0, 5, 1800.0


def rollout(L, P, ref_end, force, area=True, first_only=False):
    x, nq, ni = L["x0"].copy(), len(L["x0"]) // 2, int(L["n_internal"])
    x0, dt = x.copy(), float(L["dt"])
    step = (ref_end - x0[:3]) / N
    ref = [x0[:3] + k * step for k in range(N + 1)]
    h = step / np.linalg.norm(step)
    first = len(L["c"]) - 3 * ni
    joints = range(ni - 4, ni)
    along = sum(abs(L["E"][first + ni + 2 * j][nq + 27:nq + 30] @ h /
                    np.linalg.norm(L["E"][first + ni + 2 * j][nq + 27:nq + 30])) for j in joints)
    for k in range(N):
        M = dict(L, c=L["c"].copy())
        if area:
            f = max(0.05, PRESSURE * contact_area(P, ref[1 if first_only else k + 1], h))
            for j in joints:
                M["c"][first + j] = -L["F"][first + j, first + ni + 2 * j] * f / along
        v = x0[nq:nq + 3] if k == 0 else step / dt
        u = KP * (ref[k] - x[:3]) + KD * (v - x[nq:nq + 3]) + force
        x, _, _ = lc.step(M, x, u)
    return 1e3 * np.linalg.norm((x - x0)[3:27].reshape(8, 3), axis=1).max(), x[:3]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("run")
    ap.add_argument("--config", required=True)
    ap.add_argument("--times", nargs="+", required=True)
    ap.add_argument("--port", default="7721")
    a = ap.parse_args()
    lc.lemke = lemke
    here = op.dirname(op.abspath(__file__))
    with tempfile.TemporaryDirectory() as d:
        subprocess.run([sys.executable, op.join(here, "c3_replay.py"), a.run, "--times", *a.times, "--c3-params",
                        a.config, "--port", a.port, "--controller-log", d + "/log"], check=True,
                       stdout=subprocess.DEVNULL, env=dict(os.environ, DEFORM_T039_DIAG="1", DEFORM_LCS_DUMP_DIR=d))
        log = [l for l in open(d + "/log") if "T-057 diag: sample 0 " in l]
        _, times, frames, _, _ = load_run(a.run)
        num = r"\s+(\S+)\s+(\S+)\s+(\S+)"
        for k in range(len([f for f in os.listdir(d) if f.startswith("lcs_")])):
            L = lc.load(f"{d}/lcs_{k}.txt")
            for l in log:
                ee = np.array(re.search(r" ee" + num, l).groups(), float)
                m = re.search(r" force" + num + r" ref end" + num, l)
                if m is None or np.abs(ee - L["x0"][:3]).max() > 1e-5:
                    continue
                g = np.array(m.groups(), float)
                # the frame that belongs to the state (nodes are extracted from it)
                t = float(sorted(a.times, key=float)[min(k, len(a.times) - 1)])
                P = frames[max(np.searchsorted(times, t + 1e-3) - 1, 0)]
                r = [rollout(L, P, g[3:], g[:3], *q)[0] for q in ((True, False), (True, True), (False, False))]
                print(f"plan {k} t {t:5.2f} stroke {np.round(1e3 * (g[3:] - ee), 1)} mm, {np.linalg.norm(g[:3]):.1f} N: "
                      f"node motion [mm] controller {float(l.split('node motion')[1].split()[0]):.2f} | python: area "
                      f"yield per knot {r[0]:.2f}, first knot's yield only {r[1]:.2f}, constant yield {r[2]:.2f}", flush=True)


if __name__ == "__main__":
    main()
