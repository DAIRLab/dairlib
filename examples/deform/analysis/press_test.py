#!/usr/bin/env python3
"""T-029: scripted EE press into the MPM dough, to measure the dough's
force-indentation response for calibrating the reduced model (yield force,
flow damping).

Runs in place of the C3 controller (run_sim_headless.sh --driver), in
lockstep: on each FRANKA_STATE_SIMULATION_LOCKSTEP message it publishes the
EE position target (TRACKING_TRAJECTORY_ACTOR, same 5-knot format as the
controller) and replies on ELASTOPLASTIC_SC3_DEBUG so the sim continues.
The simulator logs the MPM contact force on each body (MPM_BODY_FORCES).

Motion (EE sphere center), for each press point (x, y) in turn:
  t_move s       straight line to (x, y, top + r + clear)
  1 s            hold, then descend at --speed to (top + r - --depth), or to
                 (--bottom-z + r)
  --hold s       hold at the bottom, then rise at --speed
(top = highest particle once the dough has settled (t >= 1 s); the default
single point is the particle centroid, or --xy.)  --points "x,y;x,y" gives a
press sequence: a scripted baseline (E-044).

Usage (from ~/dairlib):
  examples/deform/run_sim_headless.sh 2000 --lockstep 0.25 --sim-end 30 \
    --lcm-port 7712 --note "E-041 press" \
    --driver "python3 examples/deform/analysis/press_test.py --speed 0.005 --depth 0.02"
"""
import argparse
import os.path as op
import sys

import numpy as np

sys.path.insert(0, op.dirname(op.abspath(__file__)))
import analyze_run  # noqa: F401,E402  (lcmtypes path)
import lcm  # noqa: E402
from dairlib import (lcmt_material_points, lcmt_robot_output,  # noqa: E402
                     lcmt_sampling_c3_debug, lcmt_timestamped_saved_traj,
                     lcmt_saved_traj, lcmt_trajectory_block)

R_EE = 0.0195
EE_START = np.array([0.40, 0.22, 0.26])  # approx. EE at t = 0 (logs)


def block(name, t, pts):
    b = lcmt_trajectory_block()
    b.trajectory_name = name
    b.num_points = len(t)
    b.num_datatypes = 3
    b.time_vec = list(t)
    b.datapoints = [list(pts[:, k]) for k in range(3)]
    b.datatypes = ["double"] * 3
    return b


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--lcm_url", default=None)
    p.add_argument("--speed", type=float, default=0.005, help="[m/s]")
    p.add_argument("--depth", type=float, default=0.02,
                   help="[m] below the initial top")
    p.add_argument("--clear", type=float, default=0.015)
    p.add_argument("--hold", type=float, default=3.0)
    p.add_argument("--t-move", type=float, default=3.0)
    p.add_argument("--xy", type=float, nargs=2, default=None)
    p.add_argument("--points", default=None,
                   help='press sequence "x,y;x,y;..." [m] (default: one at --xy)')
    p.add_argument("--bottom-z", type=float, default=None,
                   help="[m] lowest height of the EE sphere's bottom (overrides --depth)")
    a, _ = p.parse_known_args()
    lc = lcm.LCM(a.lcm_url) if a.lcm_url else lcm.LCM()
    st = {"top": None, "xy": None}

    def on_points(ch, data):
        if st["top"] is not None:
            return
        m = lcmt_material_points.decode(data)
        P = np.array(m.points)
        P = P if P.shape[0] == 3 else P.T
        if m.utime < 1e6:  # wait until the dough has settled
            return
        st["top"] = P[2].max()
        st["xy"] = np.array(a.xy) if a.xy else P[:2].mean(axis=1)
        print(f"press_test: top {st['top']:.4f} m, xy {np.round(st['xy'], 4)}",
              flush=True)

    def waypoints():
        """(time, EE center) knots of the whole motion, built once the dough
        top is known; linear interpolation in between."""
        if a.points:
            xys = [np.array([float(v) for v in q.split(",")])
                   for q in a.points.split(";")]
        else:
            xys = [st["xy"]]
        z_above = st["top"] + R_EE + a.clear
        z_bottom = (a.bottom_z + R_EE if a.bottom_z is not None
                    else st["top"] + R_EE - a.depth)
        travel = (z_above - z_bottom) / a.speed
        k = [(0.0, EE_START.copy())]
        t = a.t_move
        for xy in xys:
            above = np.r_[xy, z_above]
            k.append((t, above)); t += 1.0
            k.append((t, above)); t += travel
            k.append((t, np.r_[xy, z_bottom])); t += a.hold
            k.append((t, np.r_[xy, z_bottom])); t += travel
            k.append((t, above)); t += a.t_move
        return k

    def path(t):
        if st["top"] is None:
            return EE_START.copy()
        if st.get("k") is None:
            st["k"] = waypoints()
            print("press_test: knots", [(round(tk, 2), np.round(q, 4).tolist())
                                        for tk, q in st["k"]], flush=True)
        k = st["k"]
        for (t0, q0), (t1, q1) in zip(k[:-1], k[1:]):
            if t < t1:
                return q0 + max(t - t0, 0) / (t1 - t0) * (q1 - q0)
        return k[-1][1]

    def on_state(ch, data):
        m = lcmt_robot_output.decode(data)
        t0 = m.utime * 1e-6
        ts = t0 + 0.05 * np.arange(5)
        pts = np.array([path(t) for t in ts])
        msg = lcmt_timestamped_saved_traj()
        msg.utime = m.utime
        sv = lcmt_saved_traj()
        sv.num_trajectories = 2
        sv.trajectory_names = ["end_effector_force_target",
                               "end_effector_position_target"]
        sv.trajectories = [block("end_effector_force_target", ts,
                                 np.zeros((5, 3))),
                           block("end_effector_position_target", ts, pts)]
        msg.saved_traj = sv
        lc.publish("TRACKING_TRAJECTORY_ACTOR", msg.encode())
        dbg = lcmt_sampling_c3_debug()
        dbg.utime = m.utime
        lc.publish("ELASTOPLASTIC_SC3_DEBUG", dbg.encode())

    lc.subscribe("MPM_POINT_POSITIONS", on_points)
    lc.subscribe("FRANKA_STATE_SIMULATION_LOCKSTEP", on_state)
    while True:
        lc.handle()


if __name__ == "__main__":
    main()
