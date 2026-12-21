#!/usr/bin/env python3
"""T-029: scripted EE press into the MPM dough, to measure the dough's
force-indentation response for calibrating the reduced model (yield force,
flow damping).

Runs in place of the C3 controller (run_sim_headless.sh --driver), in
lockstep: on each FRANKA_STATE_SIMULATION_LOCKSTEP message it publishes the
EE position target (TRACKING_TRAJECTORY_ACTOR, same 5-knot format as the
controller) and replies on ELASTOPLASTIC_SC3_DEBUG so the sim continues.
The simulator logs the MPM contact force on each body (MPM_BODY_FORCES).

Motion (EE sphere center):
  0 - t_move     straight line from the EE start to (x, y, top + r + clear)
  t_move + 1 s   hold, then descend at --speed to (top + r - --depth)
  --hold s       hold at the bottom, then rise at --speed and hold 1 s
(top = highest particle at the first MPM message; x, y = particle centroid
unless --xy is given.)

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

    def path(t):
        if st["top"] is None:
            return EE_START.copy()
        above = np.r_[st["xy"], st["top"] + R_EE + a.clear]
        bottom = np.r_[st["xy"], st["top"] + R_EE - a.depth]
        travel = (above[2] - bottom[2]) / a.speed
        t1 = a.t_move; t2 = t1 + 1.0; t3 = t2 + travel; t4 = t3 + a.hold
        t5 = t4 + travel
        if t < t1:
            s = t / t1
            return (1 - s) * EE_START + s * above
        if t < t2:
            return above
        if t < t3:
            return above + (t - t2) / travel * (bottom - above)
        if t < t4:
            return bottom
        if t < t5:
            return bottom + (t - t4) / travel * (above - bottom)
        return above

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
