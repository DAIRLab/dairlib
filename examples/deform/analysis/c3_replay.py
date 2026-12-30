#!/usr/bin/env python3
"""T-021: replay a logged run's controller inputs into a fresh controller
(possibly with other parameters) and record what C3 plans at each state.

The controller (bazel-bin/examples/deform/franka_deform_controller, --lockstep)
computes one plan per FRANKA_STATE_SIMULATION_LOCKSTEP message, using the
latest MPM_POINT_POSITIONS.  This script starts it on a spare LCM port, then
for each requested lockstep time publishes the logged particles and robot
state, waits for the plan, and prints a summary of the C3 solve at the current
EE location (C3_DEBUG_CURR, C3_FORCES_CURR):
  F_ee   planned EE-dough contact force [N] (max over the horizon)
  u      planned EE force input at knot 0 [N] (u_z ~ 0.6 N holds up the EE)
  stick  number of plastic joints whose slide variable is 0 at every knot
  dz     planned EE displacement over the horizon [mm]
  wall   time from the state to the plan [s] (depends on the machine's load; the
         first one includes the start-up)
The states are the logged closed-loop ones, so the replay is open loop: it
answers "what would C3 plan here with these settings", not how a run would
go.  The controller's own mode logic still runs but does not matter here.

Usage (from ~/dairlib, nothing else on the port):
  python3 examples/deform/analysis/c3_replay.py <run_dir> --times 14 36.25 \
      [--c3-params examples/deform/parameters/<set>/deform_controller_params.yaml]
      [--port 7720] [--seed 20] [--every 0.25 --t0 10 --t1 20]
"""

import argparse
import os
import os.path as op
import signal
import struct
import subprocess
import sys
import time

import numpy as np

sys.path.insert(0, op.dirname(op.abspath(__file__)))
import analyze_run  # noqa: E402  (sets the lcmtypes path)
import lcm  # noqa: E402
from dairlib import (lcmt_c3_forces, lcmt_robot_output,  # noqa: E402
                     lcmt_timestamped_saved_traj)

DAIR = analyze_run.DAIR_PATH
STATE_CH = "FRANKA_STATE_SIMULATION_LOCKSTEP"
POINTS_CH = "MPM_POINT_POSITIONS"


def decode_c3_output(b):
    """c3::lcmt_output (lcmtypes/lcmt_output.lcm in the c3 repo)."""
    def arr(off, r, c):
        v = np.frombuffer(b, dtype=">f4", count=r * c, offset=off)
        return v.reshape(r, c).astype(float), off + 4 * r * c
    off = 8
    utime, = struct.unpack_from(">q", b, off); off += 8
    npnt, nx, nl, nli, nu = struct.unpack_from(">5i", b, off); off += 20
    _, off = arr(off, 1, npnt)
    x, off = arr(off, nx, npnt)
    lam, off = arr(off, nl, npnt)
    lam_int, off = arr(off, nli, npnt)
    u, off = arr(off, nu, npnt)
    return dict(utime=utime, x=x, lam=lam, lam_int=lam_int, u=u)


def load_inputs(log_path):
    """Lockstep robot states (utime -> raw msg) and particle messages."""
    states, points = {}, []
    for e in lcm.EventLog(log_path, "r"):
        if e.channel == STATE_CH:
            states[lcmt_robot_output.decode(e.data).utime] = e.data
        elif e.channel == POINTS_CH:
            points.append((e.timestamp, e.data))
    return states, points


def main():
    # Run the cleanup below when stopped by `timeout` or a closed tmux window, too.
    for s in (signal.SIGTERM, signal.SIGHUP):
        signal.signal(s, lambda *_: sys.exit(1))
    p = argparse.ArgumentParser()
    p.add_argument("run")
    p.add_argument("--times", type=float, nargs="*", default=[])
    p.add_argument("--t0", type=float)
    p.add_argument("--t1", type=float)
    p.add_argument("--every", type=float, default=0.25)
    p.add_argument("--c3-params")
    p.add_argument("--port", type=int, default=7720)
    p.add_argument("--seed", type=int, default=20)
    p.add_argument("--timeout", type=float, default=60)
    p.add_argument("--controller-log", help="file for the controller output")
    p.add_argument("--dump", help="directory for one .npz of the C3 solution "
                   "(x, lam, lam_int, u over the horizon) and of the costs "
                   "and locations of all samples, per time")
    args = p.parse_args()

    log_path = analyze_run.find_log(args.run)
    states, _ = load_inputs(log_path)
    # Particle message preceding each lockstep state, by log order.
    order, last_pts = [], None
    for e in lcm.EventLog(log_path, "r"):
        if e.channel == POINTS_CH:
            last_pts = e.data
        elif e.channel == STATE_CH:
            order.append((lcmt_robot_output.decode(e.data).utime, last_pts))
    pts_before = dict(order)
    utimes = sorted(states)
    want = list(args.times)
    if args.t0 is not None:
        want += list(np.arange(args.t0, args.t1 + 1e-9, args.every))
    picks = sorted({min(utimes, key=lambda u: abs(u * 1e-6 - t)) for t in want})

    url = f"udpm://239.255.76.67:{args.port}?ttl=0"
    cmd = [op.join(DAIR, "bazel-bin/examples/deform/franka_deform_controller"),
           "--is_simulation=true", f"--lcm_url={url}", "--lockstep",
           f"--seed={args.seed}"]
    if args.c3_params:
        cmd.append(f"--controller_params={args.c3_params}")
    lc = lcm.LCM(url)
    got = {}

    def on_debug(ch, data):
        m = decode_c3_output(data)
        got.setdefault(m["utime"], {})["debug"] = m

    def on_forces(ch, data):
        m = lcmt_c3_forces.decode(data)
        f = np.array([x.contact_force for x in m.forces[:4]])
        got.setdefault(m.utime, {})["F_ee"] = float(np.linalg.norm(f.sum(0)))

    def on_samples(key):
        def f(ch, data):
            m = lcmt_timestamped_saved_traj.decode(data)
            got.setdefault(m.utime, {})[key] = np.array(
                [t.datapoints for t in m.saved_traj.trajectories], dtype=object)
        return f

    lc.subscribe("SAMPLE_COSTS", on_samples("costs"))
    lc.subscribe("SAMPLE_LOCATIONS", on_samples("samples"))
    lc.subscribe("C3_DEBUG_CURR", on_debug)
    lc.subscribe("C3_FORCES_CURR", on_forces)
    out = open(args.controller_log, "w") if args.controller_log else \
        subprocess.DEVNULL
    proc = subprocess.Popen(cmd, cwd=DAIR, stdout=out, stderr=out,
                            preexec_fn=os.setsid)
    try:
        # The controller starts once it has seen two particle messages.
        first = pts_before[picks[0]]
        for _ in range(20):
            lc.publish(POINTS_CH, first)
            time.sleep(0.25)
        print(f"{'t':>6} {'F_ee':>5} {'u_x':>6} {'u_y':>6} {'u_z':>6} "
              f"{'stick':>5} {'dz_mm':>6} {'ee':>22} {'wall':>6}")
        for ut in picks:
            if pts_before[ut] is not None:
                lc.publish(POINTS_CH, pts_before[ut])
                lc.handle_timeout(50)
            lc.publish(STATE_CH, states[ut])
            sent = time.time()
            deadline = sent + args.timeout
            # Plans are stamped at the state time (fixed solve time 0).
            # (stamps can differ from the state's by float truncation: 1 us)
            def match():
                for k, v in got.items():
                    if abs(k - ut) <= 2000 and "debug" in v and "F_ee" in v:
                        return v
                return None
            resend = time.time() + 5
            while time.time() < deadline and match() is None:
                lc.handle_timeout(100)
                if not got and time.time() > resend:
                    # Still starting up (busy machine): it missed them all.
                    for _ in range(3):
                        lc.publish(POINTS_CH, first)
                        time.sleep(0.05)
                    lc.publish(STATE_CH, states[ut])
                    resend = time.time() + 5
            r = match() or {}
            wall = time.time() - sent
            if args.controller_log:  # shares its file offset with the controller
                out.write(f"REPLAY t {ut * 1e-6:.3f}\n")
                out.flush()
            if "debug" not in r:
                print(f"{ut * 1e-6:6.2f}  (no plan within {args.timeout} s; "
                      f"plans seen at {sorted(got)[-3:]})")
                continue
            d = r["debug"]
            for _ in range(20):  # the sample messages may arrive just after
                if "costs" in r and "samples" in r:
                    break
                lc.handle_timeout(50)
            if args.dump:
                os.makedirs(args.dump, exist_ok=True)
                np.savez(op.join(args.dump, f"t{ut * 1e-6:07.2f}.npz"),
                         x=d["x"], lam=d["lam"], lam_int=d["lam_int"], u=d["u"],
                         **{k: r[k].astype(float) for k in ("costs", "samples")
                            if k in r})
            n = d["lam_int"].shape[0] // 3
            stick = int(np.sum(np.all(np.abs(d["lam_int"][:n]) < 1e-6, axis=1)))
            ee = d["x"][:3, 0]
            dz = 1e3 * (d["x"][2, -1] - d["x"][2, 0])
            u = d["u"][:, 0]
            print(f"{ut * 1e-6:6.2f} {r.get('F_ee', float('nan')):5.2f} "
                  f"{u[0]:6.2f} {u[1]:6.2f} {u[2]:6.2f} {stick:5d} {dz:6.2f} "
                  f"{np.array2string(ee, precision=3):>22} {wall:6.3f}")
    finally:
        os.killpg(proc.pid, signal.SIGINT)
        try:
            proc.wait(5)
        except subprocess.TimeoutExpired:
            os.killpg(proc.pid, signal.SIGKILL)


if __name__ == "__main__":
    main()
