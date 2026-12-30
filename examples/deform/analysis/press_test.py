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


def load_mesh(path):
    V, F = [], []
    for line in open(path):
        if line.startswith("v "):
            V.append([float(x) for x in line.split()[1:4]])
        elif line.startswith("f "):
            F.append([int(w.split("/")[0]) - 1 for w in line.split()[1:4]])
    return np.array(V), np.array(F)


def top_height(V, F, xy):
    """Highest point of the mesh surface above xy (nan outside its
    footprint), by barycentric tests on the triangles' xy projections."""
    best = np.nan
    for f in F:
        a, b, c = V[f]
        m = np.array([b[:2] - a[:2], c[:2] - a[:2]]).T
        if abs(np.linalg.det(m)) < 1e-12:
            continue
        u, v = np.linalg.solve(m, xy - a[:2])
        if u >= -1e-9 and v >= -1e-9 and u + v <= 1 + 1e-9:
            z = a[2] + u * (b[2] - a[2]) + v * (c[2] - a[2])
            best = z if np.isnan(best) else max(best, z)
    return best


def sphere_rest_height(points, xy):
    """Lowest center height at which the EE sphere at xy stays above all
    points (3 x N) (nan if none lies within its radius)."""
    d2 = (points[0] - xy[0]) ** 2 + (points[1] - xy[1]) ** 2
    s = d2 < R_EE ** 2
    return (points[2, s] + np.sqrt(R_EE ** 2 - d2[s])).max() if s.any() else np.nan


def top_surface_samples(V, F, step=0.0015):
    """(3 x N) samples of the mesh's top surface on an xy grid."""
    T = V[F]
    a, b, c = T[:, 0], T[:, 1], T[:, 2]
    d = ((b[:, 0] - a[:, 0]) * (c[:, 1] - a[:, 1]) -
         (c[:, 0] - a[:, 0]) * (b[:, 1] - a[:, 1]))
    a, b, c, d = (q[np.abs(d) > 1e-14] for q in (a, b, c, d))
    ax = [np.arange(V[:, k].min() + 1e-5, V[:, k].max(), step) for k in (0, 1)]
    X = np.stack(np.meshgrid(*ax, indexing="ij"), -1).reshape(-1, 1, 2)
    dx, dy = X[..., 0] - a[:, 0], X[..., 1] - a[:, 1]
    u = (dx * (c[:, 1] - a[:, 1]) - (c[:, 0] - a[:, 0]) * dy) / d
    v = ((b[:, 0] - a[:, 0]) * dy - dx * (b[:, 1] - a[:, 1])) / d
    z = a[:, 2] + u * (b[:, 2] - a[:, 2]) + v * (c[:, 2] - a[:, 2])
    z[(u < -1e-9) | (v < -1e-9) | (u + v > 1 + 1e-9)] = -np.inf
    z = z.max(axis=1)
    ok = np.isfinite(z)
    return np.c_[X[ok, 0], z[ok]].T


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
    global R_EE
    p = argparse.ArgumentParser()
    p.add_argument("--lcm_url", default=None)
    p.add_argument("--radius", type=float, default=R_EE,
                   help="of the tip [m]; as run_sim_headless.sh --tool-radius")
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
    p.add_argument("--greedy-mesh", default=None,
                   help="closed-loop greedy baseline: after each press, press "
                        "next where the dough is highest above this target mesh")
    p.add_argument("--springback", type=float, default=0.002)
    p.add_argument("--stop-excess", type=float, default=0.002)
    p.add_argument("--max-presses", type=int, default=20)
    p.add_argument("--travel-speed", type=float, default=None,
                   help="[m/s] greedy: time the lift, travel and descent above "
                        "the dough by this speed instead of --t-move, and wait "
                        "--greedy-hold instead of 1 s before and at the bottom "
                        "of each press (T-042: SC3 repositions at 0.18 m/s, so "
                        "a fair speed comparison needs this)")
    p.add_argument("--greedy-hold", type=float, default=0.25)
    p.add_argument("--tool-floor", action="store_true",
                   help="greedy: press down to where the EE sphere rests on "
                        "the target (concave targets), and rank points by the "
                        "travel from touching the dough to that height")
    p.add_argument("--side-push", default=None,
                   help='"dir_deg,height,depth": approach the dough from outside '
                        'the side face whose outward normal is at dir_deg in xy '
                        '(0 = +x), with the EE center at height [m] above the '
                        'platform-side dough bottom, and push depth [m] past the '
                        'initial face at --speed, hold, retract (T-034 sliding test).  '
                        '"goal,height,extra" (with --greedy-mesh): push toward '
                        'the target center, extra [m] deeper than the distance '
                        'to it (T-068: starts vary)')
    p.add_argument("--side-push-strokes", type=int, default=1)
    p.add_argument("--rim-strokes", type=float, default=None,
                   help="[deg] T-057: once the greedy presses are done, squeeze "
                        "each side of the target box inward at three places. The "
                        "EE sphere ends touching the side face just above the "
                        "platform, and gets there along a line this steep "
                        "(0 = horizontal push, 90 = straight down)")
    p.add_argument("--squeeze-rounds", type=int, default=0,
                   help="T-079, with --greedy-mesh: alternate three horizontal "
                        "strokes against each side in --squeeze-sides with "
                        "three greedy presses, this many times (a bar formed "
                        "against a wall)")
    p.add_argument("--squeeze-sides", type=int, nargs="+", default=[270],
                   help="[deg] outward normals of the target's faces to push on")
    p.add_argument("--knots", default=None,
                   help="T-107: text file with rows t, x, y, z of the EE center, "
                        "followed as they are (told_bend.py)")
    a, _ = p.parse_known_args()
    R_EE = a.radius
    lc = lcm.LCM(a.lcm_url) if a.lcm_url else lcm.LCM()
    st = {"top": None, "xy": None}

    def on_points(ch, data):
        m = lcmt_material_points.decode(data)
        P = np.array(m.points)
        P = P if P.shape[0] == 3 else P.T
        st["P"] = P
        if a.side_push and int(m.utime * 1e-6) != st.get("last_s"):
            st["last_s"] = int(m.utime * 1e-6)
            print(f"press_test: t {m.utime * 1e-6:.1f} bbox lo "
                  f"{np.round(P.min(axis=1) * 100, 2)} hi "
                  f"{np.round(P.max(axis=1) * 100, 2)} cm, centroid "
                  f"{np.round(P.mean(axis=1) * 100, 2)} cm", flush=True)
        if st["top"] is not None:
            return
        if m.utime < 1e6:  # wait until the dough has settled
            return
        st["top"] = P[2].max()
        st["xy"] = np.array(a.xy) if a.xy else P[:2].mean(axis=1)
        print(f"press_test: top {st['top']:.4f} m, xy {np.round(st['xy'], 4)}",
              flush=True)

    def waypoints():
        """(time, EE center) knots of the whole motion, built once the dough
        top is known; linear interpolation in between."""
        if a.knots:
            return [(k[0], k[1:]) for k in np.loadtxt(a.knots)]
        # With both --side-push and --greedy-mesh, the side push runs first
        # and the greedy presses follow its last knot (push-then-press
        # baseline for translate+flatten, T-040).
        if a.greedy_mesh and not a.side_push:
            return [(0.0, EE_START.copy()),
                    (a.t_move, np.r_[st["xy"], st["top"] + R_EE + a.clear])]
        if a.side_push:
            deg, h, depth = a.side_push.split(",")
            h, depth = float(h), float(depth)
            P = st["P"]
            c = P[:2].mean(axis=1)
            if deg == "goal":
                # From where the dough is to the center of the target.
                V = mesh[0]
                g = (V.min(axis=0) + V.max(axis=0))[:2] / 2 - c
                d = -g / np.linalg.norm(g)
                depth += np.linalg.norm(g)
            else:
                d = np.array([np.cos(np.radians(float(deg))),
                              np.sin(np.radians(float(deg)))])
            face = (d @ (P[:2] - c[:, None])).max()  # face offset from centroid
            z_push = P[2].min() + h
            z_above = st["top"] + R_EE + a.clear
            out = c + d * (face + R_EE + a.clear)
            end = c + d * (face + R_EE - depth)
            travel = (a.clear + depth) / a.speed
            k = [(0.0, EE_START.copy()), (a.t_move, np.r_[out, z_above])]
            t = a.t_move + 1.0
            k.append((t, np.r_[out, z_push])); t += travel
            k.append((t, np.r_[end, z_push])); t += a.hold
            # --side-push-strokes n > 1: retract 1 cm and push the same
            # depth again, each stroke starting where the last one ended.
            for _ in range(a.side_push_strokes - 1):
                back = end + d * 0.01
                end = end - d * depth
                k.append((t, np.r_[end + d * depth, z_push]))
                t += 0.01 / a.speed
                k.append((t, np.r_[back, z_push])); t += (0.01 + depth) / a.speed
                k.append((t, np.r_[end, z_push])); t += a.hold
                k.append((t, np.r_[end, z_push]))
            k.append((t, np.r_[end, z_push])); t += travel
            k.append((t, np.r_[out, z_push])); t += 1.0
            k.append((t, np.r_[out, z_above]))
            return k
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

    mesh = load_mesh(a.greedy_mesh) if a.greedy_mesh else None
    if mesh and a.tool_floor:
        top_samples = top_surface_samples(*mesh)

    def plan_greedy_press(t):
        """Appends one press at the candidate xy (1 cm grid over the target
        footprint) where the dough (highest particle within 1 cm) stands
        highest above the target surface."""
        V, F = mesh
        P = st["P"]
        best = None
        for x in np.arange(V[:, 0].min() + 0.01, V[:, 0].max() - 0.0099, 0.01):
            for y in np.arange(V[:, 1].min() + 0.01, V[:, 1].max() - 0.0099, 0.01):
                zt = top_height(V, F, np.array([x, y]))
                near = np.hypot(P[0] - x, P[1] - y) < 0.01
                if np.isnan(zt) or not near.any():
                    continue
                excess = P[2, near].max() - zt
                if a.tool_floor:  # zt = bottom of the sphere resting on it
                    zt = sphere_rest_height(top_samples, (x, y)) - R_EE
                    excess = sphere_rest_height(P, (x, y)) - R_EE - zt
                if best is None or excess > best[0]:
                    best = (excess, x, y, zt)
        st["presses"] = st.get("presses", 0) + 1
        if (best is None or best[0] < a.stop_excess
                or st["presses"] > a.max_presses):
            st["done"] = True
            print(f"press_test: greedy done at t {t:.2f} (max excess "
                  f"{best[0] * 1e3 if best else float('nan'):.1f} mm)", flush=True)
            return
        excess, x, y, zt = best
        z_above = P[2].max() + R_EE + a.clear
        z_bottom = zt - a.springback + R_EE
        travel = (z_above - z_bottom) / a.speed
        q_now = st["k"][-1][1]
        above = np.array([x, y, z_above])
        k = st["k"]
        t0 = t
        lift = np.r_[q_now[:2], max(q_now[2], z_above)]
        if a.travel_speed:
            v, h = a.travel_speed, a.greedy_hold
            for q in (lift, above):
                t += max(np.linalg.norm(q - q_now) / v, 0.05)
                k.append((t, q))
                q_now = q
            k.append((t + h, above)); t += h + travel
            k.append((t, np.r_[x, y, z_bottom])); t += h
            k.append((t, np.r_[x, y, z_bottom])); t += travel
            k.append((t, above))
            print(f"press_test: greedy press {st['presses']} at t {t0:.2f}: xy "
                  f"({x:.3f}, {y:.3f}), excess {excess * 1e3:.1f} mm", flush=True)
            return
        k.append((t0 + 0.5, lift))
        k.append((t0 + 0.5 + a.t_move, above))
        k.append((t0 + 1.5 + a.t_move, above))
        k.append((t0 + 1.5 + a.t_move + travel, np.r_[x, y, z_bottom]))
        k.append((t0 + 2.5 + a.t_move + travel, np.r_[x, y, z_bottom]))
        k.append((t0 + 2.5 + a.t_move + 2 * travel, above))
        print(f"press_test: greedy press {st['presses']} at t {t:.2f}: xy "
              f"({x:.3f}, {y:.3f}), excess {excess * 1e3:.1f} mm, bottom "
              f"{(z_bottom - R_EE) * 100:.2f} cm", flush=True)

    def plan_squeeze_round(t):
        """Appends the next stroke or press of the --squeeze-rounds."""
        n = len(st["k"])
        per_round = 3 * len(a.squeeze_sides) + 3
        while len(st["k"]) == n and not st.get("squeeze_done"):
            i = st["squeeze"] = st.get("squeeze", -1) + 1
            if i >= per_round * a.squeeze_rounds:
                st["squeeze_done"] = True
                print(f"press_test: squeeze done at t {t:.2f}", flush=True)
            elif i % per_round < per_round - 3:
                st["strokes"] = i % per_round - 1
                plan_rim_stroke(t, a.squeeze_sides, 0.0)
            else:
                plan_greedy_press(t)

    def plan_rim_stroke(t, sides=(0, 180, 90, 270), slope=a.rim_strokes):
        """Appends one stroke against a side face of the target box."""
        V, _ = mesh
        lo, hi = V.min(axis=0), V.max(axis=0)
        i = st["strokes"] = st.get("strokes", -1) + 1
        if i >= 3 * len(sides):
            st["rim_done"] = True
            print(f"press_test: rim strokes done at t {t:.2f}", flush=True)
            return
        deg = sides[i // 3]
        d = np.round([np.cos(np.radians(deg)), np.sin(np.radians(deg)), 0])
        side = np.abs(d[[1, 0, 2]])
        half = (hi - lo) / 2
        end = (lo + hi) / 2 + d * (half + R_EE)
        end += side * half * (-0.67, 0, 0.67)[i % 3]
        end[2] = lo[2] + R_EE + 0.001
        al = np.radians(slope)
        start = end + 0.045 * (d * np.cos(al) + np.array([0, 0, np.sin(al)]))
        z_above = max(st["P"][2].max() + R_EE + a.clear, start[2])
        v, h = a.travel_speed or 0.18, a.greedy_hold
        k, q_now = st["k"], st["k"][-1][1]
        t0 = t
        for q in (np.r_[q_now[:2], max(q_now[2], z_above)],
                  np.r_[start[:2], z_above], start):
            t += max(np.linalg.norm(q - q_now) / v, 0.05)
            k.append((t, q))
            q_now = q
        t += 0.045 / a.speed; k.append((t, end))
        t += h; k.append((t, end))
        t += 0.045 / v; k.append((t, start))
        t += max((z_above - start[2]) / v, 0.05)
        k.append((t, np.r_[start[:2], z_above]))
        print(f"press_test: rim stroke {i} from t {t0:.2f} to {t:.2f}: face "
              f"{deg}, end {np.round(end, 4).tolist()}", flush=True)

    def path(t):
        if st["top"] is None:
            return EE_START.copy()
        if st.get("k") is None:
            st["k"] = waypoints()
            print("press_test: knots", [(round(tk, 2), np.round(q, 4).tolist())
                                        for tk, q in st["k"]], flush=True)
        k = st["k"]
        if a.squeeze_rounds and t >= k[-1][0] and not st.get("squeeze_done"):
            plan_squeeze_round(t)
        if (a.greedy_mesh and not a.squeeze_rounds and t >= k[-1][0]
                and not st.get("done")):
            plan_greedy_press(t)
            k = st["k"]
        if (a.rim_strokes is not None and st.get("done")
                and not st.get("rim_done") and t >= k[-1][0]):
            plan_rim_stroke(t)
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
