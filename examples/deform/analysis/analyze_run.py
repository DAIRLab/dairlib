"""Summarize one simulated deformable experiment from its LCM log.

Usage (from the dairlib root, after building the lcmtypes):
  python3 examples/deform/analysis/analyze_run.py <run dir or log file> [--plot]

Reports, from the TETRAHEDRA (reduced nodes), ELASTOPLASTIC_SC3_DEBUG and
MPM_POINT_POSITIONS channels:
  - per-node and mean/max node position error vs. the fixed node targets in the
    run's goal_params.yaml (node i is the support point along direction i, so
    it is compared with target i), initially, finally and at best;
  - time until all nodes are within node_success_threshold (if ever);
  - controller rate (debug messages per simulated second) and the fraction of
    controller steps spent in C3 mode vs. repositioning;
  - the real-time factor (simulated seconds per wall second).
Writes summary.json (and node_error.png with --plot) next to the log.
"""

import argparse
import glob
import json
import os
import os.path as op
import sys

import numpy as np
import yaml

DAIR_PATH = op.abspath(op.join(op.dirname(__file__), "../../.."))
sys.path.insert(0, op.join(DAIR_PATH, "bazel-bin", "lcmtypes"))

import lcm  # noqa: E402
from dairlib import lcmt_sampling_c3_debug, lcmt_tetrahedra  # noqa: E402
from dairlib import lcmt_material_points  # noqa: E402


def find_log(path):
    if op.isfile(path):
        return path
    logs = sorted(glob.glob(op.join(path, "*log-*")))
    if not logs:
        raise FileNotFoundError(f"no LCM log in {path}")
    return logs[0]


def load_goal(run_dir):
    goal_file = op.join(run_dir, "goal_params.yaml")
    if not op.exists(goal_file):
        goal_file = op.join(DAIR_PATH, "examples/deform/parameters/goal_params.yaml")
        print(f"warning: using current {goal_file}, not the run's copy")
    with open(goal_file) as f:
        goal = yaml.safe_load(f)
    return np.array(goal["fixed_node_targets_vector"]), goal["node_success_threshold"]


def read_log(log_path):
    log = lcm.EventLog(log_path, "r")
    nodes_t, nodes, nodes_wall = [], [], []
    dbg_t, dbg_c3, dbg_switch = [], [], []
    last_points = None
    for event in log:
        if event.channel == "TETRAHEDRA":
            msg = lcmt_tetrahedra.decode(event.data)
            if msg.num_points > 0:
                nodes_t.append(msg.utime * 1e-6)
                nodes_wall.append(event.timestamp * 1e-6)
                nodes.append(np.array(msg.points))
        elif event.channel == "ELASTOPLASTIC_SC3_DEBUG":
            msg = lcmt_sampling_c3_debug.decode(event.data)
            dbg_t.append(msg.utime * 1e-6)
            dbg_c3.append(msg.is_c3_mode)
            dbg_switch.append(msg.mode_switch_reason)
        elif event.channel == "MPM_POINT_POSITIONS":
            last_points = event.data
    if last_points is not None:
        msg = lcmt_material_points.decode(last_points)
        last_points = np.array(msg.points)
    return (np.array(nodes_t), np.array(nodes), np.array(nodes_wall),
            np.array(dbg_t), np.array(dbg_c3), np.array(dbg_switch),
            last_points)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("path")
    parser.add_argument("--plot", action="store_true")
    args = parser.parse_args()

    log_path = find_log(args.path)
    run_dir = op.dirname(op.abspath(log_path))
    targets, threshold = load_goal(run_dir)
    (nodes_t, nodes, nodes_wall, dbg_t, dbg_c3, dbg_switch,
     last_points) = read_log(log_path)

    summary = {"log": log_path, "num_node_msgs": int(len(nodes_t)),
               "num_debug_msgs": int(len(dbg_t))}
    if len(nodes_t) > 0:
        err = np.linalg.norm(nodes - targets[None, :, :], axis=2)  # (T, 8)
        mean_err, max_err = err.mean(axis=1), err.max(axis=1)
        best = int(np.argmin(mean_err))
        success = np.where(max_err < threshold)[0]
        sim_span = nodes_t[-1] - nodes_t[0]
        wall_span = nodes_wall[-1] - nodes_wall[0]
        summary.update({
            "sim_time_s": [float(nodes_t[0]), float(nodes_t[-1])],
            "realtime_factor": float(sim_span / wall_span) if wall_span > 0 else None,
            "mean_node_error_cm": {"initial": float(100 * mean_err[0]),
                                   "final": float(100 * mean_err[-1]),
                                   "best": float(100 * mean_err[best]),
                                   "best_at_s": float(nodes_t[best])},
            "max_node_error_cm": {"initial": float(100 * max_err[0]),
                                  "final": float(100 * max_err[-1])},
            "final_per_node_error_cm": [round(100 * e, 2) for e in err[-1]],
            "final_nodes": np.round(nodes[-1], 4).tolist(),
            "success_threshold_cm": 100 * threshold,
            "first_success_s": float(nodes_t[success[0]]) if len(success) else None,
        })
    if len(dbg_t) > 1:
        summary.update({
            "controller_rate_hz_sim": float((len(dbg_t) - 1) / (dbg_t[-1] - dbg_t[0])),
            "fraction_c3_mode": float(np.mean(dbg_c3)),
            "num_mode_switches": int(np.sum(dbg_switch != 0)),
        })
    if last_points is not None and len(last_points):
        summary["final_particle_bbox"] = {
            "min": np.round(last_points.min(axis=0), 4).tolist(),
            "max": np.round(last_points.max(axis=0), 4).tolist()}

    with open(op.join(run_dir, "summary.json"), "w") as f:
        json.dump(summary, f, indent=2)
    print(json.dumps(summary, indent=2))

    if args.plot and len(nodes_t) > 0:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        fig, ax = plt.subplots(figsize=(7, 4))
        for i in range(err.shape[1]):
            ax.plot(nodes_t, 100 * err[:, i], lw=0.8, alpha=0.6, label=f"node {i}")
        ax.plot(nodes_t, 100 * mean_err, "k", lw=2, label="mean")
        ax.axhline(100 * threshold, color="gray", ls="--", lw=1)
        if len(dbg_t):
            # Shade repositioning (not C3) intervals.
            for t0, t1, c3 in zip(dbg_t[:-1], dbg_t[1:], dbg_c3[:-1]):
                if not c3:
                    ax.axvspan(t0, t1, color="orange", alpha=0.08, lw=0)
        ax.set_xlabel("simulated time [s]")
        ax.set_ylabel("node error [cm]")
        ax.legend(fontsize=6, ncol=3)
        fig.tight_layout()
        fig.savefig(op.join(run_dir, "node_error.png"), dpi=150)


if __name__ == "__main__":
    main()
