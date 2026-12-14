#!/usr/bin/env python3
"""Simple push-T push with the Franka, NO LLM (no API calls): stands in for
query_LLM for franka_LLM_c3_controller --demo_name=push_t.

    push_t_driver.py [--dx 0.05] [--dy 0] [--lcm_url URL]

Once the T state arrives, the subgoal is the T's start pose translated by
(--dx, --dy), same orientation, and the end-effector sample sits --behind m
behind the T's crossbar (along the push direction), at the planar height.
Whenever a C3 stage ends before the T is on the subgoal, a new sample behind
the T's current pose is sent (the controller ignores a repeated sample), so C3
keeps pushing toward the one subgoal in receding horizon.

State layout (one object): [ee xyz (3), T wxyz + xyz (7), ee vel (3),
T angular + linear vel (6)].
"""
import argparse
import sys
import time
from pathlib import Path

import numpy as np

REPO = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(REPO / "bazel-bin/lcmtypes"))
import lcm  # noqa: E402
from dairlib import lcmt_c3_state, lcmt_sampling_c3_debug  # noqa: E402

EE_Z = 0.002  # planar end-effector height (as publish_llm_subgoal_and_sample.py)


def message(values):
    m = lcmt_c3_state()
    m.utime = int(time.time() * 1e6)
    m.num_states = len(values)
    m.state = [float(v) for v in values]
    m.state_names = [f"x_{i}" for i in range(len(values))]
    return m


def yaw(q):
    w, x, y, z = q / np.linalg.norm(q)
    return np.arctan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))


def main():
    parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    parser.add_argument("--dx", type=float, default=0.05)
    parser.add_argument("--dy", type=float, default=0.0)
    parser.add_argument("--behind", type=float, default=0.15,
                        help="sample distance behind the T origin (m)")
    parser.add_argument("--lcm_url", default="udpm://239.255.76.67:7667?ttl=0")
    args = parser.parse_args()
    bus = lcm.LCM(args.lcm_url)
    last = {}
    bus.subscribe("C3_ACTUAL", lambda _, d: last.update(actual=lcmt_c3_state.decode(d)))
    bus.subscribe("SAMPLING_C3_DEBUG",
                  lambda _, d: last.update(debug=lcmt_sampling_c3_debug.decode(d)))
    while "actual" not in last:
        bus.handle_timeout(100)
    start = np.asarray(last["actual"].state, float)
    q0, p0 = start[3:7], start[7:10]
    push = np.array([args.dx, args.dy])
    direction = push / max(np.linalg.norm(push), 1e-9)
    goal_t = np.r_[q0, p0 + np.r_[push, 0]]

    def sample_behind(position):
        return np.r_[position[:2] - args.behind * direction, EE_Z]

    sample = sample_behind(p0)
    subgoal = np.r_[sample_behind(goal_t[4:]), goal_t, np.zeros(9)]
    print(f"[push-T driver] T from {np.round(p0, 3)} to {np.round(goal_t[4:], 3)}, "
          f"sample {np.round(sample, 3)}", flush=True)
    was_c3, resamples = False, 0
    while True:
        bus.handle_timeout(20)
        debug = last.get("debug")
        c3 = bool(debug.is_c3_mode) if debug else False
        if was_c3 and not c3:
            p = np.asarray(last["actual"].state, float)[7:10]
            if np.linalg.norm(p[:2] - goal_t[4:6]) < 0.02:
                print("[push-T driver] T on its subgoal", flush=True)
            else:
                resamples += 1
                # Slightly different each time: a repeated sample is ignored.
                sample = sample_behind(p) + np.r_[0, 1e-4 * (-1) ** resamples, 0]
                print(f"[push-T driver] C3 stage ended (reason {debug.mode_switch_reason}): "
                      f"new sample {np.round(sample, 3)}", flush=True)
        was_c3 = c3
        bus.publish("LLM_SAMPLE", message(sample).encode())
        bus.publish("LLM_SUBGOAL", message(subgoal).encode())
        time.sleep(.1)


if __name__ == "__main__":
    main()
