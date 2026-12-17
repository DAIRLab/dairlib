#!/usr/bin/env python3
"""In-hand cube yaw with the Wuji hand, NO LLM (no API calls): stands in for
query_wuji for wuji_LLM_c3_controller --task=<task>.

    wuji_cube_yaw_driver.py [--task cube/palm_up] [--yaw_deg 30] [--lcm_url URL]
    wuji_cube_yaw_driver.py --goal=default_pose [--goal_pose_file FILE] ...

--goal=default_pose: the subgoal is instead the pose the visualizer gives the
task's saved cube default (parameters/cube_pose_default.yaml, or
--goal_pose_file): bazel-bin/examples/wuji/wuji_cube_place prints it (the
same placement and height as the visualizer and the sim). --yaw_deg is then
unused. For pushing the cube from elsewhere on the palm back to that default
(examples/c3_inspector/wuji_cube_push_up.pmd).

As examples/wuji/test/palm_down_c3/trial.py does: once the cube has settled
(--settle seconds after the first state), the subgoal is the measured cube
pose turned --yaw_deg about world z, in place, and the first joint sample is
the task's start posture (--first_sample=start) or the measured posture then
(--first_sample=measured: after a cube pose edit moved the fingers clear). Whenever a C3 stage ends (unproductive, goal, solve
failure), a "stay" sample (the measured posture, nudged 3e-4 rad so it counts
as new) is published, so the controller repositions trivially and C3 resumes
on the same subgoal: C3 works in receding horizon on the one yaw goal.
"""
import argparse
import subprocess
import sys
import time
from pathlib import Path

import numpy as np

REPO = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(REPO / "bazel-bin/lcmtypes"))
sys.path.insert(0, str(REPO / "examples/wuji"))
import lcm  # noqa: E402
from dairlib import (lcmt_c3_state, lcmt_object_state, lcmt_robot_output,  # noqa: E402
                     lcmt_sampling_c3_debug)
import parameters  # noqa: E402


def qmul(a, b):
    w1, x1, y1, z1 = a
    w2, x2, y2, z2 = b
    return np.array([w1*w2 - x1*x2 - y1*y2 - z1*z2, w1*x2 + x1*w2 + y1*z2 - z1*y2,
                     w1*y2 - x1*z2 + y1*w2 + z1*x2, w1*z2 + x1*y2 - y1*x2 + z1*w2])


def message(values):
    m = lcmt_c3_state()
    m.utime = int(time.time() * 1e6)
    m.num_states = len(values)
    m.state = [float(v) for v in values]
    m.state_names = [f"x_{i}" for i in range(len(values))]
    return m


def main():
    parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    parser.add_argument("--task", default="cube/palm_up")
    parser.add_argument("--yaw_deg", type=float, default=30.0)
    parser.add_argument("--settle", type=float, default=3.0)
    parser.add_argument("--first_sample", choices=("start", "measured"), default="start")
    parser.add_argument("--goal", choices=("yaw", "default_pose"), default="yaw")
    parser.add_argument("--goal_pose_file", default="",
                        help="--goal=default_pose: slider pose file (empty: the task's "
                             "parameters/cube_pose_default.yaml)")
    parser.add_argument("--lcm_url", default="udpm://239.255.76.67:7667?ttl=0")
    args = parser.parse_args()
    parameters.use_task(args.task)
    sim = parameters.load_parameters("sim_params_file")
    sample = np.asarray(sim["q_init_wuji"], float)
    bus = lcm.LCM(args.lcm_url)
    last = {}
    bus.subscribe("WUJI_CUBE_STATE", lambda _, d: last.update(cube=lcmt_object_state.decode(d)))
    bus.subscribe("WUJI_STATE", lambda _, d: last.update(hand=lcmt_robot_output.decode(d)))
    bus.subscribe("WUJI_C3_DEBUG", lambda _, d: last.update(debug=lcmt_sampling_c3_debug.decode(d)))
    default_goal = None
    if args.goal == "default_pose":
        place = [str(REPO / "bazel-bin/examples/wuji/wuji_cube_place"), f"--task={args.task}"]
        if args.goal_pose_file:
            place.append(f"--pose_file={args.goal_pose_file}")
        out = subprocess.run(place, cwd=REPO, capture_output=True, text=True, check=True).stdout
        default_goal = np.array([float(v) for v in out.strip().splitlines()[-1].split()])
        assert default_goal.size == 7, out
        print(f"[wuji yaw driver] task {args.task}, goal: the saved default pose", flush=True)
    else:
        print(f"[wuji yaw driver] task {args.task}, yaw {args.yaw_deg} deg", flush=True)
    while "cube" not in last:
        bus.handle_timeout(100)
    settle_until = time.monotonic() + args.settle
    while time.monotonic() < settle_until:
        bus.handle_timeout(50)
    pose = np.asarray(last["cube"].position, float)
    if args.first_sample == "measured":
        while "hand" not in last:
            bus.handle_timeout(50)
        sample = np.asarray(last["hand"].position[:20], float)
    q = pose[:4] / np.linalg.norm(pose[:4])
    half = np.radians(args.yaw_deg) / 2
    goal = np.r_[qmul([np.cos(half), 0, 0, np.sin(half)], q), pose[4:7]]
    if default_goal is not None:
        goal = default_goal
    print(f"[wuji yaw driver] subgoal {np.round(goal, 4).tolist()}", flush=True)
    nudges, was_c3, off_since = 0, False, None
    while True:
        bus.handle_timeout(20)
        debug = last.get("debug")
        c3 = bool(debug.is_c3_mode) if debug else False
        failed = debug is not None and debug.mode_switch_reason == 7 and not c3
        if (was_c3 and not c3) or (failed and off_since is None and nudges == 0):
            off_since = time.monotonic()
        if c3:
            off_since = None
        if off_since is not None and time.monotonic() - off_since > .3 and "hand" in last:
            nudges += 1
            sample = np.asarray(last["hand"].position[:20], float) + (3e-4 if nudges % 2 else -3e-4)
            print(f"[wuji yaw driver] C3 stage ended (reason {debug.mode_switch_reason}): "
                  f"stay sample {nudges}", flush=True)
            off_since = None
        was_c3 = c3
        # As query_wuji.joint_messages: the subgoal's joint part is the sample.
        bus.publish("WUJI_LLM_SAMPLE", message(sample).encode())
        bus.publish("WUJI_LLM_SUBGOAL", message(np.r_[sample, goal, np.zeros(26)]).encode())
        time.sleep(.1)


if __name__ == "__main__":
    main()
