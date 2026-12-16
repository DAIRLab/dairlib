#!/usr/bin/env python3
"""Check a palm-down task's in-hand start (fit_suspended_start.py): wuji_sim
(the task pmd's command, private LCM bus) with the pmd's OSC holding the start
posture, in real time, for --seconds. The grasp holds if the object drops less
than --max_drop and turns less than --max_tilt degrees.

  python3 examples/wuji/helpers/settle_suspended.py cube/palm_down [--seconds=6]
"""
import argparse
from pathlib import Path
import sys

import numpy as np

WUJI = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(WUJI))
sys.path.insert(0, str(WUJI / "helpers"))
import parameters  # noqa: E402
from lift_glove_starts import settle, sim_command, tilt_degrees  # noqa: E402


def check(task, seconds, max_drop=.005, max_tilt=10.):
    parameters.use_task(task)
    sim = parameters.load_parameters("sim_params_file")
    pose = np.asarray(sim["q_init_objects"][0], dtype=float)
    pmd = f"{task}/wuji_LLM_sim.pmd"
    rows = settle(sim_command(pmd), pose, seconds, pmd)
    if not len(rows):
        raise SystemExit(f"{task}: the simulator reported nothing")
    for t, row in enumerate(rows):
        print(f"  t {0.5*(t+1):4.1f} s: center {np.round(row[:3], 4).tolist()} drop "
              f"{1e3*(pose[6]-row[2]):+.1f} mm, tilt {tilt_degrees(pose[:4], row[3:]):.1f} deg")
    end = rows[-1]
    drop, tilt = pose[6] - end[2], tilt_degrees(pose[:4], end[3:])
    shift = np.linalg.norm(end[:2] - pose[4:6])
    ok = drop < max_drop and tilt < max_tilt
    print(f"{task}: {'HOLDS' if ok else 'FAILS'} (drop {1e3*drop:.1f} mm, xy shift {1e3*shift:.1f} mm, "
          f"tilt {tilt:.1f} deg after {seconds} s)")
    return ok


def main():
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument("tasks", nargs="+")
    parser.add_argument("--seconds", type=float, default=6.)
    args = parser.parse_args()
    results = [check(task, args.seconds) for task in args.tasks]
    sys.exit(0 if all(results) else 1)


if __name__ == "__main__":
    main()
