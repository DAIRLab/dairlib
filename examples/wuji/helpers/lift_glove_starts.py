#!/usr/bin/env python3
"""Move the palm-up starts' objects onto the gloved hand.

The glove skin (urdf/<hand>_glove.urdf, make_glove_urdf.py) is a few mm
proud of the bare hand, so starts fitted on the bare hand put the object
inside it.

Each start keeps its hand posture, XY and orientation: the object is only
raised until every hand surface the
simulator's object touches (the glove skin pieces, meshes/<hand>/cover/
compliant/compliant.json, and the uncovered links' convex hulls, sampled
densely) is --clearance outside it (at most --max_lift up: no starting on top
of a finger), and checked by settling it in wuji_sim (the pmd's own sim command,
--glove_covers) with the pmd's OSC holding the posture, in real time, for
--settle seconds: it must stay (drift
< 12 mm: it may settle into the fingers, as the bare-hand starts do; tilt
< 30 deg, leaning on the fingers; at rest). --search also tries XY offsets (nearest first) and
lowering a start that floats. A task folder gets that start
(sim_params.yaml q_init_objects; start_fitted keeps it through
make_task_folders); a shelf grasp JSON gets its cube center (its cube starts
unturned). With the thin glove skin the bare-hand starts only rise by about
the skin thickness.

Starts: the palm-up task folders and the shelf grasps the pmds use.

  python3 examples/wuji/helpers/lift_glove_starts.py [--dry_run] [--only cube/palm_up ...]
"""
import argparse
import itertools
import json
from pathlib import Path
import re
import subprocess
import sys
import time

import numpy as np
import trimesh
import yaml
from pydrake.all import Convex, Mesh, Quaternion, RigidTransform

WUJI = Path(__file__).resolve().parents[1]
REPO = WUJI.parents[1]
sys.path.insert(0, str(WUJI))
sys.path.insert(0, str(WUJI / "helpers"))
import parameters  # noqa: E402
import model  # noqa: E402
import make_task_folders  # noqa: E402

# name: (pmd whose sim command settles it, task folder or shelf grasp suffix)
STARTS = {
    "cube/palm_up": ("cube/palm_up/wuji_LLM_sim.pmd", "task"),
    "jack/palm_up": ("jack/palm_up/wuji_LLM_sim.pmd", "task"),
    "rod/palm_up": ("rod/palm_up/wuji_LLM_sim.pmd", "task"),
    "shelf_user_yaw0": ("wuji_LLM_sim.pmd", "shelf"),
    "shelf": ("wuji_shelf_sim.pmd", "shelf"),
}
LIFT_ONLY = ()
OFFSETS_X = (0, -.004, .004, -.008, .008, -.012, -.016)
OFFSETS_Y = (0, -.004, .004, -.008, -.012, -.016, -.020, -.025, -.030, -.035, -.040)
LCM = "udpm://239.255.76.67:7690?ttl=0"  # Private bus: never the experiment's.


def hand_points(hand_model, q, samples=20000):
    """World points on the hand surfaces wuji_sim --glove_covers puts against
    the object: the compliant glove pieces of the bodies compliant.json lists,
    else the convex hulls of the body's own collision meshes (what the
    simulator's point contact uses)."""
    hand_model.set_state(np.asarray(q, dtype=float))
    plant = hand_model.plant
    context = plant.GetMyContextFromRoot(hand_model.context)
    inspector = hand_model.scene_graph.model_inspector()
    hand = plant.get_body(plant.GetBodyIndices(hand_model.hand_index)[0]).name()[0]
    side = {"r": "right", "l": "left"}[hand]
    glove = json.loads((model.ROOT / "urdf/wuji/meshes" / side / "cover/compliant/compliant.json")
                       .read_text())["bodies"]
    points = []
    for body in plant.GetBodyIndices(hand_model.hand_index):
        X_WB = plant.EvalBodyPoseInWorld(context, plant.get_body(body))
        name = plant.get_body(body).name()
        if name.endswith("_cover"):
            continue
        if name in glove:
            for piece in glove[name]:
                mesh = trimesh.load(REPO / piece["mesh"], force="mesh")
                local = np.vstack((mesh.vertices, mesh.sample(samples // 4)))
                points.append(X_WB.multiply(local.T).T)
            continue
        for geometry in plant.GetCollisionGeometriesForBody(plant.get_body(body)):
            shape = inspector.GetShape(geometry)
            if not isinstance(shape, (Mesh, Convex)):
                continue  # The legacy tip-patch spheres.
            # wuji_sim's point contact uses a mesh's convex hull.
            mesh = trimesh.load(str(shape.source().path()), force="mesh").convex_hull
            local = np.vstack((mesh.vertices, mesh.sample(samples)))
            X_WG = X_WB.multiply(inspector.GetPoseInFrame(geometry))
            points.append(X_WG.multiply(local.T).T)
    return np.vstack(points)


def lift(kind, pose, points, clearance, highest=.03):
    """The world-z shift (up or down) that leaves every point exactly
    --clearance outside the object, so it starts just above the surface it
    rests on; None if more than `highest` up is needed."""
    X_WO = RigidTransform(Quaternion(np.asarray(pose[:4]) / np.linalg.norm(pose[:4])), pose[4:])

    def gap(dz):
        shifted = X_WO.inverse().multiply((points - [0, 0, dz]).T).T
        return model.object_signed_distance(kind, shifted).min()

    if gap(highest) < clearance:
        return None
    low, high = -highest, highest
    if gap(low) >= clearance:
        return low  # Nothing under it within reach.
    for _ in range(40):
        middle = (low + high) / 2
        low, high = (middle, high) if gap(middle) < clearance else (low, middle)
    return high


def pmd_command(pmd, binary):
    """The pmd's command line for wuji_<binary> on the private bus, gloved."""
    line = re.search(rf"bazel-bin/examples/wuji/{binary}[^\"]*", (WUJI / pmd).read_text()).group(0)
    line = re.sub(r"--(meshcat_port|realtime_rate|lcm_url)=\S+|--meshcat(?=\s|$)", "", line)
    command = [str(REPO / line.split()[0])] + line.split()[1:]
    if "--glove_covers" not in command:
        command.append("--glove_covers")
    return command + [f"--lcm_url={LCM}"]


def sim_command(pmd):
    return pmd_command(pmd, "wuji_sim")


def settle(command, pose, seconds, pmd=None):
    """The object's [x, y, z, qw, qx, qy, qz] every 0.5 s of simulated rest.
    With `pmd`, its OSC holds the start posture (as in an experiment; the
    simulator's own standby hold lets some fingers droop), in real time."""
    osc = None
    if pmd is not None:
        osc = subprocess.Popen(pmd_command(pmd, "wuji_osc_controller"), cwd=REPO,
                               stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        time.sleep(3)
    try:
        out = subprocess.run([c for c in command if not c.startswith("--lcm_url")] +
                             [f"--realtime_rate={1 if osc else 0}", f"--duration={seconds}",
                              "--contact_report_period=0.5", f"--lcm_url={LCM}",
                              "--object_start=" + ",".join(f"{v:.7f}" for v in pose)],
                             cwd=REPO, capture_output=True, text=True, timeout=600).stdout
    finally:
        if osc is not None:
            osc.terminate()
            osc.wait(timeout=10)
    pattern = r"xyz (\S+) (\S+) (\S+) wxyz (\S+) (\S+) (\S+) (\S+)"
    return np.array([[float(v) for v in re.search(pattern, line).groups()]
                     for line in out.splitlines() if line.startswith("[contact]")])


def tilt_degrees(a, b):
    a, b = np.asarray(a) / np.linalg.norm(a), np.asarray(b) / np.linalg.norm(b)
    return np.degrees(2 * np.arccos(min(1., abs(a @ b))))


def main():
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument("--hand", default="right")
    parser.add_argument("--clearance", type=float, default=3e-4, help="m")
    parser.add_argument("--settle", type=float, default=3., help="simulated seconds")
    parser.add_argument("--only", nargs="*", choices=list(STARTS), default=list(STARTS))
    parser.add_argument("--dry_run", action="store_true")
    parser.add_argument("--search", action="store_true",
                        help="Also try XY offsets and lowering (default: the start as it was, "
                             "only raised until it clears the glove)")
    parser.add_argument("--max_lift", type=float, default=.006,
                        help="Largest rise (m) above the start: more means the object would "
                             "start on top of a finger, not where it was (try another offset)")
    parser.add_argument("--target_xy", type=float, nargs=2, metavar=("X", "Y"),
                        help="Search around this world XY (m) instead of the current start, "
                             "nearest first (e.g. the bare-hand start, up in the fingers)")
    args = parser.parse_args()
    glove = model.ROOT / "urdf/wuji/urdf" / f"{args.hand}_glove.urdf"
    base = yaml.safe_load((WUJI / "parameters" / "sim_params.yaml").read_text())
    for name in args.only:
        pmd, source = STARTS[name]
        if source == "task":
            parameters.use_task(name)
            kind = parameters.task_params()["object"]
            sim_file = WUJI / name / "parameters" / "sim_params.yaml"
            sim = yaml.safe_load(sim_file.read_text())
            q, pose0 = sim["q_init_wuji"], np.asarray(sim["q_init_objects"][0], dtype=float)
        else:
            parameters.use_task(None)
            kind = "cube"
            grasp_file = WUJI / "calibration" / f"{args.hand}_shelf_grasp{name[5:]}.json"
            grasp = json.loads(grasp_file.read_text())
            q = grasp["joint_positions"]
            pose0 = np.r_[base["q_init_objects"][0][:4], grasp["cube_center"]].astype(float)
        points = hand_points(model.HandModel(args.hand, with_cube=True, hand_model_path=glove), q)
        if not args.search:
            offsets = [(0., 0.)]
        elif args.target_xy:
            pose0[4:6] = args.target_xy
            grid = np.arange(-.016, .0161, .004)
            offsets = sorted(itertools.product(grid, grid), key=lambda o: np.hypot(*o))
        else:
            offsets = [(0., 0.)] if name in LIFT_ONLY else sorted(
                itertools.product(OFFSETS_X, OFFSETS_Y), key=lambda o: np.hypot(*o))
        command = sim_command(pmd)
        chosen = None
        for dx, dy in offsets:
            pose = pose0.copy()
            pose[4:6] += (dx, dy)
            dz = lift(kind, pose, points, args.clearance)
            if dz is not None and not args.search:
                dz = max(dz, 0.)  # Never lower a start: only out of the glove.
            if dz is None or dz > args.max_lift or dz <= -.03:
                continue  # Under the curled thumb, or nothing under it.
            pose[6] += dz
            rows = settle(command, pose, args.settle, pmd)
            end = rows[-1]
            drift = np.linalg.norm(end[:2] - pose[4:6])
            tilt = tilt_degrees(pose[:4], end[3:])
            rest = np.linalg.norm(rows[-1, :3] - rows[-3, :3])
            print(f"{name}: offset ({1e3*dx:+.0f}, {1e3*dy:+.0f}) mm, z {1e3*dz:+.1f} mm -> drift "
                  f"{1e3*drift:.1f} mm, tilt {tilt:.1f} deg", flush=True)
            if end[2] > pose[6] - .012 and drift < .012 and tilt < 30 and rest < 5e-4:
                chosen = pose, end
                break
        if chosen is None:
            raise SystemExit(f"{name}: no offset keeps the object on the gloved hand")
        pose, end = chosen
        if source == "task":
            # The verified start (the pose that settled in place), not the
            # settled pose re-lifted: a long object turned a few degrees can
            # read as inside a finger at its ends.
            print(f"{name}: start {np.round(pose0, 5).tolist()} -> {np.round(pose, 5).tolist()}")
            if not args.dry_run:
                text = make_task_folders.set_key(
                    sim_file.read_text(), "q_init_objects",
                    f"[{make_task_folders.flow([round(v, 7) for v in pose])}]")
                sim_file.write_text(text)
        elif pose[6] == pose0[6] and not args.search:
            print(f"{name}: unchanged (already clear of the glove)")
        else:
            center = [round(float(v), 7) for v in pose[4:]]
            print(f"{name}: cube center {grasp['cube_center']} -> {center}")
            if not args.dry_run:
                grasp["cube_center"] = center
                note = " Cube moved onto the glove covers (helpers/lift_glove_starts.py)."
                if note not in grasp.get("description", ""):
                    grasp["description"] = grasp.get("description", "") + note
                grasp_file.write_text(json.dumps(grasp, indent=2) + "\n")


if __name__ == "__main__":
    main()
