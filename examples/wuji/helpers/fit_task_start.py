#!/usr/bin/env python3
"""Fit a Wuji task folder's start (wuji_task.h): the object's resting pose and
a hand posture clear of it.

  python3 examples/wuji/helpers/fit_task_start.py jack/palm_up [--clearance=0.003]

Starts from the task's reference start (helpers/make_task_folders.py START:
the shelf_user_yaw0 / table grasp posture and the object pose listed there).
palm_up: the object is lowered (keeping its XY and orientation) until it
touches the LCS palm tiles (calibration/<hand>_palm_tiles.txt; the simulator
drops it the remaining millimeters onto the true palm). palm_down: it rests
on the table (support_depth). The posture is the closest one (joint-space
least squares to the reference) whose every finger link is at least
--clearance from the object and, palm down, from the table, inside the joint
limits and free of hand self collision. Writes the folder's sim_params.yaml
q_init_wuji / q_init_objects and task_params.yaml start_fitted (then reruns
make_task_folders for the folder, which keeps a fitted start).
"""
import argparse
from pathlib import Path
import sys

import numpy as np
import yaml
from scipy.optimize import minimize
from pydrake.all import (AddMultibodyPlantSceneGraph, Box, Convex, CoulombFriction, DiagramBuilder,
                         Parser, Quaternion, RigidTransform, RotationMatrix)

WUJI = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(WUJI))
sys.path.insert(0, str(WUJI / "helpers"))
import parameters  # noqa: E402
from model import add_hand, load_config, support_depth  # noqa: E402
import make_task_folders  # noqa: E402

REPO = WUJI.parents[1]


class Scene:
    def __init__(self, task, hand="right"):
        parameters.use_task(task)
        self.params = parameters.task_params()
        from model import table_world_pose
        sim = parameters.load_parameters("sim_params_file")
        builder = DiagramBuilder()
        self.plant, self.scene_graph = AddMultibodyPlantSceneGraph(builder, 0.0)
        world_pose = table_world_pose(hand)
        self.hand = add_hand(self.plant, hand, None, world_pose=world_pose)
        self.object = Parser(self.plant, self.scene_graph).AddModels(str(REPO / sim["object_models"][0]))[0]
        friction = CoulombFriction(1, 1)
        self.environment = []
        if self.params["scene"] == "palm_down":
            self.environment.append(self.plant.RegisterCollisionGeometry(
                self.plant.world_body(), RigidTransform([0, 0, -0.025]), Box(.4, .4, .05), "table", friction))
        else:
            for k, path in enumerate((WUJI / "calibration" / f"{hand}_palm_tiles.txt").read_text().split()):
                self.environment.append(self.plant.RegisterCollisionGeometry(
                    self.plant.world_body(), RigidTransform(), Convex(str(REPO / path)), f"tile_{k}", friction))
        self.plant.Finalize()
        self.diagram = builder.Build()
        self.context = self.diagram.CreateDefaultContext()
        self.pc = self.plant.GetMyMutableContextFromRoot(self.context)
        body = self.plant.GetBodyByName("cube", self.object)
        self.object_geometries = self.plant.GetCollisionGeometriesForBody(body)
        self.links = [(g, self.plant.get_body(b).name()) for b in self.plant.GetBodyIndices(self.hand)
                      for g in self.plant.GetCollisionGeometriesForBody(self.plant.get_body(b))
                      if "wrist" not in self.plant.get_body(b).name()
                      and "mount" not in self.plant.get_body(b).name()]
        self.palm = [g for b in self.plant.GetBodyIndices(self.hand)
                     for g in self.plant.GetCollisionGeometriesForBody(self.plant.get_body(b))
                     if "wrist" in self.plant.get_body(b).name()]
        self.q_indices = [self.plant.get_joint(j).position_start() for j in self.plant.GetJointIndices(self.hand)
                          if self.plant.get_joint(j).num_positions()]
        self.lower = self.plant.GetPositionLowerLimits()[self.q_indices]
        self.upper = self.plant.GetPositionUpperLimits()[self.q_indices]

    @staticmethod
    def is_support(name):
        return "thumb" not in name and (name.endswith("_proximal") or name.endswith("_proximal_abd"))

    def support_links(self):
        return [g for g, name in self.links if self.is_support(name)]

    def query(self):
        return self.scene_graph.get_query_output_port().Eval(self.scene_graph.GetMyContextFromRoot(self.context))

    def set(self, q=None, pose=None):
        if q is not None:
            self.plant.SetPositions(self.pc, self.hand, q)
        if pose is not None:
            self.plant.SetPositions(self.pc, self.object, pose)

    def distance(self, a, b):
        query = self.query()
        return min(query.ComputeSignedDistancePairClosestPoints(x, y).distance for x in a for y in b)

    def clearances(self, q):
        """Per finger link: its distance to the object and (palm down) the table."""
        self.set(q)
        query = self.query()
        targets = self.object_geometries + (self.environment if self.params["scene"] == "palm_down" else [])
        return np.array([min(query.ComputeSignedDistancePairClosestPoints(g, t).distance for t in targets)
                         for g, _ in self.links])

    def self_penetration(self, q):
        self.set(q)
        query = self.query()
        inspector = query.inspector()
        deepest = 0.
        for pair in query.ComputePointPairPenetration():
            bodies = [self.plant.GetBodyFromFrameId(inspector.GetFrameId(g)) for g in (pair.id_A, pair.id_B)]
            if all(b.model_instance() == self.hand for b in bodies):
                deepest = max(deepest, pair.depth)
        return deepest


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("task")
    parser.add_argument("--clearance", type=float, default=0.003)
    parser.add_argument("--finger_support", action="store_true",
                        help="palm_up: the non-thumb fingers' first links (proximal, proximal_abd) at "
                             "the reference posture support the object with the palm (as the shelf "
                             "cube grasp): it is lowered onto them too, and they may touch it")
    parser.add_argument("--y", type=float, default=None, help="Object center world y (m) first")
    parser.add_argument("--yaw", type=float, default=0.,
                        help="Turn the reference object pose about world z by this (deg) first")
    args = parser.parse_args()
    spec = make_task_folders.TASKS[args.task]
    scene = Scene(args.task)
    q_ref = np.asarray(spec["start"]["q"], dtype=float)
    pose = np.asarray(spec["start"]["object"], dtype=float)
    if args.y is not None:
        pose[5] = args.y
    if args.yaw:
        from pydrake.all import RollPitchYaw
        turned = RotationMatrix(RollPitchYaw(0, 0, np.deg2rad(args.yaw))) @ RotationMatrix(
            Quaternion(pose[:4] / np.linalg.norm(pose[:4])))
        pose[:4] = turned.ToQuaternion().wxyz()
    kind = scene.params["object"]
    rotation = RotationMatrix(Quaternion(pose[:4] / np.linalg.norm(pose[:4]))).matrix()
    if scene.params["scene"] == "palm_down":
        pose[6] = support_depth(kind, rotation)
    else:
        # Fingers out of the way while finding the palm height (or, with
        # --finger_support, at the reference posture, their first links a
        # support too).
        scene.set(q=q_ref if args.finger_support else np.clip(np.zeros(20), scene.lower, scene.upper))
        support = scene.environment + (scene.support_links() if args.finger_support else [])
        for _ in range(50):
            scene.set(pose=pose)
            gap = scene.distance(scene.object_geometries, support)
            if abs(gap) < 1e-5:
                break
            pose[6] -= gap
        print(f"object rests on the palm tiles at z = {pose[6]:.4f} m (gap {gap*1e3:.3f} mm)")
    scene.set(pose=pose)
    allowance = scene.self_penetration(q_ref) + 1e-4
    # Supporting first links may touch the object (not penetrate it).
    minimum = np.array([0 if args.finger_support and scene.is_support(name) else args.clearance
                        for _, name in scene.links])
    # Several starts (the reference, the flat hand and blends): SLSQP from the
    # reference alone can stall with a link inside the object.
    flat = np.clip(np.zeros(20), scene.lower, scene.upper)
    best = None
    for blend in (0, .5, .8, 1):
        start = (1 - blend) * q_ref + blend * flat
        result = minimize(lambda q: np.sum((q - q_ref)**2), start, method="SLSQP",
                          bounds=list(zip(scene.lower, scene.upper)),
                          constraints=[{"type": "ineq", "fun": lambda q: scene.clearances(q) - minimum},
                                       {"type": "ineq", "fun": lambda q: allowance - scene.self_penetration(q)}],
                          options={"maxiter": 200, "ftol": 1e-10})
        q = np.clip(result.x, scene.lower, scene.upper)
        feasible = (scene.clearances(q) - minimum).min() >= -2e-4 and scene.self_penetration(q) <= allowance
        cost = np.sum((q - q_ref)**2)
        print(f"  start blend {blend}: {result.message}; feasible {feasible}, cost {cost:.4f}")
        if feasible and (best is None or cost < best[0]):
            best = (cost, q, result)
        if feasible and blend == 0:
            break
    if best is not None:
        _, q, result = best
    clear = scene.clearances(q)
    worst = int(np.argmin(clear))
    print(f"{args.task}: {result.message}; min clearance {clear.min()*1e3:.2f} mm "
          f"({scene.links[worst][1]}), |q - q_ref| = {np.linalg.norm(q - q_ref):.3f} rad, "
          f"self penetration {scene.self_penetration(q)*1e3:.2f} mm")
    if (clear - minimum).min() < -2e-4:
        raise SystemExit("fit failed: clearance not reached")
    folder = WUJI / args.task / "parameters"
    sim = (folder / "sim_params.yaml").read_text()
    sim = make_task_folders.set_key(sim, "q_init_wuji", make_task_folders.flow(q.tolist()))
    sim = make_task_folders.set_key(sim, "q_init_objects", f"[{make_task_folders.flow(pose.tolist())}]")
    (folder / "sim_params.yaml").write_text(sim)
    text = (folder / "task_params.yaml").read_text()
    (folder / "task_params.yaml").write_text(make_task_folders.set_key(text, "start_fitted", "true"))
    make_task_folders.make(args.task)


if __name__ == "__main__":
    main()
