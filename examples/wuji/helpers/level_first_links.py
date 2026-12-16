#!/usr/bin/env python3
"""Level the palm-up starts' first-link pads with the palm pads.

For each finger the MCP flexion is set so the top of its first-link glove
cover (r_<finger>_proximal_abd_cover) is as high as the palm pad over its MCP
(r_palm_<finger>_cover; the pinky, which has none, uses the ring finger's).
The other joints keep their values. Prints the change; --write stores it in
the task folders' sim_params.yaml q_init_wuji. Then check the object starts
(helpers/lift_glove_starts.py --dry_run): a raised finger can swing its curled
tip into the object (rod/palm_up: the index PIP was uncurled by hand).

  python3 examples/wuji/helpers/level_first_links.py [--write] [--only cube/palm_up ...]
"""
import argparse
from pathlib import Path
import re
import sys

import numpy as np
import trimesh
import yaml
from pydrake.all import Convex, Mesh, Role

WUJI = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(WUJI))
import model  # noqa: E402

TASKS = ("cube/palm_up", "jack/palm_up", "rod/palm_up")
# Finger: (MCP flexion index in q_init_wuji, the palm pad it is leveled with).
FINGERS = {"index_finger": (4, "palm_index"), "middle_finger": (8, "palm_middle"),
           "ring_finger": (12, "palm_ring"), "pinky": (16, "palm_ring")}


class Pads:
    def __init__(self, hand):
        self.model = model.HandModel(hand, with_cube=True,
                                     hand_model_path=model.ROOT / "urdf/wuji/urdf" / f"{hand}_glove.urdf")
        self.prefix = hand[0] + "_"
        self.meshes = {}

    def top(self, q, cover):
        """World z (m) of the highest vertex of a cover link's visual meshes."""
        self.model.set_state(np.asarray(q, float))
        plant = self.model.plant
        inspector = self.model.scene_graph.model_inspector()
        body = plant.GetBodyByName(self.prefix + cover + "_cover", self.model.hand_index)
        X_WB = plant.EvalBodyPoseInWorld(plant.GetMyContextFromRoot(self.model.context), body)
        top = -np.inf
        for geometry in inspector.GetGeometries(plant.GetBodyFrameIdOrThrow(body.index()),
                                                Role.kIllustration):
            shape = inspector.GetShape(geometry)
            if not isinstance(shape, (Mesh, Convex)):
                continue
            path = str(shape.source().path())
            if path not in self.meshes:
                self.meshes[path] = trimesh.load(path, force="mesh").vertices * shape.scale()
            X = X_WB.multiply(inspector.GetPoseInFrame(geometry))
            top = max(top, X.multiply(self.meshes[path].T)[2].max())
        return top


def level(pads, q):
    q = np.asarray(q, float).copy()
    for finger, (i, palm) in FINGERS.items():
        target = pads.top(q, palm)
        cover = finger + "_proximal_abd"

        def top(angle):
            trial = q.copy()
            trial[i] = angle
            return pads.top(trial, cover)

        low, high = -1.0, 1.0  # Raising the MCP raises the pad (palm up).
        for _ in range(30):
            middle = (low + high) / 2
            low, high = (middle, high) if top(middle) < target else (low, middle)
        print(f"  {finger:14s} MCP {q[i]:+.4f} -> {high:+.4f} rad: pad top "
              f"{1e3 * top(q[i]):.1f} -> {1e3 * top(high):.1f} mm (palm pad {1e3 * target:.1f})")
        q[i] = high
    return q


def main():
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument("--hand", default="right")
    parser.add_argument("--only", nargs="*", choices=TASKS, default=list(TASKS))
    parser.add_argument("--write", action="store_true")
    args = parser.parse_args()
    pads = Pads(args.hand)
    for task in args.only:
        path = WUJI / task / "parameters/sim_params.yaml"
        text = path.read_text()
        q = yaml.safe_load(text)["q_init_wuji"]
        print(task)
        new = level(pads, q)
        if args.write:
            changed = list(q)
            for i, _ in FINGERS.values():
                changed[i] = round(float(new[i]), 6)
            path.write_text(re.sub(r"^q_init_wuji: \[[^\]]*\]",
                                   "q_init_wuji: [" + ", ".join(repr(v) for v in changed) + "]",
                                   text, count=1, flags=re.M))


if __name__ == "__main__":
    main()
