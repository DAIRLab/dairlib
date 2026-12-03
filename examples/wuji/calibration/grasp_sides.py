"""grasp_sides.py [tag] [yaws...]: per shelf grasp (calibration/
right_shelf_grasp_<tag>_yaw<deg>.json) and finger, the cube face its closest
C3 contact sphere is on (+x/-x/+y/-y/+z/-z in the cube frame, with the gap in
mm), and the joint headroom for turning: how many degrees of cube yaw (+,
toward the substep goal) the finger can follow, and the yaw lever arm of a
pure push into the face (mm; + turns the cube toward the goal), its contact point carried
around the cube's vertical axis (linearized: dq = J^+ (z x r) per rad),
before a joint reaches its limit. Ends with the faces covered."""
import json
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
sys.path.insert(0, str(Path(__file__).resolve().parent))
from model import HandModel  # noqa: E402
from fit_shelf_grasp import HALF  # noqa: E402

HERE = Path(__file__).resolve().parent
FINGERS = ("thumb", "index", "middle", "ring", "pinky")
args = sys.argv[1:]
tag = args[0] if args and not args[0].isdigit() else "contact"
yaws = [int(a) for a in args if a.isdigit()] or [0, 15, 30, 45, 60, 75]
model = HandModel("right", with_cube=True)
plant, pc = model.plant, model.pc
spheres = json.load(open(HERE / "right_contact_spheres.json"))["spheres"]
lower, upper = model.lower, model.upper
for yaw_degrees in yaws:
    g = json.load(open(HERE / f"right_shelf_grasp_{tag}_yaw{yaw_degrees}.json"))
    q, c = np.array(g["joint_positions"]), np.array(g["cube_center"])
    yaw = np.radians(yaw_degrees)
    R = np.array([[np.cos(yaw), -np.sin(yaw), 0], [np.sin(yaw), np.cos(yaw), 0], [0, 0, 1]])
    model.set_state(q)
    out, faces = [], set()
    for f in range(5):
        S = [s for s in spheres if s["finger"] == f]
        p = np.array([plant.EvalBodyPoseInWorld(pc, plant.GetBodyByName(s["body"])).multiply(
            np.array(s["center"])) for s in S])
        local = (p - c) @ R
        excess = np.abs(local) - HALF
        gap = (np.linalg.norm(np.maximum(excess, 0), axis=1) + np.minimum(excess.max(1), 0)
               - np.array([s["radius"] for s in S]))
        i = int(np.argmin(gap))
        axis = int(np.argmax(excess[i]))
        face = ("+" if local[i, axis] > 0 else "-") + "xyz"[axis]
        faces.add(face)
        # Contact point velocity for a unit yaw rate about the cube's vertical
        # axis; the finger's joints that follow it.
        from pydrake.multibody.tree import JacobianWrtVariable
        J = plant.CalcJacobianTranslationalVelocity(
            pc, JacobianWrtVariable.kV, plant.GetBodyByName(S[i]["body"]).body_frame(),
            np.array(S[i]["center"]), plant.world_frame(), plant.world_frame())
        cols = [model.v_indices[4 * f + k] for k in range(4)]
        Jf = J[:, cols]
        rate = np.linalg.pinv(Jf) @ np.cross([0, 0, 1], p[i] - c)
        room = np.where(rate > 0, upper[4 * f:4 * f + 4] - q[4 * f:4 * f + 4],
                        q[4 * f:4 * f + 4] - lower[4 * f:4 * f + 4]) / np.maximum(np.abs(rate), 1e-9)
        k = int(np.argmin(room))
        # Yaw lever of a pure push into the face: ((p - c) x (-n))_z, mm;
        # + turns the cube toward the goal (CCW).
        n = R[:, axis] * np.sign(local[i, axis])
        lever = 1e3 * np.cross(p[i] - c, -n)[2]
        out.append("%s %s %4.1fmm %3.0fdeg lever %+5.1fmm" % (
            FINGERS[f][:5], face, 1e3 * gap[i], min(np.degrees(room[k]), 999), lever))
    print("yaw %3d | %s | faces %s" % (yaw_degrees, " | ".join(out), sorted(faces)))
