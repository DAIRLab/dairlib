#!/usr/bin/env python3
"""Regenerate FK workspace bounds and opening/initial postures from the URDFs.

Run from any working directory after preparing model assets. Screening bounds
are followed by runtime bounded IK; no Cartesian box is treated as an exact
reachable set. The cube location avoids the wrist mount and finger housings.
"""
import json
import numpy as np
import trimesh
from scipy.optimize import least_squares
from scipy.spatial import ConvexHull
from scipy.spatial.transform import Rotation
from pydrake.all import MultibodyPlant, Parser, RigidTransform, RollPitchYaw, RotationMatrix
import sys
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))  # examples/wuji: model
from model import ROOT, FINGERS, CUBE_SIZE


def calibrate(side):
    prefix = side[0]
    def build(rotation):
        plant = MultibodyPlant(0)
        Parser(plant).AddModels(str(ROOT/"urdf/wuji/urdf"/f"{side}.urdf"))
        plant.WeldFrames(plant.world_frame(), plant.GetFrameByName(f"{prefix}_mount"),
                         RigidTransform(RotationMatrix(rotation), [0, 0, 0]))
        plant.Finalize()
        return plant, plant.CreateDefaultContext()

    base = RollPitchYaw(np.pi/2, 0, 0) if side == "right" else RollPitchYaw(-np.pi/2, 0, np.pi)
    plant, context = build(base.ToRotationMatrix().matrix())
    mesh = trimesh.load(str(ROOT/"urdf/wuji/meshes"/side/f"{prefix}_wrist.obj"))
    pose = plant.GetFrameByName(f"{prefix}_wrist").CalcPoseInWorld(context)
    vertices = (pose.rotation().matrix()@mesh.vertices.T).T+pose.translation()
    hull = ConvexHull(vertices)
    # Level the largest upward-facing planar hull patch, the broad palm face.
    # Drake uses this URDF mesh hull for rigid collision in the simulator.
    patches = {}
    for ids, plane in zip(hull.simplices, hull.equations):
        if plane[2] < .5:
            continue
        a, b, c = vertices[ids]
        area = np.linalg.norm(np.cross(b-a, c-a))/2
        key = tuple(np.round(plane, 5))
        total, normal = patches.get(key, (0, np.zeros(3)))
        patches[key] = (total+area, normal+area*plane[:3])
    _, normal = max(patches.values(), key=lambda patch: patch[0])
    normal /= np.linalg.norm(normal)
    axis = np.cross(normal, [0, 0, 1])
    angle = np.arccos(normal[2])
    level = Rotation.from_rotvec(axis/np.linalg.norm(axis)*angle).as_matrix()
    mount = level@base.ToRotationMatrix().matrix()
    plant, context = build(mount)
    vertices = (level@vertices.T).T
    lower, upper = vertices.min(0), vertices.max(0)
    top = upper[2]
    surface = vertices[np.abs(vertices[:, 2]-top) < 2e-6, :2]
    boundary = ConvexHull(surface)
    support = surface[boundary.vertices]
    # Supported placement with room for the URDF's finger mounting housings.
    center = np.mean(support, axis=0)
    edges = np.roll(support, -1, axis=0)-support
    offsets = center-support
    margins = (edges[:, 0]*offsets[:, 1]-edges[:, 1]*offsets[:, 0])/np.linalg.norm(edges, axis=1)
    assert np.min(margins) > .005
    frames = [plant.GetFrameByName(f"{prefix}_{finger}_tip") for finger in FINGERS]
    def positions(q):
        plant.SetPositions(context,q)
        return np.array([frame.CalcPoseInWorld(context).translation() for frame in frames])
    q_lower, q_upper = plant.GetPositionLowerLimits(), plant.GetPositionUpperLimits()
    flat = least_squares(lambda q: np.r_[20*(positions(q)[:,2]-top),.015*q],
        np.zeros(20),bounds=(q_lower,q_upper),max_nfev=150).x
    initial = np.tile([.08,0,1,.7],5)
    initial[:4] = flat[:4]+[.1,0,.3,.2]
    rng = np.random.default_rng(0)
    samples = np.array([positions(rng.uniform(q_lower,q_upper)) for _ in range(1500)])
    config = dict(hand=side, mount_rpy=RollPitchYaw(RotationMatrix(mount)).vector().tolist(),
        palm_support_polygon=support.tolist(),fingertip_order=["thumb","index","middle","ring","pinky"],
        palm_center=((lower+upper)/2).tolist(),palm_size=(upper-lower).tolist(),palm_top=float(top),
        cube_position=[*center.tolist(),float(top+CUBE_SIZE/2+.00005)],
        initial_q=initial.tolist(),flat_q=flat.tolist(),flat_positions=positions(flat).tolist(),
        initial_positions=positions(initial).tolist(),joint_lower=q_lower.tolist(),joint_upper=q_upper.tolist(),
        workspace_lower=(samples.min(0)-.003).tolist(),workspace_upper=(samples.max(0)+.003).tolist(),
        workspace_note="FK screening bounds from 1500 deterministic joint-limit samples; every issued target must also pass bounded full-hand IK and non-tip collision checks.")
    path = ROOT/"calibration"/f"{side}_kinematics.json"
    path.write_text(json.dumps(config, indent=2)+"\n")
    # Keep the real mounting housings clear of every supported yaw stage.
    # First open the proximal flexion axis, then solve the other three joints
    # for the nearest palm-plane tip posture. Independent chains make this
    # bounded search deterministic and avoid local constrained-IK minima.
    from model import HandModel
    model = HandModel(side, with_cube=True)
    cube_center = [*center, top+CUBE_SIZE/2]
    def clearance(q, finger):
        model.set_state(q)
        distance = np.inf
        for yaw in np.linspace(0, np.pi/2, 9):
            model.set_cube([np.cos(yaw/2), 0, 0, np.sin(yaw/2), *cube_center])
            distance = min(distance, min(pair.distance for pair, body in model.non_tip_distances()
                                         if finger in body.name()))
        return distance
    for i, finger in enumerate(FINGERS):
        start = 4*i
        seed = flat[start+1:start+4].copy()
        for flexion in np.arange(flat[start], q_lower[start], -.005):
            flat[start] = flexion
            def residual(x):
                flat[start+1:start+4] = x
                return np.r_[20*(positions(flat)[i, 2]-top), .015*x]
            result = least_squares(residual, seed,
                                   bounds=(q_lower[start+1:start+4], q_upper[start+1:start+4]),
                                   max_nfev=100, xtol=1e-10, ftol=1e-10, gtol=1e-10)
            flat[start+1:start+4] = result.x
            if clearance(flat, finger) >= .0008:
                break
        else:
            raise RuntimeError(f"No collision-free open posture for {side} {finger}")
    initial = flat.copy()
    for i in range(5):
        initial[4*i+2:4*i+4] += [.3, .2] if i == 0 else [1, .7]
    initial = np.clip(initial, q_lower, q_upper)
    for fraction in np.linspace(0, 1, 9):
        q = initial*(1-fraction)+flat*fraction
        assert all(clearance(q, finger) >= .0007 for finger in FINGERS)
        assert model.self_collision_free()
    config.update(flat_q=flat.tolist(), initial_q=initial.tolist(),
                  flat_positions=positions(flat).tolist(), initial_positions=positions(initial).tolist())
    path.write_text(json.dumps(config, indent=2)+"\n")


if __name__ == "__main__":
    for side in ("right","left"):
        calibrate(side)
