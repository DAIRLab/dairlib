#!/usr/bin/env python3
"""Writes the two tuning stages' sim and goal params (test/stages/<stage>/).

Every stage reuses the example's sim_params.yaml and goal_params.yaml and
changes only:
  sim:  q_init_objects (cube start) and q_init_franka (IK so the end-effector
        ball sits behind the cube, oriented as the C3 controller's tilt target)
  goal: fixed_target_positions / fixed_target_orientations

Stage a: cube at the example's start (0.355, 0.20) -> goal (0.355, 0.37), i.e.
         aligned in y with the ramp's base (its low edge is y = 0.33; a cube
         center at 0.37 puts the cube face on that line), same x, no rotation.
         Push direction +y.
Stage b: cube at the ramp's base, centered on the ramp (0.48, 0.37) -> goal the
         first landing's center (0.48, 0.16, z = 0.02696 + 0.04). Push -y.
"""
import os
import re

import numpy as np
import yaml
from pydrake.all import (AddMultibodyPlantSceneGraph, DiagramBuilder,
                         InverseKinematics, PackageMap, Parser, Quaternion,
                         RigidTransform, RollPitchYaw, RotationMatrix, Solve,
                         AngleAxis)

ROOT = '/home/ericcui/dairlib'
HERE = os.path.dirname(os.path.abspath(__file__))
PARAMS = f'{ROOT}/examples/sampling_c3/block_ramp/parameters'
DRAKE_MODELS = ('/home/ericcui/.cache/bazel/_bazel_ericcui/'
                '5030447107993795c886e84826364dbb/external/drake_models')

BALL_R = 0.0195     # end_effector_tip sphere radius
HALF = 0.04         # cube half width
GAP = 0.01          # ball surface to cube face
TABLE_Z = -0.029
REST_Z = 0.011      # cube center resting on the table
LANDING1_Z = TABLE_Z + 0.055956919 + HALF
TOP_Z = TABLE_Z + 0.167870757 + HALF
TILT_DEG = 10.0     # reposition_params.max_tilt_angle
TILT_R = (0.35, 0.65)  # controller params tilt_ee_radius_limits

STAGES = {
    # name: (cube start xyz, goal xyz, push direction (unit, horizontal))
    'a': ((0.355, 0.20, REST_Z), (0.355, 0.37, REST_Z), (0, 1)),
    'b': ((0.48, 0.37, REST_Z), (0.48, 0.16, LANDING1_Z), (0, -1)),
    # Long climb (added to expose lateral EE oscillation): first landing ->
    # top platform center (the example's goal position), two inclines.
    'c': ((0.48, 0.16, LANDING1_Z), (0.48, -0.28, TOP_Z), (0, -1)),
    # Same as b/c on the 0.20 m wide ramp (centerline x = 0.53, near edge kept
    # at x = 0.43); a/b/c above are the 0.10 m ramp at x = 0.48, kept so their
    # old runs still analyze against the right goals.
    'b2': ((0.53, 0.37, REST_Z), (0.53, 0.16, LANDING1_Z), (0, -1)),
    'c2': ((0.53, 0.16, LANDING1_Z), (0.53, -0.28, TOP_Z), (0, -1)),
    # In-place yaw on the table at the example's start (the landings and top
    # platform are 0.10 m long, shorter than the cube's 0.113 m diagonal).
    # Extra fields: goal yaw (deg), EE offset to the right of the push
    # direction (m; + makes a +y push turn the cube CCW), duration (s).
    'r90': ((0.355, 0.20, REST_Z), (0.355, 0.20, REST_Z), (0, 1), 90, 0.025, 10),
    'r180': ((0.355, 0.20, REST_Z), (0.355, 0.20, REST_Z), (0, 1), 180, 0.025, 15),
}


def tilt(ee, obj):
    """LLMC3Controller tilt target (tilt_ee_away_from_object)."""
    if not (TILT_R[0] <= np.linalg.norm(ee[:2]) <= TILT_R[1]):
        return RotationMatrix()
    h = np.array([ee[0] - obj[0], ee[1] - obj[1], 0.])
    if np.linalg.norm(h) < 1e-9:
        return RotationMatrix()
    axis = np.cross([0, 0, 1.], h / np.linalg.norm(h))
    return RotationMatrix(AngleAxis(np.deg2rad(TILT_DEG), axis))


def solve_ik(p_tip, R_tip, q_nominal):
    builder = DiagramBuilder()
    plant, _ = AddMultibodyPlantSceneGraph(builder, 0.0)
    parser = Parser(plant)
    parser.package_map().Remove('drake_models')
    parser.package_map().Add('drake_models', DRAKE_MODELS)
    parser.AddModels(f'{DRAKE_MODELS}/franka_description/urdf/panda_arm.urdf')
    parser.AddModels(f'{ROOT}/examples/sampling_c3/urdf/end_effector_full.urdf')
    plant.WeldFrames(plant.world_frame(), plant.GetFrameByName('panda_link0'))
    plant.WeldFrames(plant.GetFrameByName('panda_link7'),
                     plant.GetFrameByName('end_effector_flange'),
                     RigidTransform(RollPitchYaw(3.1415, 0, 0), [0, 0, 0.107]))
    plant.Finalize()
    tip = plant.GetFrameByName('end_effector_tip')
    best = None
    for seed in range(20):
        ik = InverseKinematics(plant)
        q = ik.q()
        ik.AddPositionConstraint(tip, [0, 0, 0], plant.world_frame(),
                                 p_tip - 1e-4, p_tip + 1e-4)
        ik.AddOrientationConstraint(plant.world_frame(), R_tip, tip,
                                    RotationMatrix(), 1e-3)
        prog = ik.get_mutable_prog()
        prog.AddQuadraticErrorCost(np.eye(7), q_nominal, q)
        prog.AddQuadraticErrorCost(10 * np.eye(1), np.array([1.1]), q[1:2])  # OSC joint2
        guess = q_nominal + (0 if seed == 0 else
                             np.random.default_rng(seed).normal(0, .3, 7))
        prog.SetInitialGuess(q, guess)
        r = Solve(prog)
        if r.is_success():
            sol = r.GetSolution(q)
            cost = np.sum((sol - q_nominal) ** 2)
            if best is None or cost < best[1]:
                best = (sol, cost)
    assert best is not None, f'IK failed for {p_tip}'
    ctx = plant.CreateDefaultContext()
    plant.SetPositions(ctx, best[0])
    X = plant.CalcRelativeTransform(ctx, plant.world_frame(), tip)
    print('  IK tip', np.round(X.translation(), 4), 'err',
          np.linalg.norm(X.translation() - p_tip))
    return best[0]


def main():
    sim = yaml.safe_load(open(f'{PARAMS}/sim_params.yaml'))
    goal_src = open(f'{PARAMS}/goal_params.yaml').read()
    q_nom = np.array(sim['q_init_franka'])
    for name, (cube, goal, d, *extra) in STAGES.items():
        yaw_deg, offset, dur = extra + [0, 0.0, None][len(extra):]
        cube, goal, d = np.array(cube), np.array(goal), np.array(d, float)
        ee = cube.copy()
        ee[:2] -= d * (HALF + BALL_R + GAP)
        ee[:2] += offset * np.array([d[1], -d[0]])
        h = np.deg2rad(yaw_deg) / 2
        goal_quat = [float(np.cos(h)), 0.0, 0.0, float(np.sin(h))]
        print(f'stage {name}: cube {cube} goal {goal} ee {ee}')
        R = tilt(ee, cube)
        q = solve_ik(ee, R, q_nom)
        ee_quat = R.ToQuaternion().wxyz().tolist()
        out = f'{HERE}/stages/{name}'
        os.makedirs(out, exist_ok=True)
        s = dict(sim)
        s['q_init_franka'] = [float(round(x, 5)) for x in q]
        s['q_init_objects'] = [[1.0, 0.0, 0.0, 0.0] + [float(x) for x in cube]]
        with open(f'{out}/sim_params.yaml', 'w') as f:
            f.write(f'# Generated by test/make_stages.py (stage {name}).\n')
            yaml.safe_dump(s, f, default_flow_style=None, sort_keys=False)
        g, n = re.subn(
            r'^fixed_target_positions:.*$',
            f'fixed_target_positions: [[{goal[0]}, {goal[1]}, {goal[2]:.9f}]]',
            goal_src, flags=re.M)
        assert n == 1
        # (stage c keeps the example goal position, so g may equal goal_src)
        # wxyz; the example's [0, 0, 0, 1] is a 180-degree yaw. No rotation:
        g2 = g.replace('fixed_target_orientations: [[0.0, 0.0, 0.0, 1.0]]',
                       'fixed_target_orientations: [[' +
                       ', '.join(f'{x:.9g}' for x in goal_quat) + ']]')
        assert g2 != g
        g = g2
        with open(f'{out}/goal_params.yaml', 'w') as f:
            f.write(f'# Generated by test/make_stages.py (stage {name}).\n' + g)
        with open(f'{out}/stage.yaml', 'w') as f:
            yaml.safe_dump({'cube_start': cube.tolist(), 'goal': goal.tolist(),
                            'goal_quat_wxyz': goal_quat,
                            'duration': dur or (15 if name.startswith('c') else 10),
                            'ee_start': ee.tolist(), 'ee_quat_wxyz': ee_quat},
                           f,
                           default_flow_style=None)


if __name__ == '__main__':
    main()
