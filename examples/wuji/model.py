"""Shared Wuji model, palm frame, kinematics, and joint-limit-aware IK.

Fingertip order is thumb, index, middle, ring, pinky throughout the example.
The mount is welded at world translation zero. Both variants face palm-up
and extend toward world +Y. Lengths are meters, angles radians.
"""
from pathlib import Path
import xml.etree.ElementTree as ET
import numpy as np
from scipy.optimize import least_squares, minimize
from pydrake.all import (
    AddMultibodyPlantSceneGraph, CollisionFilterDeclaration, CoulombFriction, DiagramBuilder, GeometrySet,
    JacobianWrtVariable, MultibodyPlant, Parser, RigidTransform,
    RollPitchYaw, Sphere,
)

from parameters import ROOT, hand_configuration, load_parameters
FINGERS = ("thumb", "index_finger", "middle_finger", "ring_finger", "pinky")
TIP_RADIUS = 0.008
CUBE_SIZE = 0.05


def load_config(hand="right"):
    return hand_configuration(hand)


def add_hand(plant, hand="right", scene_graph=None, model_path=None):
    parser = Parser(plant, scene_graph) if scene_graph is not None else Parser(plant)
    model_path = Path(model_path) if model_path else ROOT / "urdf/wuji/urdf" / f"{hand}.urdf"
    index = parser.AddModels(str(model_path))[0]
    prefix = hand[0]
    rotation = RollPitchYaw(load_config(hand)["mount_rpy"])
    plant.WeldFrames(plant.world_frame(), plant.GetFrameByName(f"{prefix}_mount"), RigidTransform(rotation, [0, 0, 0]))
    tree = ET.parse(model_path)
    efforts = {joint.get("name"): float(joint.find("limit").get("effort"))
               for joint in tree.getroot().findall("joint") if joint.find("limit") is not None}
    for joint_index in plant.GetJointIndices(index):
        joint = plant.get_joint(joint_index)
        if joint.num_positions():
            plant.AddJointActuator(joint.name(), joint, efforts[joint.name()])
    if scene_graph is not None:
        # Real distal meshes remain collidable. The added spheres identify the
        # intended contact patch and match the reduced-order actor geometry.
        for finger in FINGERS:
            frame = plant.GetFrameByName(f"{prefix}_{finger}_tip")
            body = frame.body()
            plant.RegisterCollisionGeometry(body, frame.GetFixedPoseInBodyFrame(),
                                            Sphere(TIP_RADIUS), f"{finger}_tip_patch",
                                            CoulombFriction(0.8, 0.7))
        # The two serial MCP axes share a joint housing with the wrist.
        # Their convex meshes overlap by less than 1 mm in the upstream URDF.
        wrist = plant.GetBodyByName(f"{prefix}_wrist", index)
        wrist_geometries = GeometrySet(plant.GetCollisionGeometriesForBody(wrist))
        for finger in FINGERS:
            body = plant.GetBodyByName(f"{prefix}_{finger}_proximal_abd", index)
            scene_graph.collision_filter_manager().Apply(
                CollisionFilterDeclaration().ExcludeBetween(wrist_geometries,
                    GeometrySet(plant.GetCollisionGeometriesForBody(body))))
    return index


class HandModel:
    def __init__(self, hand="right", with_cube=False, hand_model_path=None, cube_model_path=None):
        self.hand = hand
        self.config = load_config(hand)
        self.non_tip_clearance = load_parameters("osc_params_file")["non_tip_clearance"]
        builder = DiagramBuilder()
        self.plant, self.scene_graph = AddMultibodyPlantSceneGraph(builder, 0.0)
        self.hand_index = add_hand(self.plant, hand, self.scene_graph, model_path=hand_model_path)
        self.cube_index = None
        if with_cube:
            cube_path = cube_model_path or ROOT.parents[1]/load_parameters("sim_params_file")["object_models"][0]
            self.cube_index = Parser(self.plant).AddModels(str(cube_path))[0]
        self.plant.Finalize()
        self.diagram = builder.Build()
        self.context = self.diagram.CreateDefaultContext()
        self.pc = self.plant.GetMyMutableContextFromRoot(self.context)
        self.frames = [self.plant.GetFrameByName(f"{hand[0]}_{name}_tip") for name in FINGERS]
        self.q_indices = [self.plant.get_joint(j).position_start()
                          for j in self.plant.GetJointIndices(self.hand_index)
                          if self.plant.get_joint(j).num_positions()]
        self.v_indices = [self.plant.get_joint(j).velocity_start()
                          for j in self.plant.GetJointIndices(self.hand_index)
                          if self.plant.get_joint(j).num_velocities()]
        self.lower = self.plant.GetPositionLowerLimits()[self.q_indices]
        self.upper = self.plant.GetPositionUpperLimits()[self.q_indices]
        self.velocity_limits = self.plant.GetVelocityUpperLimits()[self.v_indices]
        self.effort_limits = np.array([self.plant.get_joint_actuator(a).effort_limit()
                                      for a in self.plant.GetJointActuatorIndices(self.hand_index)])
        self.palm_geometries = self.plant.GetCollisionGeometriesForBody(
            self.plant.GetBodyByName(f"{hand[0]}_wrist", self.hand_index))
        inspector = self.scene_graph.model_inspector()
        self.tip_geometries = [next(g for g in self.plant.GetCollisionGeometriesForBody(f.body())
                                   if inspector.GetName(g).endswith("_tip_patch"))
                               for f in self.frames]
        self.hand_geometries = []
        inspector = self.scene_graph.model_inspector()
        for body_index in self.plant.GetBodyIndices(self.hand_index):
            body = self.plant.get_body(body_index)
            # Palm support may contact the cube. All moving finger links must
            # remain clear except for their dedicated spherical tip patches.
            if "wrist" in body.name():
                continue
            for geom in self.plant.GetCollisionGeometriesForBody(body):
                if not inspector.GetName(geom).endswith("_tip_patch"):
                    self.hand_geometries.append((geom, body))
        if with_cube:
            body = self.plant.GetBodyByName("cube", self.cube_index)
            self.cube_body = body
            self.cube_geometry = self.plant.GetCollisionGeometriesForBody(body)[0]
            self.set_cube([1, 0, 0, 0, *self.config["cube_position"]])
        self.set_state(self.config["initial_q"])

    def set_state(self, q, v=None):
        self.plant.SetPositions(self.pc, self.hand_index, q)
        self.plant.SetVelocities(self.pc, self.hand_index, np.zeros(20) if v is None else v)

    def set_cube(self, pose, velocity=None):
        self.plant.SetPositions(self.pc, self.cube_index, pose)
        self.plant.SetVelocities(self.pc, self.cube_index, np.zeros(6) if velocity is None else velocity)

    def positions(self, q=None):
        if q is not None:
            self.set_state(q)
        return np.array([f.CalcPoseInWorld(self.pc).translation() for f in self.frames])

    def jacobians(self):
        return np.array([self.plant.CalcJacobianTranslationalVelocity(
            self.pc, JacobianWrtVariable.kV, frame, np.zeros(3),
            self.plant.world_frame(), self.plant.world_frame())[:, self.v_indices]
            for frame in self.frames])

    def non_tip_distances(self):
        if self.cube_index is None:
            return []
        query = self.scene_graph.get_query_output_port().Eval(
            self.scene_graph.GetMyContextFromRoot(self.context))
        return [(query.ComputeSignedDistancePairClosestPoints(geom, self.cube_geometry), body)
                for geom, body in self.hand_geometries]

    def self_collision_free(self):
        query = self.scene_graph.get_query_output_port().Eval(
            self.scene_graph.GetMyContextFromRoot(self.context))
        inspector = query.inspector()
        for pair in query.ComputePointPairPenetration():
            bodies = [self.plant.GetBodyFromFrameId(inspector.GetFrameId(g))
                      for g in (pair.id_A, pair.id_B)]
            if pair.depth > 1e-5 and all(b.model_instance() == self.hand_index for b in bodies):
                return False
        return True

    def solve_ik(self, targets, seed=None, clearance=None, tolerance=0.0015):
        clearance = self.non_tip_clearance if clearance is None else clearance
        targets = np.asarray(targets, dtype=float)
        if targets.shape != (5, 3) or not np.isfinite(targets).all():
            raise ValueError("IK requires five finite XYZ fingertip targets")
        seed = np.asarray(self.config["initial_q"] if seed is None else seed)
        q = np.clip(seed, self.lower + 1e-6, self.upper - 1e-6).copy()
        # Independent four-joint chains give a fast bounded first solution.
        for i in range(5):
            sl = slice(4*i, 4*i+4)
            def residual(x):
                q[sl] = x
                return self.positions(q)[i] - targets[i]
            result = least_squares(residual, q[sl], bounds=(self.lower[sl], self.upper[sl]),
                                   xtol=1e-10, ftol=1e-10, gtol=1e-10, max_nfev=100)
            q[sl] = result.x
        self.set_state(q)
        def clearances(x):
            self.set_state(x)
            return np.array([pair.distance - clearance for pair, _ in self.non_tip_distances()])
        if self.cube_index is not None and np.min(clearances(q), initial=np.inf) < 0:
            def cost(x):
                error = (self.positions(x) - targets).reshape(-1)
                return 1e5 * error @ error + np.sum((x - seed)**2)
            result = minimize(cost, q, method="SLSQP", bounds=list(zip(self.lower, self.upper)),
                              constraints=[{"type": "ineq", "fun": clearances}],
                              options={"maxiter": 80, "ftol": 1e-8})
            q = result.x
        error = np.linalg.norm(self.positions(q) - targets, axis=1)
        distances = clearances(q) if self.cube_index is not None else np.array([0])
        if np.max(error) > tolerance or np.min(distances) < -1e-5:
            raise ValueError(f"Unreachable or non-tip collision: tip errors {error.tolist()}, clearance residual {np.min(distances):.4g}")
        if not self.self_collision_free():
            raise ValueError("Full-hand IK has a finger self collision")
        return q.copy()

    def reposition_path(self, targets, start=None, knots=31):
        """Simultaneous Cartesian approach; certify every knot with full-hand IK.

        Reject paths through the cube, non-tip links, or other tip spheres.
        The OSC also enforces non-tip distance constraints between the knots.
        """
        seed = np.asarray(self.config["flat_q"] if start is None else start)
        origin = self.positions(seed).copy()
        targets = np.asarray(targets).reshape(5, 3)
        path = []
        for fraction in np.linspace(0, 1, knots):
            xyz = origin + fraction * (targets-origin)
            if self.cube_index is not None:
                cube_pose = self.plant.EvalBodyPoseInWorld(self.pc, self.cube_body)
                local = (cube_pose.rotation().matrix().T @ (xyz-cube_pose.translation()).T).T
                delta = np.abs(local)-CUBE_SIZE/2
                distance = np.linalg.norm(np.maximum(delta, 0), axis=1) + np.minimum(np.max(delta, axis=1), 0)
                if np.min(distance) < TIP_RADIUS-.0002:
                    raise ValueError("Simultaneous fingertip approach intersects the cube")
            for i in range(5):
                for j in range(i):
                    if np.linalg.norm(xyz[i]-xyz[j]) < 2*TIP_RADIUS:
                        raise ValueError("Simultaneous approach crosses fingertip spheres")
            seed = self.solve_ik(xyz, seed)
            query = self.scene_graph.get_query_output_port().Eval(
                self.scene_graph.GetMyContextFromRoot(self.context))
            if any(query.ComputeSignedDistancePairClosestPoints(tip, palm).distance < -.0002
                   for tip in self.tip_geometries for palm in self.palm_geometries):
                raise ValueError("Simultaneous fingertip approach intersects the URDF palm")
            path.append(seed.copy())
        return np.asarray(path)
