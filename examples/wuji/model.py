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

from parameters import ROOT, hand_configuration, load_parameters, task_params
FINGERS = ("thumb", "index_finger", "middle_finger", "ring_finger", "pinky")
TIP_RADIUS = 0.008
CUBE_SIZE = 0.04
CUBE_FILLET_RADIUS = 0.005
# Jack and rod geometry (urdf/jack/make_jack.py, urdf/rod/make_rod.py; as
# kJack*/kRod* in wuji_utils.h): jack capsule radius and arm half length
# (center to capsule-end sphere center; arms along body x, y, z); rod half
# extents (long axis body x) and fillet radius.
JACK_RADIUS, JACK_HALF_LENGTH = 0.0071428571428571, 0.0178571428571429
ROD_HALF, ROD_FILLET_RADIUS = np.array([0.105, 0.01, 0.01]), 0.003


def object_signed_distance(kind, points):
    """Signed distance (m) of object-frame points (N x 3) to the object's
    surface (negative inside), as ObjectSignedDistance in wuji_utils.cc."""
    p = np.atleast_2d(np.asarray(points, dtype=float))
    if kind in ("cube", "rod"):
        half, fillet = ((np.full(3, CUBE_SIZE/2), CUBE_FILLET_RADIUS) if kind == "cube"
                        else (ROD_HALF, ROD_FILLET_RADIUS))
        d = np.abs(p) - (half - fillet)
        return np.linalg.norm(np.maximum(d, 0), axis=1) + np.minimum(np.max(d, axis=1), 0) - fillet
    if kind != "jack":
        raise ValueError(f"Unknown object {kind}")
    distances = []
    for axis in range(3):
        closest = np.zeros_like(p)
        closest[:, axis] = np.clip(p[:, axis], -JACK_HALF_LENGTH, JACK_HALF_LENGTH)
        distances.append(np.linalg.norm(p - closest, axis=1) - JACK_RADIUS)
    return np.min(distances, axis=0)


def support_depth(kind, rotation):
    """How far the object's lowest point lies below its center (m) at this
    body-to-world rotation: the center height above a flat support it rests on."""
    up = np.asarray(rotation, dtype=float)[2, :]  # world z in body coordinates
    if kind == "cube":
        return (CUBE_SIZE/2 - CUBE_FILLET_RADIUS) * np.abs(up).sum() + CUBE_FILLET_RADIUS
    if kind == "rod":
        return (ROD_HALF - ROD_FILLET_RADIUS) @ np.abs(up) + ROD_FILLET_RADIUS
    if kind == "jack":
        return JACK_HALF_LENGTH * np.abs(up).max() + JACK_RADIUS
    raise ValueError(f"Unknown object {kind}")


def object_description(kind):
    """The object's geometry for prompts and the joint-model details."""
    if kind == "cube":
        return {"object": "cube", "cube_size_m": CUBE_SIZE, "fillet_radius_m": CUBE_FILLET_RADIUS}
    if kind == "jack":
        return {"object": "jack: three orthogonal capsules through its model origin along its body x, y and z "
                          "axes", "capsule_radius_m": JACK_RADIUS,
                "capsule_end_center_distance_m": JACK_HALF_LENGTH,
                "arm_reach_from_center_m": JACK_HALF_LENGTH + JACK_RADIUS}
    if kind == "rod":
        return {"object": "rod: rectangular prism with filleted edges, long axis = body x",
                "size_m": (2*ROD_HALF).tolist(), "fillet_radius_m": ROD_FILLET_RADIUS}
    raise ValueError(f"Unknown object {kind}")


def load_config(hand="right"):
    return hand_configuration(hand)


def table_world_pose(hand="right", grasp=""):
    """The palm-down table scene: a palm_down task folder's hand pose
    (task_params.yaml, after parameters.use_task), or grasp "table<suffix>" (as
    the controllers' --grasp): the hand's world pose from
    calibration/<hand>_table_grasp<suffix>.json (applied before the mount, as
    AddHand); else None (the palm-up scene)."""
    task = task_params()
    if task["scene"] == "palm_down":
        return RigidTransform(RollPitchYaw(task["hand_rpy"]), task["hand_xyz"])
    if not grasp or not grasp.startswith("table"):
        return None
    import json
    data = json.loads((ROOT / "calibration" / f"{hand}_table_grasp{grasp[5:]}.json").read_text())
    return RigidTransform(RollPitchYaw(data["hand_rpy"]), data["hand_xyz"])


def add_hand(plant, hand="right", scene_graph=None, model_path=None, world_pose=None):
    """world_pose: an extra RigidTransform applied before the mount (the
    table scene: the palm-up hand frame placed palm down above a table)."""
    parser = Parser(plant, scene_graph) if scene_graph is not None else Parser(plant)
    model_path = Path(model_path) if model_path else ROOT / "urdf/wuji/urdf" / f"{hand}.urdf"
    index = parser.AddModels(str(model_path))[0]
    prefix = hand[0]
    rotation = RollPitchYaw(load_config(hand)["mount_rpy"])
    mount = RigidTransform(rotation, [0, 0, 0])
    if world_pose is not None:
        mount = world_pose.multiply(mount)
    plant.WeldFrames(plant.world_frame(), plant.GetFrameByName(f"{prefix}_mount"), mount)
    tree = ET.parse(model_path)
    efforts = {joint.get("name"): float(joint.find("limit").get("effort"))
               for joint in tree.getroot().findall("joint") if joint.find("limit") is not None}
    for joint_index in plant.GetJointIndices(index):
        joint = plant.get_joint(joint_index)
        if joint.num_positions():
            plant.AddJointActuator(joint.name(), joint, efforts[joint.name()])
    if scene_graph is not None:
        # Legacy IK metadata. Physical simulation uses only the URDF meshes;
        # direct joint-proposal collision screening ignores these patches.
        for finger in FINGERS:
            frame = plant.GetFrameByName(f"{prefix}_{finger}_tip")
            body = frame.body()
            plant.RegisterCollisionGeometry(body, frame.GetFixedPoseInBodyFrame(),
                                            Sphere(TIP_RADIUS), f"{finger}_tip_patch",
                                            CoulombFriction(0.8, 0.7))

    return index


class HandModel:
    def __init__(self, hand="right", with_cube=False, hand_model_path=None, cube_model_path=None,
                 world_pose=None, *, glove_covers=False):
        """world_pose: the table scene's hand pose (table_world_pose), else palm up."""
        self.hand = hand
        urdf_name = f"{hand}_glove.urdf" if glove_covers else f"{hand}.urdf"
        self.hand_model_path = (Path(hand_model_path) if hand_model_path
                                else ROOT / "urdf/wuji/urdf" / urdf_name)
        self.world_pose = world_pose
        self.object_kind = task_params()["object"]
        self.config = load_config(hand)
        self.non_tip_clearance = load_parameters("osc_params_file")["non_tip_clearance"]
        builder = DiagramBuilder()
        self.plant, self.scene_graph = AddMultibodyPlantSceneGraph(builder, 0.0)
        self.hand_index = add_hand(self.plant, hand, self.scene_graph, model_path=self.hand_model_path,
                                   world_pose=world_pose)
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
        self.joint_names = [self.plant.get_joint(j).name()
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
            # One geometry for the cube and rod, the jack's three capsules.
            self.cube_geometries = self.plant.GetCollisionGeometriesForBody(body)
            self.cube_geometry = self.cube_geometries[0]
            self.set_cube(self.config["initial_cube_pose"])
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
        # Per hand link, its closest object geometry.
        return [(min((query.ComputeSignedDistancePairClosestPoints(geom, g) for g in self.cube_geometries),
                     key=lambda pair: pair.distance), body)
                for geom, body in self.hand_geometries]

    def self_collision_free(self):
        query = self.scene_graph.get_query_output_port().Eval(
            self.scene_graph.GetMyContextFromRoot(self.context))
        inspector = query.inspector()
        for pair in query.ComputePointPairPenetration():
            # Extra legacy IK tip patches are not part of URDF physics.
            # Joint proposals are screened against actual CAD self contacts.
            if any(isinstance(inspector.GetShape(g), Sphere) for g in (pair.id_A, pair.id_B)):
                continue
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
                distance = object_signed_distance(self.object_kind, local)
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
