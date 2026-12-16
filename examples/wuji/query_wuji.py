#!/usr/bin/env python3
"""Wuji LLM samples/subgoals using the shared query_LLM retry/LCM pipeline."""
from pathlib import Path
import copy
import json
import re
import sys
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "systems" / "llm"))
import query_LLM as base
from model import (ROOT, CUBE_SIZE, HandModel, object_description, support_depth,
                   table_world_pose)
from parameters import current_task, load_parameters, task_params, use_task
from hand_context import hand_sdf_context, object_files_context, thumb_reach_context

# The trifinger_LLM output contract with a joint sample in place of the
# fingertip sample locations: one sample line, then each object's goal lines.
JOINT_OUTPUT_LINES = ("joint sample: [q1, q2, ..., q20]\n"
                      "object 0 goal orientation: [w0, x0, y0, z0]\n"
                      "object 0 goal position: [x0, y0, z0]")
JOINT_SAMPLE_FORMAT = ("Return exactly 3 lines:\n" + JOINT_OUTPUT_LINES +
                       "\nThe joint sample is twenty joint angles in radians in the supplied joint_names order.")
RESPONSE_KEYS = ("joint sample", "object 0 goal orientation", "object 0 goal position")


def joint_vector(values, label="Joint sample"):
    if (not isinstance(values, list) or len(values) != 20 or
            any(isinstance(x, bool) or not isinstance(x, (int, float)) for x in values)):
        raise ValueError(f"{label} requires exactly twenty numeric joint values")
    result = np.asarray(values, dtype=float)
    if not np.isfinite(result).all():
        raise ValueError(f"{label} must contain finite joint values")
    return result


def decode_joint_response(text):
    """The response's joint sample, cube goal, and (PD) trajectory fields.
    Lines `joint sample: [...]`, `object 0 goal orientation: [...]` and
    `object 0 goal position: [...]` (the trifinger_LLM contract), after an
    optional trajectory JSON code block; a single JSON object with those keys
    (the reduced-model prompts) is also accepted."""
    cleaned = re.sub(r"<think>.*?</think>", "", text, flags=re.S)
    decoder = json.JSONDecoder()
    data = {}
    position = 0
    while (start := cleaned.find("{", position)) >= 0:
        try:
            value, end = decoder.raw_decode(cleaned[start:])
        except json.JSONDecodeError:
            position = start + 1
            continue
        position = start + end
        if isinstance(value, dict) and (set(RESPONSE_KEYS) & value.keys() or
                                        {"trajectory", "knots", "dt", "knot_dt"} & value.keys()):
            data.update(value)
    for key in RESPONSE_KEYS:
        found = re.findall(r'"?' + re.escape(key) + r'"?\s*:\s*(\[[^\[\]]*\])', cleaned, flags=re.I)
        if found:
            try:
                data[key] = json.loads(found[-1])
            except json.JSONDecodeError as error:
                raise ValueError(f"{key} must be a list of numbers. " + JOINT_SAMPLE_FORMAT) from error
    if not all(key in data for key in RESPONSE_KEYS):
        raise ValueError(JOINT_SAMPLE_FORMAT)
    return data


# The controller moves the hand to the sample along a collision-free path and
# projects a slightly penetrating sample out of the cube; reject only samples
# deep inside it (the LLM gets the reason and retries).
MAX_SAMPLE_PENETRATION = .003


def parse_joint_proposal(text, hand_model, actual_msg=None, reposition=True,
                         request_state=None):
    """request_state: the 53-entry measured state the prompt was built from
    (else the latest message's). reposition: the full model, where the
    controller plans collision-free joint paths with the cube resting in the
    fingers; False: the reduced model's palm-supported subgoal rules."""
    if not text:
        return None
    data = decode_joint_response(text)
    try:
        parsed = {"joint_sample": data["joint sample"],
                  "objects_quat": [data["object 0 goal orientation"]],
                  "objects_pos": [data["object 0 goal position"]]}
    except KeyError as error:
        raise ValueError(JOINT_SAMPLE_FORMAT) from error
    state = (np.asarray(request_state, dtype=float) if request_state is not None
             else np.asarray(actual_msg.state, dtype=float) if actual_msg is not None else None)
    if reposition and state is not None and current_task():
        validate_task_subgoal(parsed, state)
    elif reposition and state is not None:
        validate_supported_subgoal(parsed, state)
    else:
        validate_stable_subgoal(parsed, hand_model.config)
    q = joint_vector(parsed["joint_sample"])
    if np.any(q < hand_model.lower-1e-9) or np.any(q > hand_model.upper+1e-9):
        raise ValueError("Joint sample violates URDF joint limits")
    if state is not None:
        hand_model.set_cube(state[20:27])
    if reposition:
        hand_model.set_state(q)
        worst = min(((pair.distance, body.name()) for pair, body in hand_model.non_tip_distances()),
                    default=(1., ""))
        if state is not None and worst[0] < -MAX_SAMPLE_PENETRATION:
            raise ValueError(f"Joint sample penetrates the {hand_model.object_kind} by {-1e3*worst[0]:.1f} mm at "
                             f"{worst[1]}; at most {1e3*MAX_SAMPLE_PENETRATION:g} mm is projected out")
    else:
        hand_model.set_state(q)
        if not hand_model.self_collision_free():
            raise ValueError("Joint sample has a hand self collision")
    tips = hand_model.positions(q)
    # FK is compatibility metadata for the shared provider/broadcast pipeline;
    # the LLM supplies joint angles and no IK is run on its response.
    parsed.update(joint_sample=q.tolist(), samples_xyz=tips.tolist(),
                  sample_xy=tips[0, :2].tolist(), sample_z=float(tips[0, 2]))
    return parsed


def parse_reduced_subgoal(text, hand_model, actual_msg, max_yaw_degrees):
    """Joint posture preference and cube yaw goal for contact-constrained C3."""
    if not text:
        return None
    if actual_msg is None:
        raise ValueError("Wait for measured Wuji state before proposing a yaw subgoal")
    parsed = parse_joint_proposal(text, hand_model, actual_msg, reposition=False)
    state = np.asarray(actual_msg.state, dtype=float)
    if state.shape != (53,) or not np.isfinite(state).all():
        raise ValueError("Reduced LLM control requires a finite measured 53-entry state")
    current = state[20:24]
    if np.linalg.norm(current) < 1e-6:
        raise ValueError("Measured cube quaternion is invalid")
    cosine = abs(np.dot(current/np.linalg.norm(current), parsed["objects_quat"][0]))
    if 2*np.arccos(np.clip(cosine, 0, 1)) > np.deg2rad(max_yaw_degrees)+1e-4:
        raise ValueError(f"Yaw subgoal must be within {max_yaw_degrees:g} degrees of the measured pose")
    if np.any(state[:20] < hand_model.lower-.001) or np.any(state[:20] > hand_model.upper+.001):
        raise ValueError("Measured hand is outside its hardware joint ranges")
    return parsed


def validate_supported_subgoal(parsed, state):
    """The cube stays supported as measured (half on the palm, half on the
    fingers' first links): zero roll and pitch, center within 5 mm of the
    measured height. The center may move any distance in x and y."""
    if len(parsed["objects_pos"]) != 1 or len(parsed["objects_quat"]) != 1:
        raise ValueError("Wuji requires exactly one cube subgoal")
    q = np.asarray(parsed["objects_quat"][0], dtype=float)
    xyz = np.asarray(parsed["objects_pos"][0], dtype=float)
    if q.shape != (4,) or xyz.shape != (3,) or not np.isfinite(np.r_[q, xyz]).all():
        raise ValueError("Cube subgoal must contain a finite WXYZ quaternion and XYZ center")
    if abs(np.linalg.norm(q)-1) > .02:
        raise ValueError("Cube subgoal quaternion must be normalized")
    q = q / np.linalg.norm(q)
    if np.linalg.norm(q[1:3]) > .01:
        raise ValueError("A stable yaw stage must have zero cube roll and pitch")
    current = np.asarray(state[24:27], dtype=float)
    if abs(xyz[2]-current[2]) > .005:
        raise ValueError(f"Cube subgoal center height must be within 0.005 m of the measured {current[2]:.4f} m")
    parsed["objects_quat"][0] = q.tolist()


def quaternion_matrix(q):
    w, x, y, z = np.asarray(q, dtype=float) / np.linalg.norm(q)
    return np.array([[1-2*(y*y+z*z), 2*(x*y-w*z), 2*(x*z+w*y)],
                     [2*(x*y+w*z), 1-2*(x*x+z*z), 2*(y*z-w*x)],
                     [2*(x*z-w*y), 2*(y*z+w*x), 1-2*(x*x+y*y)]])


def resting_tilt(kind, rotation):
    """How far (rad) the object is tilted from its nearest stable resting
    attitude: cube, a face down (a body axis vertical); jack, three capsule
    ends down (world z along a body (+-1, +-1, +-1)/sqrt(3)); rod, a long side
    down (world z along its body y or z axis: long axis horizontal, flat)."""
    up = np.asarray(rotation)[2, :]  # world z in body coordinates
    if kind == "cube":
        return np.arccos(np.clip(np.max(np.abs(up)), -1, 1))
    if kind == "jack":
        return np.arccos(np.clip(np.sum(np.abs(up))/np.sqrt(3), -1, 1))
    if kind == "rod":
        return np.arccos(np.clip(max(abs(up[1]), abs(up[2])), -1, 1))
    raise ValueError(f"Unknown object {kind}")


def validate_task_subgoal(parsed, state):
    """A task folder's stable milestone (task_params.yaml). In-hand tasks
    (in_hand): any attitude, the center within subgoal_max_step of the measured
    one and the object subgoal_table_clearance above the table. Otherwise the
    object resting
    as measured, on the same support. Its attitude within
    subgoal_tilt_tolerance_degrees of a stable resting attitude (resting_tilt),
    and its center height within subgoal_height_tolerance of the support level
    (the measured height less the measured support_depth) plus the
    subgoal's own support_depth. The center may move any distance in x and y."""
    params = task_params()
    kind = params["object"]
    if len(parsed["objects_pos"]) != 1 or len(parsed["objects_quat"]) != 1:
        raise ValueError(f"Wuji requires exactly one {kind} subgoal")
    q = np.asarray(parsed["objects_quat"][0], dtype=float)
    xyz = np.asarray(parsed["objects_pos"][0], dtype=float)
    if q.shape != (4,) or xyz.shape != (3,) or not np.isfinite(np.r_[q, xyz]).all():
        raise ValueError(f"The {kind} subgoal must contain a finite WXYZ quaternion and XYZ center")
    if abs(np.linalg.norm(q)-1) > .02:
        raise ValueError(f"The {kind} subgoal quaternion must be normalized")
    q = q / np.linalg.norm(q)
    current = np.asarray(state[24:27], dtype=float)
    if params.get("in_hand"):
        # In-hand (palm down, held): any attitude; a bounded step, clear of the table.
        step = np.linalg.norm(xyz - current)
        if step > params["subgoal_max_step"] + 1e-9:
            raise ValueError(f"The held {kind}'s subgoal center must be within {params['subgoal_max_step']:g} m "
                             f"of its measured center; it is {step:.4f} m away")
        lowest = xyz[2] - support_depth(kind, quaternion_matrix(q))
        if lowest < params["subgoal_table_clearance"] - 1e-9:
            raise ValueError(f"The held {kind}'s subgoal must stay at least {params['subgoal_table_clearance']:g} m "
                             f"above the table; its lowest point is at {lowest:.4f} m")
        parsed["objects_quat"][0] = q.tolist()
        return
    tolerance = np.deg2rad(params["subgoal_tilt_tolerance_degrees"])
    tilt = resting_tilt(kind, quaternion_matrix(q))
    if tilt > tolerance + 1e-6:
        raise ValueError(f"The {kind} subgoal is tilted {np.degrees(tilt):.1f} deg from a stable resting "
                         f"attitude; at most {params['subgoal_tilt_tolerance_degrees']:g} deg is allowed")
    measured = np.asarray(state[20:24], dtype=float)
    support = current[2] - support_depth(kind, quaternion_matrix(measured))
    height = support + support_depth(kind, quaternion_matrix(q))
    if abs(xyz[2]-height) > params["subgoal_height_tolerance"]:
        raise ValueError(f"The {kind} subgoal center height must be within {params['subgoal_height_tolerance']:g} m "
                         f"of its resting height {height:.4f} m at that attitude (support level {support:.4f} m)")
    parsed["objects_quat"][0] = q.tolist()


def validate_stable_subgoal(parsed, config):
    if len(parsed["objects_pos"]) != 1 or len(parsed["objects_quat"]) != 1:
        raise ValueError("Wuji requires exactly one cube subgoal")
    q = np.asarray(parsed["objects_quat"][0], dtype=float)
    xyz = np.asarray(parsed["objects_pos"][0], dtype=float)
    if q.shape != (4,) or xyz.shape != (3,) or not np.isfinite(np.r_[q, xyz]).all():
        raise ValueError("Cube subgoal must contain a finite WXYZ quaternion and XYZ center")
    if abs(np.linalg.norm(q)-1) > .02:
        raise ValueError("Cube subgoal quaternion must be normalized")
    q = q / np.linalg.norm(q)
    if np.linalg.norm(q[1:3]) > .01:
        raise ValueError("A stable yaw stage must have zero cube roll and pitch")
    support = np.asarray(config["palm_support_polygon"])
    edges = np.roll(support, -1, axis=0)-support
    offsets = xyz[:2]-support
    margins = (edges[:, 0]*offsets[:, 1]-edges[:, 1]*offsets[:, 0])/np.linalg.norm(edges, axis=1)
    if np.min(margins) < .005:
        raise ValueError("Cube center must lie inside the URDF palm support polygon with 5 mm margin")
    if abs(xyz[2]-(config["palm_top"]+CUBE_SIZE/2)) > .001:
        raise ValueError("Cube subgoal must rest on a full face on the palm when all fingers release")
    parsed["objects_quat"][0] = q.tolist()


def joint_state_message(values, utime=None):
    import time
    values = np.asarray(values, dtype=float)
    if values.ndim != 1 or not np.isfinite(values).all():
        raise ValueError("Joint messages require a finite vector")
    message = base.dairlib.lcmt_c3_state()
    message.utime = int(time.time()*1e6) if utime is None else utime
    message.num_states = values.size
    message.state = values.tolist()
    message.state_names = [f"joint_state_{i}" for i in range(values.size)]
    return message


def parse_joint_state(state, hand_model):
    from pydrake.multibody.tree import JacobianWrtVariable
    state = np.asarray(state, dtype=float)
    if state.shape != (53,) or not np.isfinite(state).all():
        raise ValueError("Wuji state must contain 20 joints, cube pose, and 26 velocities")
    q, v = state[:20], state[27:47]
    positions = hand_model.positions(q).reshape(-1)
    hand_model.set_state(q, v)
    velocity = []
    for frame in hand_model.frames:
        jacobian = hand_model.plant.CalcJacobianTranslationalVelocity(
            hand_model.pc, JacobianWrtVariable.kV, frame, np.zeros(3),
            hand_model.plant.world_frame(), hand_model.plant.world_frame())
        velocity.extend(jacobian[:, :20] @ v)
    cartesian = np.r_[positions, state[20:27], velocity, state[47:53]]
    parsed = base.parse_state_vector(cartesian, num_end_effectors=5)
    parsed["joint_positions"] = q.tolist()
    parsed["joint_velocities"] = v.tolist()
    parsed["joint_state_vector"] = state.tolist()
    return parsed


def self_penetration(model):
    """Deepest hand self-penetration (m) at the model's current posture (URDF
    link meshes; the legacy IK sphere patches are ignored)."""
    from pydrake.geometry import Sphere
    query = model.scene_graph.get_query_output_port().Eval(
        model.scene_graph.GetMyContextFromRoot(model.context))
    inspector = query.inspector()
    deepest = 0.
    for pair in query.ComputePointPairPenetration():
        if any(isinstance(inspector.GetShape(g), Sphere) for g in (pair.id_A, pair.id_B)):
            continue
        bodies = [model.plant.GetBodyFromFrameId(inspector.GetFrameId(g)) for g in (pair.id_A, pair.id_B)]
        if all(b.model_instance() == model.hand_index for b in bodies):
            deepest = max(deepest, pair.depth)
    return deepest


def validate_joint_path(model, start, goal, check_cube=False, knots=31, self_allowance=None):
    """Joint limits and hand self collision along the straight joint path.
    Overlaps already present at `start` (hand-set grasps can have touching
    fingertips) may deepen by at most 1 mm, as in the controller's planner;
    self_allowance (m) overrides that start depth."""
    if self_allowance is None:
        model.set_state(np.asarray(start, dtype=float))
        self_allowance = self_penetration(model)
    for fraction in np.linspace(0, 1, knots):
        q = (1-fraction)*np.asarray(start) + fraction*np.asarray(goal)
        if np.any(q < model.lower-1e-9) or np.any(q > model.upper+1e-9):
            raise ValueError("Joint path violates URDF joint limits")
        model.set_state(q)
        depth = self_penetration(model)
        if depth > self_allowance + .001:
            raise ValueError(f"Joint path has a hand self collision ({1e3*depth:.1f} mm deep)")
        if check_cube and any(pair.distance < -.0002 for pair, _ in model.non_tip_distances()):
            raise ValueError("Joint reposition path penetrates the cube")



def osc_tracking_details(model, actual):
    """Fixed joint OSC tracking gains and effective inertia at the nominal
    (initial) posture: never the measured one, which the LLM does not see."""
    osc = load_parameters("osc_params_file")
    q = model.config["initial_q"]
    model.set_state(np.asarray(q, dtype=float))
    mass = model.plant.CalcMassMatrix(model.pc)
    hand = [model.plant.get_joint(i) for i in model.plant.GetJointIndices(model.hand_index)
            if model.plant.get_joint(i).num_velocities() == 1]
    inertia = np.array([mass[j.velocity_start(), j.velocity_start()] for j in
                        sorted(hand, key=lambda j: j.position_start())])
    round3 = lambda values: [float(f"{v:.3g}") for v in values]
    return {
        "control_rate_hz": osc["controller_frequency"],
        "joint_acceleration_kp_per_s2": round3(osc["JointSpaceKp"]),
        "joint_acceleration_kd_per_s": round3(osc["JointSpaceKd"]),
        "joint_limit_horizon_s": osc["joint_limit_horizon"],
        "joint_velocity_cap_rad_per_s": round3(np.minimum(model.velocity_limits, osc["joint_velocity"])),
        "effective_joint_inertia_kg_m2_at_nominal_posture": round3(inertia),
    }


def table_scene(args):
    """--task (examples/wuji/<object>/<scene>/): read its parameters, and its
    prompts in place of the default examples/wuji/model_prompt_* ones; the
    hand world pose of a palm_down task, else None.
    Otherwise the table scene (--grasp=table...): its hand world pose, and the
    default prompts swapped for model_prompt_table_* (helpers/make_table_prompts.py).
    None for the palm-up scenes."""
    task = getattr(args, "task", "")
    use_task(task)
    if task:
        if args.hand != "right":
            raise ValueError("Task folders are right-hand only")
        for field in ("prompt_base_file", "prompt_update_file"):
            path = Path(getattr(args, field))
            if path.parent == ROOT and path.name.startswith("model_prompt_"):
                setattr(args, field, str(ROOT / task / path.name))
        # The shared controller reads <demo_dir>/parameters (channels, the
        # object model it describes, C3 options, fallback goal).
        if Path(args.demo_dir) == ROOT:
            args.demo_dir = str(ROOT / task)
        return table_world_pose(args.hand)
    pose = table_world_pose(args.hand, getattr(args, "grasp", ""))
    if pose is not None:
        for field in ("prompt_base_file", "prompt_update_file"):
            path = Path(getattr(args, field))
            if path.parent == ROOT and path.name.startswith("model_prompt_") and "table" not in path.name:
                setattr(args, field, str(ROOT / path.name.replace("model_prompt_", "model_prompt_table_", 1)))
    return pose


def grasp_fallback_goals(hand_model, grasp):
    """Final goal when the controller's final-target channel is silent: the
    start grasp's cube center (calibration/<hand>_<grasp>.json, as the
    controllers' --grasp), turned 180 degrees in yaw. A task folder uses its
    fixed target, or the configured translation from the start for a rod."""
    if current_task():
        task = task_params()
        if task["object"] == "rod":
            *orientation, x, y, z = load_parameters("sim_params_file")["q_init_objects"][0]
            return {"positions": [[x + task["rod_goal_dx"], y + task.get("rod_goal_dy", 0), z]],
                    "orientations": [orientation]}
        goal = load_parameters("goal_params_file")
        return {"positions": [list(goal["fixed_target_positions"][0])],
                "orientations": [list(goal["fixed_target_orientations"][0])]}
    center = hand_model.config["cube_position"]
    if grasp:
        name = (grasp.replace("table", f"{hand_model.hand}_table_grasp", 1) if grasp.startswith("table")
                else grasp.replace("shelf", f"{hand_model.hand}_shelf_grasp", 1))
        center = json.loads((ROOT/"calibration"/f"{name}.json").read_text())["cube_center"]
    return {"positions": [list(center)], "orientations": [[0, 0, 0, 1]]}


class WujiJointQueryMixin:
    def configure_joint_query(self):
        self.workspace_limits = self.robot_radius_limits = None
        # Geometric validation is performed in joint space by the Wuji parser.
        self.object_meshes = []
        self.env_meshes = []
        self.response_format = JOINT_SAMPLE_FORMAT
        self.hand_model_context = hand_sdf_context(self.hand_model)
        if getattr(self, "reduced_model", False):
            # A timestamp identifies one LLM stage. Heartbeats must not restart
            # its timeout or replay it after completion.
            self.broadcaster.refresh_timestamps = False

    def load_c3_limits(self, prompt_text=None):
        return None, None

    def trajectory_specification(self):
        if not hasattr(self, "trajectory_json_file"):
            return ("C3 mode: return only the three lines (joint sample and cube subgoal); no trajectory "
                    "JSON. C3 plans and replans the joint torques toward the subgoal.")
        return self.response_format

    def response_parser_for_request(self, actual_state):
        # Bind validation to the measured state this request's prompt used,
        # not to a later LCM message that arrives while the LLM answers.
        snapshot = copy.deepcopy(actual_state.get("joint_state_vector")) if actual_state else None

        def parse(text, num_objects=None, prompt_type=None):
            return self.parse_response(text, num_objects, prompt_type, request_state=snapshot)
        return parse

    def record_execution(self, parsed_llm):
        actual = getattr(self, "_prompt_actual_state", None) or {}
        state = actual.get("joint_state_vector")
        # Cube only: the LLM never sees finger configurations (measured or
        # proposed); it designs every posture from scratch.
        record = {
            "observed_before_request": None if state is None else {
                "cube_quaternion_wxyz": [round(v, 4) for v in state[20:24]],
                "cube_position_xyz": [round(v, 4) for v in state[24:27]]},
            "predicted_cube_quaternion_wxyz": parsed_llm["objects_quat"][0],
            "predicted_cube_position_xyz": parsed_llm["objects_pos"][0],
            "status": "published proposal; execution and success are not confirmed",
        }
        self._execution_history = (getattr(self, "_execution_history", []) + [record])[-3:]

    def build_system_context(self, include_obj=True):
        # Geometry as simplified collision meshes: the object's (in place of
        # its raw OBJ files) and, in the first message, the hand's.
        if not include_obj:
            return super().build_system_context(include_obj=False)
        return (object_files_context(self.object_contexts, getattr(self.hand_model, "object_kind", "cube"),
                                     getattr(self, "env_contexts", None))
                + "\n\n" + self.hand_model_context)

    def build_prompt(self, template_or_actual, actual_or_final=None, final_parsed=None):
        # The trifinger_LLM template placeholders, with the joint-space output.
        # As trifinger_LLM: expand the object-count sections (current/final
        # pose blocks, output lines), then make the sample line a joint sample.
        if isinstance(template_or_actual, str):
            template_or_actual = base.prepare_anything_prompt(template_or_actual, 1).replace(
                "sample location: [x, y]", JOINT_OUTPUT_LINES.split("\n")[0])
        # Use the shared pose expansion with the Wuji joint response contract.
        prompt = base.LLMQueryController.build_prompt(
            self, template_or_actual, actual_or_final, final_parsed)
        actual = actual_or_final if isinstance(template_or_actual, str) else template_or_actual
        actual = actual or {}
        self._prompt_actual_state = copy.deepcopy(actual)
        history = getattr(self, "_execution_history", [])
        prompt = prompt.replace("{execution history}", json.dumps(history) if history else
                                "No previous published proposals in this query process.")
        prompt = prompt.replace("{trajectory specification}", self.trajectory_specification())
        model = self.hand_model
        state = actual.get("joint_state_vector", [])
        details = {
            "hand": model.hand, "joint_names": model.joint_names,
            "units": "radians, radians/second; angles relative to SDF joint zero frames",
            "joint_lower": model.lower.tolist(), "joint_upper": model.upper.tolist(),
            "thumb_reach": thumb_reach_context(model),
            "joint_velocity_limits": np.minimum(model.velocity_limits,
                load_parameters("osc_params_file")["joint_velocity"]).tolist(),
            **(object_description(model.object_kind) if current_task() else {"cube_size_m": CUBE_SIZE}),
            # No measured joint positions/velocities and no previous sample:
            # the LLM designs every posture from scratch.
            "cube_angular_velocity_xyz": state[47:50] if len(state) == 53 else None,
            "cube_linear_velocity_xyz": state[50:53] if len(state) == 53 else None,
            "palm_top": model.config["palm_top"],
            "palm_support_polygon": model.config["palm_support_polygon"],
            "mount_rpy": model.config["mount_rpy"],
        }
        if model.world_pose is not None:  # The table scene: no palm support.
            from pydrake.all import RollPitchYaw
            del details["palm_top"], details["palm_support_polygon"]
            details.update(table_top_z=0.0,
                           hand_world_xyz=model.world_pose.translation().tolist(),
                           hand_world_rpy=RollPitchYaw(model.world_pose.rotation()).vector().tolist())
        if getattr(self, "reduced_model", False):
            details["max_subgoal_yaw_degrees"] = self.reduced_llm["max_subgoal_yaw_degrees"]
        prompt = prompt.replace("{wuji joint model and limits}", json.dumps(details, indent=2))
        if "{osc tracking parameters}" in prompt:
            prompt = prompt.replace("{osc tracking parameters}",
                                    json.dumps(osc_tracking_details(model, actual), indent=2))
        prompt += "\nRuntime output contract: " + self.trajectory_specification()
        return prompt

    def parse_controller_state(self, state):
        return parse_joint_state(state, self.hand_model)

    def create_clear_sample_message(self):
        return joint_state_message(np.zeros(20))

    def joint_messages(self, parsed, stamp=None):
        joints = np.asarray(parsed["joint_sample"])
        state = np.r_[joints, parsed["objects_quat"][0], parsed["objects_pos"][0],
                      np.zeros(26)]
        return joint_state_message(joints, stamp), joint_state_message(state, stamp)

    def publish_llm_messages(self, parsed_llm, sample_msg, subgoal_msg):
        sample, subgoal = self.joint_messages(parsed_llm, sample_msg.utime)
        self.previous_sample = parsed_llm["joint_sample"]
        self.record_execution(parsed_llm)
        self.broadcaster.start_broadcasting(sample, subgoal)


class WujiQueryController(WujiJointQueryMixin, base.LLMQueryController):
    reasoning_trace_filename = "test/results/query_LLM_reasoning_trace.txt"

    def __init__(self, args):
        self.reduced_model = getattr(args, "reduced_model", False)
        self.reduced_llm = load_parameters("reduced_llm_params_file") if self.reduced_model else None
        if self.reduced_model:
            for kind in ("base", "update"):
                field = f"prompt_{kind}_file"
                if getattr(args, field) == str(ROOT/f"model_prompt_{kind}.txt"):
                    setattr(args, field, str(ROOT/f"model_prompt_reduced_{kind}.txt"))
        self.hand_model = HandModel(args.hand, with_cube=True, world_pose=table_scene(args),
                                    glove_covers=args.glove_covers)
        super().__init__(args)
        self.configure_joint_query()
        self.fallback_goals = grasp_fallback_goals(self.hand_model, getattr(args, "grasp", ""))
        if self.reduced_model:
            angle=np.deg2rad(self.reduced_llm["goal_yaw_degrees"])*(1 if args.hand == "right" else -1)
            center=np.mean(self.hand_model.config["palm_support_polygon"],axis=0)
            self.fallback_goals={"positions": [[*center,self.hand_model.config["palm_top"]+CUBE_SIZE/2]],
                                 "orientations": [[np.cos(angle/2),0,0,np.sin(angle/2)]]}
        if self.num_end_effectors != 5:
            raise ValueError("Wuji requires all five fingertips")

    def parse_response(self, text, num_objects=None, prompt_type=None, *, request_state=None):
        if getattr(self, "reduced_model", False):
            return parse_reduced_subgoal(text, self.hand_model,
                getattr(self, "latest_actual_msg", None), self.reduced_llm["max_subgoal_yaw_degrees"])
        return parse_joint_proposal(
            text, self.hand_model, getattr(self, "latest_actual_msg", None),
            request_state=request_state)


def configure_parser(parser):
    parser.add_argument("--hand", choices=("left", "right"), default="right")
    parser.add_argument("--glove-covers", "--glove_covers", action="store_true",
                        help="Use the padded hand URDF, matching wuji_sim --glove_covers")
    parser.add_argument("--task", default="",
                        help="Object/scene task folder (examples/wuji/<object>/<scene>, e.g. jack/palm_up; "
                             "as the controllers' --task): its parameters, object, scene and prompts")
    parser.add_argument("--grasp", default="",
                        help="Start grasp, as the controllers' --grasp (e.g. shelf_user_yaw0): "
                             "the fallback final goal keeps its cube center")
    parser.add_argument("--reduced-model", "--reduced_model", action="store_true",
                        help="Choose joint posture samples and supported cube yaw subgoals for reduced C3")
    parser.set_defaults(demo_name="wuji", demo_dir=str(ROOT), num_end_effectors=5,
                        prompt_type="wuji", prompt_base_file=str(ROOT/"model_prompt_base.txt"),
                        prompt_update_file=str(ROOT/"model_prompt_update.txt"),
                        token_log_file=str(ROOT/"test/results/llm_tokens.csv"),
                        workspace_buffer=.001, min_sample_clearance=.0085)


if __name__ == "__main__":
    base.main(controller_cls=WujiQueryController, configure_parser=configure_parser)
