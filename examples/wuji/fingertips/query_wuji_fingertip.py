#!/usr/bin/env python3
"""Wuji fingertip-space LLM samples and cube subgoals.

For wuji_fingertip_c3_controller --llm: at the start, and when a stage ends,
the hand freezes and holds still while the LLM plans; given its five fingertip
positions (the sample) and cube subgoal, the controller opens the fingers and
curls them to the sample, then passes both to
LLMC3Controller, which runs C3; the fingertip OSC tracks what it publishes. Fingertip positions are the controller's own
fingertip-sphere centers: the query reads them from its state ([15 tip
positions, cube pose, 15 tip velocities, cube velocity]) and its tip limits
from the file it writes at startup (--llm_limits_file).
"""
from pathlib import Path
import json
import re
import sys
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[3] / "systems" / "llm"))
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))  # examples/wuji: model, query_wuji
import query_LLM as base
from model import ROOT, CUBE_SIZE, HandModel
from parameters import load_parameters, read_yaml
from hand_context import hand_sdf_context, object_files_context
from query_wuji import configure_parser as configure_wuji_parser

FINGERS = ("thumb", "index", "middle", "ring", "pinky")
FINGERTIP_SAMPLE_FORMAT = (
    'Return one JSON object with "fingertip sample": five [x, y, z] fingertip-sphere '
    'center positions in world meters (thumb, index, middle, ring, pinky), '
    '"object 0 goal orientation": [w,x,y,z], and "object 0 goal position": [x,y,z].')
# The controllers count a fingertip as arrived within this distance (m).
ARRIVAL_TOLERANCE = .005


def fingertip_array(values, label="Fingertip sample"):
    """Five finite [x, y, z] blocks (or fifteen values) as a (5, 3) array."""
    try:
        array = np.asarray(values, dtype=float)
    except (TypeError, ValueError):
        array = None
    if array is None or array.shape not in ((5, 3), (15,)) or not np.isfinite(array).all():
        raise ValueError(f"{label} requires five finite [x, y, z] fingertip positions")
    return array.reshape(5, 3)


def decode_fingertip_response(text):
    cleaned = re.sub(r"<think>.*?</think>", "", text, flags=re.S)
    decoder = json.JSONDecoder()
    for match in re.finditer(r"\{", cleaned):
        try:
            data, _ = decoder.raw_decode(cleaned[match.start():])
        except json.JSONDecodeError:
            continue
        if isinstance(data, dict) and "fingertip sample" in data:
            return data
    raise ValueError(FINGERTIP_SAMPLE_FORMAT)


def load_limits(path):
    """The fingertip controller's tip limits, keyed by FINGERS."""
    path = Path(path)
    if not path.is_file():
        raise ValueError(f"Fingertip limits {path} not found: start wuji_fingertip_c3_controller --llm first")
    data = json.loads(path.read_text())
    if len(data["finger_order"]) != 5:
        raise ValueError(f"{path} must describe five fingers")
    boxes = data["tip_boxes"]
    bands = data["tip_z_band"]
    return {
        "radius": float(data["fingertip_sphere_radius"]),
        "separation": float(data["min_fingertip_separation"]),
        "velocity": [float(v) for v in data["tip_velocity_limit"]],
        "force": data["tip_force_limit"],
        "boxes": np.array([[boxes[name][axis] for axis in "xyz"] for name in data["finger_order"]]),
        "bands": None if bands is None else np.array([bands[name] for name in data["finger_order"]]),
        # Written once the controller sees the hand: its initial fingertips.
        "nominal": data.get("c3_nominal_fingertips"),
    }


def cube_distance(points, cube):
    """Distance from each point to the cube box (0 inside)."""
    rotation = base.quat_to_rot_matrix(cube["quaternion_wxyz"])
    local = (np.asarray(points) - cube["position_xyz"]) @ rotation
    return np.linalg.norm(local - np.clip(local, -CUBE_SIZE/2, CUBE_SIZE/2), axis=-1)


def validate_subgoal(parsed):
    """One cube subgoal: a finite, normalized WXYZ quaternion and XYZ center (any pose)."""
    if len(parsed["objects_pos"]) != 1 or len(parsed["objects_quat"]) != 1:
        raise ValueError("Wuji requires exactly one cube subgoal")
    q = np.asarray(parsed["objects_quat"][0], dtype=float)
    xyz = np.asarray(parsed["objects_pos"][0], dtype=float)
    if q.shape != (4,) or xyz.shape != (3,) or not np.isfinite(np.r_[q, xyz]).all():
        raise ValueError("Cube subgoal must contain a finite WXYZ quaternion and XYZ center")
    if abs(np.linalg.norm(q) - 1) > .02:
        raise ValueError("Cube subgoal quaternion must be normalized")
    parsed["objects_quat"][0] = (q / np.linalg.norm(q)).tolist()


def check_fingertips(tips, limits, cube, label, clearance=True):
    """C3's tip constraints (boxes, z bands about the cube center, separation),
    and with `clearance`, every fingertip sphere outside the cube."""
    tolerance = 1e-6
    for f, name in enumerate(FINGERS):
        for axis, (lower, upper) in zip("xyz", limits["boxes"][f]):
            value = tips[f, "xyz".index(axis)]
            if not lower - tolerance <= value <= upper + tolerance:
                raise ValueError(f"{label}: {name} {axis} = {value:.4f} is outside its tip box "
                                 f"[{lower:.4f}, {upper:.4f}]")
        if limits["bands"] is not None:
            lower, upper = limits["bands"][f]
            height = tips[f, 2] - cube["position_xyz"][2]
            if not lower - tolerance <= height <= upper + tolerance:
                raise ValueError(f"{label}: {name} z - cube center z = {height:.4f} is outside its "
                                 f"tip_z_band [{lower:.4f}, {upper:.4f}]")
    for i in range(5):
        for j in range(i + 1, 5):
            distance = np.linalg.norm(tips[i] - tips[j])
            if distance < limits["separation"] - tolerance:
                raise ValueError(f"{label}: {FINGERS[i]} and {FINGERS[j]} are {distance:.4f} m apart, "
                                 f"under min_fingertip_separation {limits['separation']:.4f} m")
    if clearance:
        gaps = cube_distance(tips, cube) - limits["radius"]
        for name, gap in zip(FINGERS, gaps):
            if gap < -5e-4:
                raise ValueError(f"{label}: the {name} fingertip sphere penetrates the cube by "
                                 f"{-gap*1e3:.1f} mm; place its center at least one sphere radius "
                                 f"({limits['radius']:.4f} m) outside the cube")


def by_finger(values):
    return None if values is None else dict(zip(FINGERS, np.round(np.asarray(values, float).reshape(5, 3), 5).tolist()))


class WujiFingertipQueryMixin:
    # What the controller does once the fingertips reach the sample.
    start_event = ("C3 starts once every fingertip is within 0.005 m of its sample, or once the "
                   "fingertips stop getting closer to it for 1 s (e.g. one blocked by the cube)")

    def configure_fingertip_query(self):
        # The fingertip checks below replace the base Cartesian workspace and
        # mesh-clearance checks.
        self.workspace_limits = self.robot_radius_limits = None
        self.object_meshes = []
        self.env_meshes = []
        self.limits_file = Path(self.args.limits_file)
        self.reposition = read_yaml(self.args.reposition_params_file)
        self.hand_model_context = hand_sdf_context(self.hand_model)
        # The shared initializer expands {object current poses} and
        # {object final poses} only for the "anything" demo.
        self.prompt_base_template = base.prepare_anything_prompt(self.prompt_base_template, self.num_objects)
        self.prompt_update_template = base.prepare_anything_prompt(self.prompt_update_template, self.num_objects)
        self.fallback_goals = {"positions": [self.hand_model.config["cube_position"]],
                               "orientations": [[0, 0, 0, 1]]}
        if self.num_end_effectors != 5:
            raise ValueError("Wuji requires all five fingertips")

    def load_c3_limits(self, prompt_text=None):
        return None, None

    def build_system_context(self, include_obj=True):
        # Geometry as simplified collision meshes: the object's (in place of
        # its raw OBJ files) and, in the first message, the hand's.
        if not include_obj:
            return super().build_system_context(include_obj=False)
        return (object_files_context(self.object_contexts, getattr(self.hand_model, "object_kind", "cube"),
                                     getattr(self, "env_contexts", None))
                + "\n\n" + self.hand_model_context)

    def measured_cube(self):
        message = getattr(self, "latest_actual_msg", None)
        if message is None:
            raise ValueError("Wait for the fingertip controller's measured state")
        objects = self.parse_controller_state(message.state).get("objects")
        if not objects:
            raise ValueError("The controller state must be [15 fingertip positions, cube pose, velocities]")
        return {key: np.asarray(value, float) for key, value in objects[0].items()
                if key in ("quaternion_wxyz", "position_xyz")}

    def repositioning(self):
        params = self.reposition
        straight = params["traj_type"] == 0 and params["use_straight_line_traj_under_spline"] >= .1
        return {
            "path": ("the hand freezes and holds still while you plan (the measured fingertips are this "
                     "held posture); once you answer, the fingers open (extended nearly flat, away from "
                     "the cube, with the last finger joints slightly curled), then all twenty joints "
                     "move linearly in joint space from the open hand "
                     "to the posture placing each fingertip at your sample (per-finger inverse "
                     "kinematics within the joint limits, from a curled grasp)"),
            "remaining_error": ("a fingertip still more than 0.005 m from its sample then moves "
                                + ("in a straight line" if straight else
                                   f"along sampling_c3 Reposition() type {params['traj_type']}")
                                + f" at {params['speed']} m/s"),
            "then": self.start_event,
        }

    def build_prompt(self, template_or_actual, actual_or_final=None, final_parsed=None):
        prompt = base.LLMQueryController.build_prompt(
            self, template_or_actual, actual_or_final, final_parsed)
        actual = actual_or_final if isinstance(template_or_actual, str) else template_or_actual
        actual = actual or {}
        model = self.hand_model
        hand = {
            "hand": model.hand, "joint_names": model.joint_names,
            "units": "radians; angles relative to the SDF joint zero frames",
            "joint_lower": model.lower.tolist(), "joint_upper": model.upper.tolist(),
            "palm_top": model.config["palm_top"],
            "palm_support_polygon": model.config["palm_support_polygon"],
            "mount_rpy": model.config["mount_rpy"],
        }
        limits = load_limits(self.limits_file)
        raw = actual.get("raw_vector", [])
        fingertips = {
            "finger_order": list(FINGERS),
            "units": "meters, meters/second, newtons; WORLD frame",
            "fingertip_sphere_radius": limits["radius"],
            "tip_boxes": {name: dict(zip("xyz", box.tolist())) for name, box in zip(FINGERS, limits["boxes"])},
            "tip_z_band": (None if limits["bands"] is None else
                           dict(zip(FINGERS, limits["bands"].tolist()))),
            "tip_z_band_reference": "fingertip center z minus the cube center z",
            "min_fingertip_separation": limits["separation"],
            "tip_velocity_limit_per_axis": limits["velocity"],
            "tip_force_limit_per_axis": limits["force"],
            "c3_nominal_fingertip_positions": limits["nominal"],
            "repositioning_to_sample": self.repositioning(),
            "measured_fingertip_positions": by_finger(actual.get("ee_positions")),
            "measured_fingertip_velocities": by_finger(actual.get("ee_velocities")),
            "cube_angular_velocity_xyz": raw[37:40] if len(raw) == 43 else None,
            "cube_linear_velocity_xyz": raw[40:43] if len(raw) == 43 else None,
            "previous_fingertip_sample": by_finger(getattr(self, "previous_sample", None)),
        }
        prompt = prompt.replace("{wuji hand limits and palm}", json.dumps(hand, indent=2))
        return prompt.replace("{wuji fingertip model and limits}", json.dumps(fingertips, indent=2))

    def parse_fingertip_proposal(self, text):
        """The validated proposal for the shared pipeline, and its JSON."""
        data = decode_fingertip_response(text)
        try:
            parsed = {"objects_quat": [data["object 0 goal orientation"]],
                      "objects_pos": [data["object 0 goal position"]]}
        except KeyError as error:
            raise ValueError(self.response_format) from error
        validate_subgoal(parsed)
        tips = fingertip_array(data["fingertip sample"])
        check_fingertips(tips, load_limits(self.limits_file), self.measured_cube(), "Fingertip sample")
        parsed.update(samples_xyz=tips.tolist(), sample_xy=tips[0, :2].tolist(),
                      sample_z=float(tips[0, 2]))
        return parsed, data


class WujiFingertipQueryController(WujiFingertipQueryMixin, base.LLMQueryController):
    reasoning_trace_filename = "test/results/query_LLM_fingertip_reasoning_trace.txt"

    def __init__(self, args):
        self.hand_model = HandModel(args.hand, with_cube=True)
        super().__init__(args)
        self.configure_fingertip_query()
        self.response_format = FINGERTIP_SAMPLE_FORMAT

    def parse_response(self, text, num_objects=None, prompt_type=None):
        if not text:
            return None
        return self.parse_fingertip_proposal(text)[0]

    def publish_llm_messages(self, parsed_llm, sample_msg, subgoal_msg):
        self.previous_sample = parsed_llm["samples_xyz"]
        self.broadcaster.start_broadcasting(sample_msg, subgoal_msg)


def configure_parser(parser):
    configure_wuji_parser(parser)
    parser.add_argument("--limits-file", default=str(ROOT/"test/results/fingertip_llm_limits.json"),
                        help="Tip limits written by wuji_fingertip_c3_controller --llm (--llm_limits_file)")
    parser.add_argument("--reposition-params-file",
                        default=str(ROOT/"parameters/fingertip_reposition_params.yaml"),
                        help="The controller's --llm_reposition_params_file, described to the LLM")
    here = Path(__file__).resolve().parent
    parser.set_defaults(prompt_base_file=str(here/"model_prompt_fingertip_base.txt"),
                        prompt_update_file=str(here/"model_prompt_fingertip_update.txt"))


if __name__ == "__main__":
    base.main(controller_cls=WujiFingertipQueryController, configure_parser=configure_parser)
