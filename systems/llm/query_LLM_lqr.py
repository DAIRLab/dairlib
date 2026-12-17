#!/usr/bin/env python3
"""Query an LLM for a sample, a subgoal and predicted states for the hybrid LQR.

The LLM returns, with the usual sample/subgoal lines, a JSON block of predicted
actor and object states over the stage: LQR_NUM_KNOTS knots LQR_KNOT_DT apart
(t = 0 to LQR_HORIZON seconds after the actor reaches the sample). The
controllers' --hybrid_lqr mode (LLMC3Controller::set_hybrid_lqr) interpolates
them at the LCS step, resolves the contact pairs and modes at every predicted
state with Drake signed-distance queries, and runs a time-varying hybrid LQR
(saltation matrices at mode transitions) toward the subgoal over the horizon.

They are published on LQR_REFERENCE_CHANNEL as an lcmt_saved_traj whose
trajectory "lcs_position_reference" holds the LCS positions (actor
coordinates, then each object's [qw, qx, qy, qz, x, y, z]) at the knot times.

Uses query_LLM's providers, retries, conversation history and LCM pipeline;
loads model_prompt_lqr_{base,update}.txt from the demo directory.
"""

import copy
import json
from pathlib import Path
import re
import threading
import time
import uuid

import numpy as np

import query_LLM as base

SAMPLING_C3_DIR = Path(base.DAIRLIB_DIR) / "examples" / "sampling_c3"

LQR_HORIZON = 5.0
LQR_KNOT_DT = 0.2
LQR_NUM_KNOTS = int(round(LQR_HORIZON / LQR_KNOT_DT)) + 1  # t = 0, ..., LQR_HORIZON
LQR_REFERENCE_CHANNEL = "LLM_LQR_REFERENCE"
LQR_REFERENCE_NAME = "lcs_position_reference"


def lqr_controller_description():
    """How the predicted states are used (appended to every prompt)."""
    return f"""HOW THE HYBRID LQR USES YOUR PREDICTED STATES
After the actor reaches your sample, a hybrid LQR controller runs for {LQR_HORIZON:g} s, then the stage
ends and you are asked again. It interpolates your predicted states to its time step and, at every
interpolated state, uses the exact collision geometry to find which contact pairs touch (signed
distance at most 1 mm). From the contact forces your predicted motion requires (contacts can only
push), it decides which touching pairs carry load and whether each sticks or slides, and the inputs
your motion needs. With those contact modes fixed, it linearizes the contact dynamics about your
predicted states, maps state deviations across every predicted contact change (made or broken) with
saltation matrices, and computes a time-varying LQR whose cost pulls the object toward your subgoal
while keeping the inputs near those your prediction needs. Feedback acts only through this linearization: the controller cannot discover a
contact, a contact change or a detour that your prediction does not contain, and it is accurate only
near your predicted states. Predict a physically consistent motion: the actor touches the object
before the object moves, the object moves only while something pushes, lifts or supports it, it
stays supported throughout, and the final predicted state is at the subgoal (or the furthest point
the stage can reach toward it)."""


def lqr_reference_format(actor_key, actor_description, num_objects=1):
    return f"""Return predicted_states.json as one JSON code block, followed by the requested
sample/subgoal lines:
{{"knot_dt": {LQR_KNOT_DT:g}, "knots": [{{"t": 0.0, "{actor_key}": ..., "objects": [{{"orientation": [w, x, y, z], "position": [x, y, z]}}]}}, ...]}}
with exactly {LQR_NUM_KNOTS} knots, t[k] = k * {LQR_KNOT_DT:g} for k = 0, ..., {LQR_NUM_KNOTS - 1}
(t = 0 to {LQR_HORIZON:g} s after the actor reaches the sample). "{actor_key}" is {actor_description}.
"objects" lists exactly {num_objects} object pose(s) in the configured object order: model-origin
world positions in meters and unit quaternions [w, x, y, z]. Knot 0's actor state must equal your
sample, and knot 0's object poses must be the currently observed poses. The controller interpolates
linearly between knots (quaternions by slerp); repeat a state on consecutive knots to wait.

{lqr_controller_description()}"""


def extract_reference_json(text):
    """The predicted-states JSON object, and the text with it removed."""
    cleaned = re.sub(r"<think>.*?</think>", "", text, flags=re.DOTALL)
    decoder = json.JSONDecoder()
    for match in re.finditer(r"\{", cleaned):
        try:
            value, end = decoder.raw_decode(cleaned[match.start():])
        except json.JSONDecodeError:
            continue
        if isinstance(value, dict) and "knots" in value:
            rest = cleaned[:match.start()] + cleaned[match.start() + end:]
            rest = re.sub(r"```(?:json)?\s*```", "", rest)
            return value, rest
        if isinstance(value, dict) and (
                "failure" in value or "error" in value or
                value.get("status") in ("failure", "failed", "error")):
            raise ValueError("LLM reported no usable stage: " + json.dumps(value))
    raise ValueError(f"Return predicted_states.json with knot_dt {LQR_KNOT_DT:g} and "
                     f"exactly {LQR_NUM_KNOTS} knots")


def _finite_vector(value, size, label):
    vector = np.asarray(value, dtype=float).reshape(-1)
    if vector.size != size or not np.all(np.isfinite(vector)):
        raise ValueError(f"{label} must contain exactly {size} finite numbers")
    return vector


def validate_reference(data, actor_key, actor_dim, num_objects):
    """Knot times (K,) and LCS positions (K, actor_dim + 7 * num_objects)."""
    if not isinstance(data, dict) or not np.isclose(float(data.get("knot_dt", -1)), LQR_KNOT_DT):
        raise ValueError(f"knot_dt must be {LQR_KNOT_DT:g}")
    knots = data.get("knots")
    if not isinstance(knots, list) or len(knots) != LQR_NUM_KNOTS:
        raise ValueError(f"Return exactly {LQR_NUM_KNOTS} knots")
    times, rows = [], []
    for k, knot in enumerate(knots):
        if not isinstance(knot, dict):
            raise ValueError(f"Knot {k} must be an object")
        t = float(knot.get("t", np.nan))
        if not np.isclose(t, k * LQR_KNOT_DT, atol=1e-6):
            raise ValueError(f"Knot {k} must have t = {k * LQR_KNOT_DT:g}")
        actor = _finite_vector(knot.get(actor_key), actor_dim, f"Knot {k} {actor_key}")
        objects = knot.get("objects")
        if not isinstance(objects, list) or len(objects) != num_objects:
            raise ValueError(f"Knot {k} must list exactly {num_objects} object pose(s)")
        row = [actor]
        for i, pose in enumerate(objects):
            if not isinstance(pose, dict):
                raise ValueError(f"Knot {k} object {i} must be an object")
            quaternion = _finite_vector(pose.get("orientation"), 4, f"Knot {k} object {i} orientation")
            norm = np.linalg.norm(quaternion)
            if not 0.9 < norm < 1.1:
                raise ValueError(f"Knot {k} object {i} orientation must be a unit quaternion")
            row += [quaternion / norm, _finite_vector(pose.get("position"), 3,
                                                       f"Knot {k} object {i} position")]
        times.append(k * LQR_KNOT_DT)
        rows.append(np.concatenate(row))
    return np.asarray(times), np.vstack(rows)


def create_reference_message(times, positions, plan_id=None):
    """lcmt_saved_traj with the LCS positions (one column per knot)."""
    message = base.dairlib.lcmt_saved_traj()
    message.metadata.name = "LLM predicted states (hybrid LQR reference)"
    # Stable across retransmissions, unique for every newly generated plan.
    message.metadata.datetime = plan_id or str(uuid.uuid4())
    message.metadata.description = ("LCS positions [actor, object quaternion wxyz, position] at "
                                    "knot times in seconds from the stage start")
    message.num_trajectories = 1
    message.trajectory_names = [LQR_REFERENCE_NAME]
    block = base.dairlib.lcmt_trajectory_block()
    block.trajectory_name = LQR_REFERENCE_NAME
    block.num_points = len(times)
    block.num_datatypes = positions.shape[1]
    block.time_vec = [float(t) for t in times]
    block.datapoints = np.asarray(positions, dtype=float).T.tolist()
    block.datatypes = ["double"] * positions.shape[1]
    message.trajectories = [block]
    return message


def reference_json(times, positions, actor_dim, num_objects):
    """The validated reference, for the saved JSON file."""
    knots = []
    for t, row in zip(times, positions):
        objects = []
        for i in range(num_objects):
            pose = row[actor_dim + 7 * i: actor_dim + 7 * i + 7]
            objects.append({"orientation": pose[:4].tolist(), "position": pose[4:].tolist()})
        knots.append({"t": float(t), "actor": row[:actor_dim].tolist(), "objects": objects})
    return {"knot_dt": LQR_KNOT_DT, "knots": knots}


class LQRLCMBroadcaster(base.LCMBroadcaster):
    """Stream the sample, subgoal and predicted-state reference each tick."""

    def __init__(self, *args, reference_channel, **kwargs):
        super().__init__(*args, **kwargs)
        self.reference_channel = reference_channel
        self.reference_msg = None

    def start_broadcasting(self, sample_msg, subgoal_msg, reference_msg=None):
        self.stop()
        with self._lock:
            self.sample_msg = copy.deepcopy(sample_msg)
            self.subgoal_msg = copy.deepcopy(subgoal_msg)
            self.reference_msg = copy.deepcopy(reference_msg)
            self._stop_event.clear()
            self._is_broadcasting = True
            self._thread = threading.Thread(target=self._run, daemon=True)
            self._thread.start()

    def _run(self):
        period = 1.0 / self.rate_hz if self.rate_hz > 0 else 0.1
        while not self._stop_event.is_set():
            with self._lock:
                now = int(time.time() * 1e6)
                if getattr(self, "refresh_timestamps", True):
                    self.sample_msg.utime = now
                    self.subgoal_msg.utime = now
                # The reference first, so the controller has it when the
                # sample starts the reposition.
                if self.reference_msg is not None:
                    self.lc.publish(self.reference_channel, self.reference_msg.encode())
                self.lc.publish(self.sample_channel, self.sample_msg.encode())
                self.lc.publish(self.subgoal_channel, self.subgoal_msg.encode())
            self._stop_event.wait(period)


class LQRQueryMixin:
    """Predicted-state output for any LLMQueryController adapter.

    Subclasses set actor_key, actor_description(), actor_dim() and
    sample_vector(parsed); call configure_lqr(args) after the base __init__.
    """
    actor_key = "end_effector_positions"
    reasoning_trace_filename = "query_LLM_lqr_reasoning_trace.txt"

    def actor_dim(self):
        return 3 * getattr(self, "num_end_effectors", 1)

    def actor_description(self):
        n = getattr(self, "num_end_effectors", 1)
        if n == 1:
            return "the end-effector sphere-center position [x, y, z] (world, meters)"
        return (f"a list of {n} end-effector positions [[x, y, z], ...] in the sample order "
                "(world, meters)")

    def sample_vector(self, parsed):
        if "samples_xyz" in parsed:
            return np.asarray(parsed["samples_xyz"], dtype=float).reshape(-1)
        z = parsed.get("sample_z", getattr(self, "z_height", None))
        return np.asarray([*parsed["sample_xy"], z], dtype=float)

    def sample_tolerance(self):
        return 0.005

    def configure_lqr(self, args):
        self.reference_channel = getattr(args, "lqr_reference_channel", None) or LQR_REFERENCE_CHANNEL
        self.reference_json_file = Path(getattr(args, "reference_json_file", "predicted_states.json"))
        self.reference_json_file.parent.mkdir(parents=True, exist_ok=True)
        broadcaster = LQRLCMBroadcaster(
            self.lcm_url, self.sample_channel, self.subgoal_channel,
            rate_hz=getattr(args, "publish_rate", 10.0), reference_channel=self.reference_channel)
        if hasattr(self, "broadcaster"):
            broadcaster.refresh_timestamps = getattr(self.broadcaster, "refresh_timestamps", True)
            self.broadcaster.stop()
        self.broadcaster = broadcaster

    def lqr_format(self):
        return lqr_reference_format(self.actor_key, self.actor_description(),
                                    getattr(self, "num_objects", 1))

    def split_lqr_response(self, text):
        """(reference JSON, the remaining sample/subgoal text)."""
        return extract_reference_json(text)

    def attach_reference(self, parsed, data):
        if parsed is None:
            return None
        times, positions = validate_reference(data, self.actor_key, self.actor_dim(),
                                              getattr(self, "num_objects", 1))
        sample = self.sample_vector(parsed)
        if not np.allclose(positions[0, :self.actor_dim()], sample,
                           atol=self.sample_tolerance(), rtol=0):
            raise ValueError("Knot 0's actor state must equal the sample")
        parsed["lqr_reference"] = (times, positions)
        return parsed

    def publish_llm_messages(self, parsed_llm, sample_msg, subgoal_msg):
        self.publish_reference(parsed_llm, sample_msg, subgoal_msg)

    def publish_reference(self, parsed_llm, sample_msg, subgoal_msg):
        times, positions = parsed_llm["lqr_reference"]
        message = create_reference_message(times, positions)
        self.reference_json_file.write_text(json.dumps(
            reference_json(times, positions, self.actor_dim(), getattr(self, "num_objects", 1)),
            indent=2, allow_nan=False) + "\n")
        print(f"[LQR] Saved predicted states to {self.reference_json_file}")
        self.broadcaster.start_broadcasting(sample_msg, subgoal_msg, message)


class LLMLQRQueryController(LQRQueryMixin, base.LLMQueryController):
    """sampling_c3 demos (e.g. block_ramp) with a Franka end effector."""

    def __init__(self, args):
        demo_dir = Path(getattr(args, "demo_dir", None) or SAMPLING_C3_DIR / args.demo_name)
        for kind in ("base", "update"):
            field = f"prompt_{kind}_file"
            if not getattr(args, field, None):
                path = demo_dir / f"model_prompt_lqr_{kind}.txt"
                if not path.is_file():
                    raise FileNotFoundError(f"Hybrid LQR {kind} prompt not found: {path}")
                setattr(args, field, str(path))
        super().__init__(args)
        self.configure_lqr(args)

    def build_prompt(self, template_or_actual, actual_or_final=None, final_parsed=None):
        prompt = super().build_prompt(template_or_actual, actual_or_final, final_parsed)
        return prompt + "\n\n" + self.lqr_format()

    def parse_response(self, text, num_objects=None, prompt_type=None):
        data, rest = self.split_lqr_response(text)
        parsed = super().parse_response(rest, num_objects=num_objects, prompt_type=prompt_type)
        return self.attach_reference(parsed, data)

    def publish_llm_messages(self, parsed_llm, sample_msg, subgoal_msg):
        self.previous_sample = list(sample_msg.state)
        self.publish_reference(parsed_llm, sample_msg, subgoal_msg)


def configure_parser(parser):
    parser.description = "Query an LLM for hybrid LQR samples, subgoals and predicted states."
    parser.add_argument("--lqr-reference-channel", "--lqr_reference_channel", default=None,
                        help=f"LCM channel of the predicted states (default {LQR_REFERENCE_CHANNEL}; "
                             "the controllers' --lqr_reference_channel)")
    parser.add_argument("--reference-json-file", default="predicted_states.json",
                        help="Write the validated predicted states to this JSON file")


if __name__ == "__main__":
    base.main(controller_cls=LLMLQRQueryController, configure_parser=configure_parser)
