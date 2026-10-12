#!/usr/bin/env python3
"""Query an LLM for sample/subgoals and first-order-held end-effector states.

Uses query_LLM's providers, retries, conversation history, response chaining,
token accounting, and context resets. The PD prompt templates are initially
empty; fill model_prompt_pd_base.txt and model_prompt_pd_update.txt with the
task instructions. Trajectory times are seconds relative to playback start.
"""

import copy
import json
import numbers
from pathlib import Path
import re
import threading
import time
import uuid

import numpy as np

import query_LLM as base


TRAJECTORY_FORMAT = """Also return a JSON object with an "end_effector_states" array:
{"end_effector_states": [
  {"time": 0.0, "position": [x, y, z], "velocity": [vx, vy, vz]},
  {"time": 1.0, "position": [x, y, z], "velocity": [vx, vy, vz]}
]}
Use at least two states. Each position and velocity must contain exactly three
finite numbers in world coordinates (meters and meters/second). Times must be
finite, nonnegative seconds and strictly increasing; the first time is zero.
Include the usual sample location and each object's goal orientation [w,x,y,z]
and goal position [x,y,z], either in the same JSON object or preceding text.
The first position must be the end-effector sample location.
"""


def extract_trajectory_json(text):
    """Extract a JSON object, including fenced JSON next to text sample/subgoals."""
    cleaned = re.sub(r"<think>.*?</think>", "", text, flags=re.DOTALL)
    decoder = json.JSONDecoder()
    for match in re.finditer(r"\{", cleaned):
        try:
            value, _ = decoder.raw_decode(cleaned[match.start():])
        except json.JSONDecodeError:
            continue
        if isinstance(value, dict) and (
            "end_effector_states" in value or
            "end_effector_position" in value
        ):
            return value
    raise ValueError("Return a JSON object containing end_effector_states")


def validate_end_effector_states(data):
    """Return times (N,), positions (N,3), velocities (N,3), and canonical JSON.

    Accepts timestamped state dictionaries or column arrays named times,
    end_effector_position, and end_effector_velocity.
    """
    try:
        if "end_effector_states" in data:
            states = data["end_effector_states"]
            times = [state["time"] for state in states]
            positions = [state["position"] for state in states]
            velocities = [state["velocity"] for state in states]
        else:
            times = data["times"]
            positions = data["end_effector_position"]
            velocities = data["end_effector_velocity"]
        if not all(isinstance(values, list) and all(
            isinstance(row, list) and len(row) == 3 for row in values
        ) for values in (positions, velocities)):
            raise ValueError("Each trajectory state requires exactly 3 position and 3 velocity values")
        def numeric_values(value):
            if isinstance(value, list):
                return all(numeric_values(item) for item in value)
            return isinstance(value, numbers.Real) and not isinstance(value, bool)

        if not all(numeric_values(value) for value in (times, positions, velocities)):
            raise ValueError("Trajectory values must be numbers, without booleans or null")
        # Reject numeric strings, booleans, null, ragged data, and extra axes.
        arrays = [np.asarray(value) for value in (times, positions, velocities)]
        if any(array.dtype.kind not in "iuf" for array in arrays):
            raise ValueError("Trajectory values must be numbers")
        times, positions, velocities = [array.astype(float) for array in arrays]
    except (KeyError, TypeError, ValueError) as error:
        raise ValueError(f"Invalid end-effector trajectory JSON: {error}") from error
    if times.ndim != 1 or times.size < 2:
        raise ValueError("Trajectory requires at least two timestamped states")
    if positions.shape != (times.size, 3) or velocities.shape != (times.size, 3):
        raise ValueError("Each trajectory state requires exactly 3 position and 3 velocity values")
    if not all(np.isfinite(array).all() for array in (times, positions, velocities)):
        raise ValueError("Trajectory times, positions, and velocities must be finite")
    if times[0] != 0 or np.any(np.diff(times) <= 0):
        raise ValueError("Trajectory times must start at zero and strictly increase")
    canonical = {"end_effector_states": [
        {"time": float(t), "position": p.tolist(), "velocity": v.tolist()}
        for t, p, v in zip(times, positions, velocities)
    ]}
    return times, positions, velocities, canonical


def create_trajectory_message(data, plan_id=None):
    """Construct both FOHs and serialize their knots into lcmt_saved_traj."""
    from pydrake.trajectories import PiecewisePolynomial

    times, positions, velocities, _ = validate_end_effector_states(data)
    message = base.dairlib.lcmt_saved_traj()
    message.metadata.name = "LLM end-effector trajectory"
    # Stable across retransmissions, unique for every newly generated plan.
    message.metadata.datetime = plan_id or str(uuid.uuid4())
    message.metadata.description = "First-order hold; relative times in seconds"
    message.num_trajectories = 2
    message.trajectory_names = ["end_effector_position", "end_effector_velocity"]
    message.trajectories = []
    for name, samples in zip(message.trajectory_names, (positions, velocities)):
        trajectory = PiecewisePolynomial.FirstOrderHold(times, samples.T)
        block = base.dairlib.lcmt_trajectory_block()
        block.trajectory_name = name
        block.num_points = times.size
        block.num_datatypes = 3
        block.time_vec = times.tolist()
        block.datapoints = np.column_stack([
            trajectory.value(float(t)).reshape(3) for t in times
        ]).tolist()
        block.datatypes = ["double"] * 3
        message.trajectories.append(block)
    return message


class PDLCMBroadcaster(base.LCMBroadcaster):
    """Stream sample/subgoal first, then a stable trajectory message each tick."""

    def __init__(self, *args, trajectory_channel, **kwargs):
        super().__init__(*args, **kwargs)
        self.trajectory_channel = trajectory_channel
        self.trajectory_msg = None

    def start_broadcasting(self, sample_msg, subgoal_msg, trajectory_msg):
        self.stop()
        with self._lock:
            self.sample_msg = copy.deepcopy(sample_msg)
            self.subgoal_msg = copy.deepcopy(subgoal_msg)
            self.trajectory_msg = copy.deepcopy(trajectory_msg)
            self._stop_event.clear()
            self._is_broadcasting = True
            self._thread = threading.Thread(target=self._run, daemon=True)
            self._thread.start()

    def _run(self):
        period = 1.0 / self.rate_hz if self.rate_hz > 0 else 0.1
        while not self._stop_event.is_set():
            with self._lock:
                now = int(time.time() * 1e6)
                self.sample_msg.utime = now
                self.subgoal_msg.utime = now
                self.lc.publish(self.sample_channel, self.sample_msg.encode())
                self.lc.publish(self.subgoal_channel, self.subgoal_msg.encode())
                self.lc.publish(self.trajectory_channel, self.trajectory_msg.encode())
            self._stop_event.wait(period)


class LLMPDQueryController(base.LLMQueryController):
    response_format = TRAJECTORY_FORMAT

    def __init__(self, args):
        script_dir = Path(__file__).resolve().parent
        if not args.prompt_base_file:
            args.prompt_base_file = str(script_dir / "model_prompt_pd_base.txt")
        if not args.prompt_update_file:
            args.prompt_update_file = str(script_dir / "model_prompt_pd_update.txt")
        super().__init__(args)
        channels_file = "lcm_channels_hardware.yaml" if args.hardware else "lcm_channels_simulation.yaml"
        channels_path = script_dir / args.demo_name / "parameters" / channels_file
        channels = base.yaml.safe_load(channels_path.read_text()) if channels_path.exists() else {}
        self.trajectory_channel = args.trajectory_channel or channels.get("LLM_ee_trajectory", "LLM_ee_trajectory")
        self.trajectory_json_file = Path(args.trajectory_json_file)
        self.broadcaster = PDLCMBroadcaster(
            self.lcm_url, self.sample_channel, self.subgoal_channel,
            rate_hz=args.publish_rate, trajectory_channel=self.trajectory_channel,
        )

    def build_prompt(self, *args, **kwargs):
        return super().build_prompt(*args, **kwargs) + "\n\n" + TRAJECTORY_FORMAT

    def parse_response(self, text, num_objects=2, prompt_type=None):
        data = extract_trajectory_json(text)
        # Keep trajectory arrays out of the legacy single-object goal parser.
        goals = {key: value for key, value in data.items() if key not in (
            "end_effector_states", "times", "end_effector_position", "end_effector_velocity"
        )}
        goal_text = json.dumps(goals) if any("sample" in key.lower() for key in goals) else text
        parsed = super().parse_response(goal_text, num_objects=num_objects, prompt_type=prompt_type)
        if parsed is None:
            return None
        _, positions, _, canonical = validate_end_effector_states(data)
        sample_z = parsed.get("sample_z")
        if sample_z is None and self.z_height is None:
            raise ValueError("A 3D sample location is required for this demo")
        sample = np.array([*parsed["sample_xy"], self.z_height if sample_z is None else sample_z])
        if sample.shape != (3,) or not np.allclose(positions[0], sample, atol=0.005, rtol=0):
            raise ValueError("The first trajectory position must match the sample within 5 mm")
        parsed["end_effector_trajectory"] = canonical
        return parsed

    def publish_llm_messages(self, parsed_llm, sample_msg, subgoal_msg):
        data = parsed_llm["end_effector_trajectory"]
        message = create_trajectory_message(data)
        self.trajectory_json_file.write_text(json.dumps(data, indent=2, allow_nan=False) + "\n")
        print(f"[PD] Saved end-effector states to {self.trajectory_json_file}")
        self.broadcaster.start_broadcasting(sample_msg, subgoal_msg, message)


def configure_parser(parser):
    parser.description = "Query an LLM for LLM_pd_controller samples, subgoals, and trajectories."
    parser.add_argument("--trajectory-channel", default=None,
                        help="Override LLM_ee_trajectory LCM channel")
    parser.add_argument("--trajectory-json-file", default="llm_ee_trajectory.json",
                        help="Write validated end-effector states to this JSON file")


if __name__ == "__main__":
    base.main(controller_cls=LLMPDQueryController, configure_parser=configure_parser)
