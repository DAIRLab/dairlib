#!/usr/bin/env python3
"""Query joint-angle samples, supported cube subgoals, and joint trajectories."""
import json
import numpy as np

from query_wuji import (ROOT, HandModel, JOINT_OUTPUT_LINES, WujiJointQueryMixin,
                       configure_parser as configure_wuji_parser,
                       decode_joint_response, grasp_fallback_goals, joint_vector,
                       parse_joint_proposal, self_penetration, validate_joint_path)
import query_LLM_pd as pd
from parameters import load_parameters

# The trifinger_LLM PD contract in joint space: the trajectory JSON in one
# code block, then the joint sample and cube goal lines.
JOINT_TRAJECTORY_FORMAT = (
    'Return one JSON code block with "dt": 0.05 and "trajectory": exactly 100 records '
    '{"t": ..., "position": [20 joint angles], "velocity": [20 joint velocities]}. '
    'Use radians and radians/second in joint_names order. t[k]=k*0.05; '
    'velocity[k]=(position[k+1]-position[k])/0.05, with twenty final zeros. '
    'The first position equals the joint sample. The last state at 4.95 seconds is held until 5.00 seconds. '
    'The joint-space PD controller uses piecewise linear playback, not a cubic spline. '
    'Then return exactly 3 lines:\n' + JOINT_OUTPUT_LINES
)
JOINT_SPLINE_FORMAT = (
    'Return one JSON code block with "knot_dt": 0.25 and "knots": exactly 20 records '
    '{"t": ..., "position": [20 joint angles]} in radians, in joint_names order, without velocities. '
    't[k]=k*0.25; the final knot at 4.75 seconds is held until 5.00 seconds. The first position '
    'equals the joint sample. The controller interpolates the knots with a MuJoCo MPC-style cubic '
    'spline (zero velocity at the first and last knot, interior velocity '
    '(position[k+1]-position[k-1])/0.5); the whole spline must respect the joint and velocity limits. '
    'Then return exactly 3 lines:\n' + JOINT_OUTPUT_LINES
)


def validate_joint_spline(data, sample, model):
    """Validate spline knots; check limits and collisions along the sampled spline."""
    knot_times, knots = pd.spline_knots(
        data, 20, flatten=lambda values: joint_vector(values, "Spline knot position").tolist(),
        label="Joint knot")
    if not np.allclose(knots[0], sample, rtol=0, atol=1e-5):
        raise ValueError("First joint knot must match the joint sample within 1e-5 rad")
    _, positions, velocities = pd.spline_samples(knot_times, knots, dt=.01)
    if np.any(positions < model.lower-1e-9) or np.any(positions > model.upper+1e-9):
        raise ValueError("Joint spline violates URDF joint limits")
    cap = np.minimum(model.velocity_limits, load_parameters("osc_params_file")["joint_velocity"])
    if np.any(np.abs(velocities) > cap+1e-8):
        raise ValueError("Joint spline exceeds a hardware/configured joint velocity limit")
    model.set_state(np.asarray(sample, dtype=float))
    allowance = self_penetration(model)
    for start, end in zip(positions[:-1], positions[1:]):
        knots_between = max(2, int(np.ceil(np.max(np.abs(end-start))/.02))+1)
        validate_joint_path(model, start, end, knots=knots_between, self_allowance=allowance)
    return {"times": knot_times.tolist(), "joint_position": knots.tolist(),
            "joint_velocity": pd.spline_slopes(knot_times, knots).tolist(), "spline": True}


def validate_joint_trajectory(data, sample, model):
    """Validate the submitted joint references without Cartesian IK."""
    try:
        if (isinstance(data["dt"], bool) or not isinstance(data["dt"], (int, float)) or
                not np.isclose(data["dt"], pd.TRAJECTORY_DT, rtol=0, atol=1e-12)):
            raise ValueError("Trajectory dt must be 0.05 seconds")
        records = data["trajectory"]
        if not isinstance(records, list) or len(records) != pd.TRAJECTORY_NUM_STATES:
            raise ValueError("Trajectory requires exactly 100 states for five seconds")
        if any(isinstance(r["t"], bool) or not isinstance(r["t"], (int, float)) for r in records):
            raise ValueError("Trajectory times must be numbers")
        times = np.asarray([r["t"] for r in records], dtype=float)
        positions = np.array([joint_vector(r["position"], "Trajectory position") for r in records])
        velocities = np.array([joint_vector(r["velocity"], "Trajectory velocity") for r in records])
    except (KeyError, TypeError) as error:
        raise ValueError(JOINT_TRAJECTORY_FORMAT) from error
    if not np.allclose(times, np.arange(100)*pd.TRAJECTORY_DT, rtol=0, atol=1e-8):
        raise ValueError("Trajectory t[k] must equal k*0.05 seconds")
    if not np.allclose(positions[0], sample, rtol=0, atol=1e-5):
        raise ValueError("First joint trajectory position must match the joint sample within 1e-5 rad")
    if np.any(positions < model.lower-1e-9) or np.any(positions > model.upper+1e-9):
        raise ValueError("Joint trajectory violates URDF joint limits")
    cap = np.minimum(model.velocity_limits, load_parameters("osc_params_file")["joint_velocity"])
    slopes = np.diff(positions, axis=0)/pd.TRAJECTORY_DT
    if np.any(np.abs(velocities) > cap+1e-8) or np.any(np.abs(slopes) > cap+1e-8):
        raise ValueError("Joint trajectory exceeds a hardware/configured joint velocity limit")
    if not np.allclose(velocities[-1], 0, rtol=0, atol=1e-8):
        raise ValueError("Final joint trajectory velocity must be twenty zeros")
    if not np.allclose(velocities[:-1], slopes, rtol=1e-5, atol=1e-5):
        raise ValueError("Joint velocity[k] must equal (position[k+1]-position[k])/dt")
    model.set_state(np.asarray(sample, dtype=float))
    allowance = self_penetration(model)
    for start, end in zip(positions[:-1], positions[1:]):
        knots = max(2, int(np.ceil(np.max(np.abs(end-start))/.02))+1)
        validate_joint_path(model, start, end, knots=knots, self_allowance=allowance)
    return {"times": times.tolist(), "joint_position": positions.tolist(),
            "joint_velocity": velocities.tolist()}


def create_joint_trajectory_message(data, plan_id=None):
    import uuid
    times = np.r_[data["times"], pd.TRAJECTORY_DURATION]
    positions = np.vstack((data["joint_position"], data["joint_position"][-1]))
    velocities = np.vstack((data["joint_velocity"], np.zeros(20)))
    message = pd.base.dairlib.lcmt_saved_traj()
    message.metadata.name = "LLM Wuji joint-angle trajectory"
    message.metadata.datetime = plan_id or str(uuid.uuid4())
    message.metadata.description = (
        "Cubic Hermite joint knots (MuJoCo MPC slopes); radians and radians/second"
        if data.get("spline") else "Direct joint references; radians and radians/second")
    message.num_trajectories = 2
    message.trajectory_names = ["joint_position", "joint_velocity"]
    message.trajectories = []
    for name, values in zip(message.trajectory_names, (positions, velocities)):
        block = pd.base.dairlib.lcmt_trajectory_block()
        block.trajectory_name = name
        block.num_points = len(times)
        block.num_datatypes = 20
        block.time_vec = times.tolist()
        block.datapoints = values.T.tolist()
        block.datatypes = ["double"]*20
        message.trajectories.append(block)
    return message


class WujiPDQueryController(WujiJointQueryMixin, pd.LLMPDQueryController):
    reasoning_trace_filename = "test/results/query_LLM_pd_reasoning_trace.txt"

    def __init__(self, args):
        self.hand_model = HandModel(args.hand, with_cube=True)
        super().__init__(args)
        self.configure_joint_query()
        self.response_format = JOINT_SPLINE_FORMAT if self.spline else JOINT_TRAJECTORY_FORMAT
        if self.num_end_effectors != 5:
            raise ValueError("Wuji requires all five fingers")
        self.fallback_goals = grasp_fallback_goals(self.hand_model, getattr(args, "grasp", ""))

    def parse_response(self, text, num_objects=None, prompt_type=None, *, request_state=None):
        parsed = parse_joint_proposal(text, self.hand_model,
                                     getattr(self, "latest_actual_msg", None),
                                     request_state=request_state)
        if parsed is not None:
            data = decode_joint_response(text)
            self.check_trajectory_mode(data)
            validate = validate_joint_spline if self.spline else validate_joint_trajectory
            parsed["joint_trajectory"] = validate(data, parsed["joint_sample"], self.hand_model)
        return parsed

    def publish_llm_messages(self, parsed_llm, sample_msg, subgoal_msg):
        sample, subgoal = self.joint_messages(parsed_llm, sample_msg.utime)
        data = parsed_llm["joint_trajectory"]
        trajectory = create_joint_trajectory_message(data)
        if data.get("spline"):
            path = {"knot_dt": pd.SPLINE_KNOT_DT, "knots": [
                {"t": t, "position": q} for t, q in zip(data["times"], data["joint_position"])]}
        else:
            path = {"dt": pd.TRAJECTORY_DT, "trajectory": [
                {"t": t, "position": q, "velocity": v} for t, q, v in
                zip(data["times"], data["joint_position"], data["joint_velocity"])]}
        self.trajectory_json_file.write_text(json.dumps({
            "joint_names": self.hand_model.joint_names, "units": "radians",
            "joint sample": parsed_llm["joint_sample"],
            "object 0 goal orientation": parsed_llm["objects_quat"][0],
            "object 0 goal position": parsed_llm["objects_pos"][0],
            **path,
        }, indent=2, allow_nan=False)+"\n")
        self.previous_sample = parsed_llm["joint_sample"]
        self.record_execution(parsed_llm)
        self.broadcaster.start_broadcasting(sample, subgoal, trajectory)


def configure_parser(parser):
    pd.configure_parser(parser)
    configure_wuji_parser(parser)
    parser.set_defaults(prompt_base_file=str(ROOT/"model_prompt_pd_base.txt"),
                        prompt_update_file=str(ROOT/"model_prompt_pd_update.txt"),
                        trajectory_json_file=str(ROOT/"test/results/first_stage_trajectory.json"),
                        max_tokens=10000)
    for action in parser._actions:
        if action.dest == "max_tokens":
            action.help = "Maximum response tokens (later prompts in a context; Wuji PD default: 10000)"


if __name__ == "__main__":
    pd.base.main(controller_cls=WujiPDQueryController, configure_parser=configure_parser)
