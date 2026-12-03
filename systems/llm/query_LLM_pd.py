#!/usr/bin/env python3
"""Query an LLM for sample/subgoals and end-effector trajectories.

Uses query_LLM's providers, retries, conversation history, response chaining,
token accounting, and context resets. Loads model_prompt_pd_base.txt and
model_prompt_pd_update.txt from the selected demo. Trajectory times are
seconds relative to playback start.

Default: 100 dense states (dt = 0.05 s) played back as first-order holds.
--spline: 20 position knots (0.25 s apart, 5 s in total) that the controller
(run with --spline) interpolates with a MuJoCo MPC-style cubic spline; the
prompts are the demo's model_prompt_pd_spline_{base,update}.txt.
Demos in DEMO_TRAJECTORY_DURATIONS play back longer (block_ramp: 8 s, i.e.
160 dense states or 32 knots); their prompts must state the same counts.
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

# Default home of --demo-name demos (sampling_c3's anything, T_in_hole, ...).
SAMPLING_C3_DIR = Path(base.DAIRLIB_DIR) / "examples" / "sampling_c3"


TRAJECTORY_DT = 0.05
TRAJECTORY_NUM_STATES = 100
TRAJECTORY_DURATION = TRAJECTORY_NUM_STATES * TRAJECTORY_DT
# Spline mode: knots t_k = k * SPLINE_KNOT_DT, k = 0..19; the final knot is held
# for one knot interval, so the trajectory also lasts TRAJECTORY_DURATION.
SPLINE_NUM_KNOTS = 20
SPLINE_KNOT_DT = 0.25
assert np.isclose(SPLINE_NUM_KNOTS * SPLINE_KNOT_DT, TRAJECTORY_DURATION)
# Demos whose playback is not TRAJECTORY_DURATION long (seconds). dt and
# knot_dt stay fixed; the state and knot counts scale with the duration.
DEMO_TRAJECTORY_DURATIONS = {"block_ramp": 8.0}


def num_states(duration=TRAJECTORY_DURATION):
    """Dense states (t = 0, dt, ..., duration - dt) for a playback duration."""
    count = int(round(duration / TRAJECTORY_DT))
    if count < 2 or not np.isclose(count * TRAJECTORY_DT, duration):
        raise ValueError(f"Trajectory duration must be a multiple of {TRAJECTORY_DT} s")
    return count


def num_knots(duration=TRAJECTORY_DURATION):
    """Spline knots (t = 0, knot_dt, ..., duration - knot_dt) for a duration."""
    count = int(round(duration / SPLINE_KNOT_DT))
    if count < 2 or not np.isclose(count * SPLINE_KNOT_DT, duration):
        raise ValueError(f"Trajectory duration must be a multiple of {SPLINE_KNOT_DT} s")
    return count


def pd_planning_guidance(duration=TRAJECTORY_DURATION):
    return f"""For this request, return a best-effort trajectory reference
using the geometry retained in this context and the supplied motion limits.
No dynamics rollout or robot joint-feasibility tool is available. Dynamic
validation and exhaustive collision proof are not prerequisites for returning
a candidate; do not claim either was performed. Estimate contact effects from
the supplied geometry. Plan a few straight approach/push phases, then expand
them into exactly {num_states(duration)} explicit states at dt = 0.05 seconds, with velocities
computed from consecutive positions and a zero final velocity. Include
stationary states if the motion finishes early. Return failure JSON only for
a specific essential input actually missing from context or a concrete
constraint that prevents a candidate, not for unavailable verification tools,
uncertain predicted object motion, or the length of the output.
"""


def trajectory_format(duration=TRAJECTORY_DURATION):
    n = num_states(duration)
    return f"""Return first_stage_trajectory.json as one JSON code block:
Use {{"dt": 0.05, "trajectory": [...]}} with exactly {n} records of the form
{{"t": ..., "position": [x, y, z], "velocity": [vx, vy, vz]}}.
The trajectory must last exactly {duration:g} seconds ({n} timesteps). Each position and
velocity must contain exactly three finite numbers in world coordinates
(meters and meters/second). Set t[k] to
k * 0.05 for k = 0, ..., {n - 1} (t = 0 through {(n - 1) * TRAJECTORY_DT:.2f} seconds); the controller holds
the final state until t = {duration:.2f} seconds. Set velocity[k] to
(position[k+1] - position[k]) / 0.05 for every nonfinal state and the final
velocity to [0, 0, 0]. The first position must
match the sample. Follow the JSON with only the accompanying sample/subgoal
lines: sample location: [x, y] (or [x, y, z] for spatial demos), then object i
goal orientation: [w, x, y, z] and object i goal position: [x, y, z] for each
object. For N configured objects, return exactly 1 + 2*N sample/subgoal lines.
""" + "\n" + pd_planning_guidance(duration)


def spline_planning_guidance(duration=TRAJECTORY_DURATION):
    return f"""For this request, return a best-effort trajectory reference
using the geometry retained in this context and the supplied motion limits.
No dynamics rollout or robot joint-feasibility tool is available. Dynamic
validation and exhaustive collision proof are not prerequisites for returning
a candidate; do not claim either was performed. Estimate contact effects from
the supplied geometry. Plan a few approach/push phases, then place exactly {num_knots(duration)}
position knots 0.25 seconds apart. The controller interpolates the knots with
a cubic Hermite spline in the style of MuJoCo MPC: the velocity is zero at the
first and last knot, and at every other knot k it is the average of the two
adjacent finite differences, (position[k+1] - position[k-1]) / 0.5. The path
passes through every knot, is smooth between knots, and can bulge slightly
past a knot where the direction changes, so keep a margin from bounds and
obstacles. Between knots, speed can reach 1.5 * |position[k+1] - position[k]| /
0.25; keep that within the velocity limits. The motion comes to rest only at
the final knot; repeat a position on several consecutive knots to slow down or
wait. Return failure JSON only for a specific essential input actually missing
from context or a concrete constraint that prevents a candidate, not for
unavailable verification tools or uncertain predicted object motion.
"""


def spline_trajectory_format(duration=TRAJECTORY_DURATION):
    n = num_knots(duration)
    return f"""Return first_stage_trajectory.json as one JSON code block:
Use {{"knot_dt": 0.25, "knots": [...]}} with exactly {n} records of the form
{{"t": ..., "position": [x, y, z]}}. Set t[k] to k * 0.25 for k = 0, ..., {n - 1}
(t = 0 through {(n - 1) * SPLINE_KNOT_DT:.2f} seconds); the controller holds the final knot until
t = {duration:.2f} seconds, so the trajectory lasts exactly {duration:g} seconds. Each position must
contain exactly three finite numbers in world coordinates (meters). Do not
supply velocities: the controller derives them from the spline. The first
position must match the sample. Follow the JSON with only the accompanying
sample/subgoal lines: sample location: [x, y] (or [x, y, z] for spatial demos),
then object i goal orientation: [w, x, y, z] and object i goal position:
[x, y, z] for each object. For N configured objects, return exactly 1 + 2*N
sample/subgoal lines.
""" + "\n" + spline_planning_guidance(duration)


# The default (TRAJECTORY_DURATION) texts, for callers that import them.
PD_PLANNING_GUIDANCE = pd_planning_guidance()
TRAJECTORY_FORMAT = trajectory_format()
SPLINE_PLANNING_GUIDANCE = spline_planning_guidance()
SPLINE_TRAJECTORY_FORMAT = spline_trajectory_format()


def spline_slopes(times, positions):
    """MuJoCo MPC cubic-spline knot slopes, with the trajectory at rest at both ends.

    Interior knot k: the mean of the finite differences into and out of it.
    The controller evaluates the cubic Hermite spline through these knots.
    """
    times = np.asarray(times, dtype=float)
    positions = np.asarray(positions, dtype=float)
    slopes = np.zeros_like(positions)
    differences = np.diff(positions, axis=0) / np.diff(times)[:, None]
    slopes[1:-1] = 0.5 * (differences[:-1] + differences[1:])
    return slopes


def evaluate_spline(times, positions, slopes, query_times):
    """Cubic Hermite positions and velocities at query_times (held past the ends)."""
    times = np.asarray(times, dtype=float)
    positions = np.asarray(positions, dtype=float)
    slopes = np.asarray(slopes, dtype=float)
    query = np.clip(np.asarray(query_times, dtype=float), times[0], times[-1])
    segment = np.clip(np.searchsorted(times, query, side="right") - 1, 0, len(times) - 2)
    h = (times[segment + 1] - times[segment])[:, None]
    s = (query - times[segment])[:, None] / h
    p0, p1 = positions[segment], positions[segment + 1]
    m0, m1 = slopes[segment], slopes[segment + 1]
    value = ((2*s**3 - 3*s**2 + 1) * p0 + (s**3 - 2*s**2 + s) * h * m0 +
             (-2*s**3 + 3*s**2) * p1 + (s**3 - s**2) * h * m1)
    velocity = ((6*s**2 - 6*s) * (p0 - p1) / h + (3*s**2 - 4*s + 1) * m0 +
                (3*s**2 - 2*s) * m1)
    held = (np.asarray(query_times, dtype=float) > times[-1])[:, None]
    return value, np.where(held, 0.0, velocity)


def spline_knots(data, width, flatten=None, label="Spline knot", duration=TRAJECTORY_DURATION):
    """Validate {"knot_dt": 0.25, "knots": [{t, position}] x num_knots(duration)}
    (20 for 5 s); return times, positions."""
    n = num_knots(duration)
    try:
        knot_dt = data["knot_dt"]
        if (isinstance(knot_dt, bool) or not isinstance(knot_dt, numbers.Real) or
                not np.isfinite(knot_dt) or not np.isclose(knot_dt, SPLINE_KNOT_DT, rtol=0, atol=1e-12)):
            raise ValueError("Spline knot_dt must be 0.25 seconds")
        knots = data["knots"]
        if not isinstance(knots, list) or len(knots) != n:
            raise ValueError(f"The spline requires exactly {n} knots")
        times, positions = [], []
        for knot in knots:
            t = knot["t"]
            if isinstance(t, bool) or not isinstance(t, numbers.Real):
                raise ValueError("Spline knot times must be numbers")
            value = flatten(knot["position"]) if flatten else knot["position"]
            if (not isinstance(value, (list, np.ndarray)) or len(value) != width or any(
                    isinstance(x, bool) or not isinstance(x, numbers.Real) for x in value)):
                raise ValueError(f"Each {label.lower()} position requires exactly {width} numbers")
            times.append(float(t))
            positions.append(np.asarray(value, dtype=float))
    except (KeyError, TypeError) as error:
        raise ValueError(f"Invalid spline knot JSON: {error}") from error
    times, positions = np.asarray(times), np.vstack(positions)
    if not np.isfinite(times).all() or not np.isfinite(positions).all():
        raise ValueError("Spline knot times and positions must be finite")
    if not np.allclose(times, np.arange(n) * SPLINE_KNOT_DT, rtol=0, atol=1e-8):
        raise ValueError(f"Spline knot t[k] must equal k * 0.25 seconds for k = 0, ..., {n - 1}")
    return np.arange(n) * SPLINE_KNOT_DT, positions


def spline_samples(times, positions, dt=TRAJECTORY_DT, duration=TRAJECTORY_DURATION):
    """The spline at the dense playback grid t = 0, dt, ..., duration - dt (for
    5 s: 4.95, as the 100 states)."""
    grid = np.arange(int(round(duration / dt))) * dt
    value, velocity = evaluate_spline(times, positions, spline_slopes(times, positions), grid)
    return grid, value, velocity


def is_spline_data(data):
    return isinstance(data, dict) and "knots" in data


def spline_prompt_path(path):
    """The spline variant of a PD prompt (model_prompt[_x]_pd_spline_*.txt).

    Never fall back to the dense prompt: its 100-state format contradicts the
    spline schema. A path that is already a spline prompt is returned as is.
    """
    if path is None:
        return None
    path = Path(path)
    if "_pd_spline_" in path.name:
        return path
    if "_pd_" not in path.name:
        raise FileNotFoundError(f"No spline variant of PD prompt {path}")
    spline = path.with_name(path.name.replace("_pd_", "_pd_spline_", 1))
    if not spline.is_file():
        raise FileNotFoundError(f"Spline PD prompt not found: {spline}")
    return spline


def resolve_prompt_path(script_dir, demo_name, kind, explicit_path=None):
    """Prefer the demo's PD template; never silently substitute a C3 prompt."""
    if explicit_path:
        path = Path(explicit_path)
        if not path.is_file():
            raise FileNotFoundError(f"PD {kind} prompt not found: {path}")
        return path
    filename = f"model_prompt_pd_{kind}.txt"
    for path in (script_dir / demo_name / filename, script_dir / filename):
        if path.is_file():
            return path
    return None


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
            "trajectory" in value or "end_effector_states" in value or
            "end_effector_position" in value or "knots" in value
        ):
            return value
        if isinstance(value, dict) and (
            "failure" in value or "error" in value or
            value.get("status") in ("failure", "failed", "error") or
            value.get("success") is False
        ):
            raise ValueError("LLM reported no usable stage: " + json.dumps(value))
    raise ValueError("Return first_stage_trajectory.json with dt and trajectory records "
                     "(or, in spline mode, knot_dt and knots)")


def validate_end_effector_states(data, num_end_effectors=1, duration=TRAJECTORY_DURATION):
    """Return times (N,), positions (N,3), velocities (N,3), and canonical JSON.

    Accepts the prompt's dt/trajectory/t schema, plus legacy timestamped
    end_effector_states or end_effector_position/velocity column arrays.
    For spline knots ({knot_dt, knots}), the returned states are the spline
    sampled on the same dense grid (100 states for 5 s), so callers' checks
    cover the path between knots; the canonical JSON keeps the knots.
    duration: the playback length the trajectory must cover (seconds).
    """
    n_ee = 3 * base._end_effector_count(num_end_effectors)
    n_states = num_states(duration)
    if is_spline_data(data):
        knot_times, knots = spline_knots(data, n_ee, label="End-effector knot", duration=duration)
        times, positions, velocities = spline_samples(knot_times, knots, duration=duration)
        canonical = {"knot_dt": SPLINE_KNOT_DT, "knots": [
            {"t": float(t), "position": p.tolist()} for t, p in zip(knot_times, knots)
        ]}
        return times, positions, velocities, canonical
    try:
        stage_format = "trajectory" in data
        if stage_format:
            dt = data["dt"]
            if (isinstance(dt, bool) or not isinstance(dt, numbers.Real) or
                    not np.isfinite(dt) or not np.isclose(dt, TRAJECTORY_DT, rtol=0, atol=1e-12)):
                raise ValueError("Trajectory dt must be 0.05 seconds")
            states = data["trajectory"]
            times = [state["t"] for state in states]
            positions = [state["position"] for state in states]
            velocities = [state["velocity"] for state in states]
        elif "end_effector_states" in data:
            states = data["end_effector_states"]
            times = [state["time"] for state in states]
            positions = [state["position"] for state in states]
            velocities = [state["velocity"] for state in states]
        else:
            times = data["times"]
            positions = data["end_effector_position"]
            velocities = data["end_effector_velocity"]
        if not all(isinstance(values, list) and all(
            isinstance(row, list) and len(row) == n_ee for row in values
        ) for values in (positions, velocities)):
            raise ValueError("Each trajectory state requires exactly 3 position and 3 velocity values per end-effector")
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
    if times.ndim != 1 or times.size != n_states:
        raise ValueError(f"Trajectory requires exactly {n_states} timestamped states for {duration:g} seconds")
    if positions.shape != (times.size, n_ee) or velocities.shape != (times.size, n_ee):
        raise ValueError("Each trajectory state requires exactly 3 position and 3 velocity values per end-effector")
    if not all(np.isfinite(array).all() for array in (times, positions, velocities)):
        raise ValueError("Trajectory times, positions, and velocities must be finite")
    if times[0] != 0 or np.any(np.diff(times) <= 0):
        raise ValueError("Trajectory times must start at zero and strictly increase")
    if not np.allclose(times, np.arange(n_states) * TRAJECTORY_DT, rtol=0, atol=1e-8):
        raise ValueError(f"Trajectory t[k] must equal k * 0.05 seconds for k = 0, ..., {n_states - 1}")
    if not np.allclose(velocities[-1], 0, rtol=0, atol=1e-8):
        raise ValueError("The final trajectory velocity must be [0, 0, 0]")
    if stage_format:
        expected_velocity = np.diff(positions, axis=0) / dt
        if not np.allclose(velocities[:-1], expected_velocity, rtol=1e-5, atol=1e-5):
            raise ValueError("Nonfinal velocity[k] must equal (position[k+1] - position[k]) / dt")
        canonical = {"dt": float(dt), "trajectory": [
            {"t": float(t), "position": p.tolist(), "velocity": v.tolist()}
            for t, p, v in zip(times, positions, velocities)
        ]}
    else:
        canonical = {"end_effector_states": [
            {"time": float(t), "position": p.tolist(), "velocity": v.tolist()}
            for t, p, v in zip(times, positions, velocities)
        ]}
    return times, positions, velocities, canonical


def spline_message_arrays(times, positions, duration=TRAJECTORY_DURATION):
    """Knot times, positions and slopes for a spline message: the knots plus
    the final knot held (zero slope) until the end of playback (duration)."""
    slopes = spline_slopes(times, positions)
    return (np.append(times, duration), np.vstack((positions, positions[-1])),
            np.vstack((slopes, np.zeros(positions.shape[1]))))


def create_trajectory_message(data, plan_id=None, num_end_effectors=1, duration=TRAJECTORY_DURATION):
    """Serialize the trajectory's knots into lcmt_saved_traj.

    Dense states: both FOHs. Spline knots: positions and their MuJoCo MPC
    slopes, which the controller (--spline) interpolates as a cubic Hermite.
    """
    from pydrake.trajectories import PiecewisePolynomial

    n_ee = 3 * base._end_effector_count(num_end_effectors)
    if is_spline_data(data):
        times, positions, slopes = spline_message_arrays(
            *spline_knots(data, n_ee, label="End-effector knot", duration=duration), duration=duration)
        return _knot_message(
            ["end_effector_position", "end_effector_velocity"], times, (positions, slopes),
            "LLM end-effector cubic spline",
            "Cubic Hermite knots (MuJoCo MPC slopes); relative times in seconds", plan_id)
    times, positions, velocities, _ = validate_end_effector_states(data, num_end_effectors, duration)
    # The N states cover N intervals: the last interval holds the final
    # stationary state. Include its endpoint so C++ playback ends at duration.
    times = np.append(times, duration)
    positions = np.vstack((positions, positions[-1]))
    velocities = np.vstack((velocities, np.zeros(n_ee)))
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
        block.num_datatypes = n_ee
        block.time_vec = times.tolist()
        block.datapoints = np.column_stack([
            trajectory.value(float(t)).reshape(n_ee) for t in times
        ]).tolist()
        block.datatypes = ["double"] * n_ee
        message.trajectories.append(block)
    return message


def _knot_message(names, times, values, name, description, plan_id=None):
    message = base.dairlib.lcmt_saved_traj()
    message.metadata.name = name
    message.metadata.datetime = plan_id or str(uuid.uuid4())
    message.metadata.description = description
    message.num_trajectories = len(names)
    message.trajectory_names = list(names)
    message.trajectories = []
    for trajectory_name, samples in zip(names, values):
        block = base.dairlib.lcmt_trajectory_block()
        block.trajectory_name = trajectory_name
        block.num_points = len(times)
        block.num_datatypes = samples.shape[1]
        block.time_vec = [float(t) for t in times]
        block.datapoints = np.asarray(samples, dtype=float).T.tolist()
        block.datatypes = ["double"] * samples.shape[1]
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
    spline = False  # --spline: 20 cubic-spline knots instead of 100 dense states
    trajectory_duration = TRAJECTORY_DURATION  # per demo; see DEMO_TRAJECTORY_DURATIONS
    reasoning_trace_filename = "query_LLM_pd_reasoning_trace.txt"
    # The PD prompt requires checks against the SDF collision geometry. Let the
    # shared context pipeline retain these OBJ files along with the main mesh.
    include_collision_meshes = True

    def __init__(self, args):
        self.spline = bool(getattr(args, "spline", False))
        script_dir = SAMPLING_C3_DIR
        demo_dir = Path(getattr(args, "demo_dir", None) or script_dir / args.demo_name)
        # Playback length (s); the prompts' record/knot counts must match it.
        self.trajectory_duration = DEMO_TRAJECTORY_DURATIONS.get(demo_dir.name, TRAJECTORY_DURATION)
        self.response_format = trajectory_format(self.trajectory_duration)
        base_path = resolve_prompt_path(demo_dir.parent, demo_dir.name, "base", args.prompt_base_file)
        update_path = resolve_prompt_path(demo_dir.parent, demo_dir.name, "update", args.prompt_update_file)
        if self.spline:
            base_path, update_path = spline_prompt_path(base_path), spline_prompt_path(update_path)
            self.response_format = spline_trajectory_format(self.trajectory_duration)
        args.prompt_base_file = str(base_path) if base_path else None
        args.prompt_update_file = str(update_path) if update_path else None
        super().__init__(args)
        if self.num_end_effectors > 1 and self.spline:
            self.response_format += (
                " Return a single JSON code block with knot_dt: 0.25 and knots: exactly "
                f"{num_knots(self.trajectory_duration)} "
                "records {t, position}. Each position must be a flat array of "
                f"{3 * self.num_end_effectors} values (ordered XYZ blocks). t[k]=k*0.25. "
                "First position equals the flattened sample locations. "
                + spline_planning_guidance(self.trajectory_duration)
            )
        elif self.num_end_effectors > 1:
            self.response_format += (
                " Return a single JSON code block with dt: 0.05 and trajectory: exactly "
                f"{num_states(self.trajectory_duration)} "
                "records {t, position, velocity}. Each position and velocity must be a flat "
                f"array of {3 * self.num_end_effectors} values (ordered XYZ blocks). "
                "t[k]=k*0.05; velocity[k]=(position[k+1]-position[k])/0.05, "
                "final velocity all zero. First position equals the flattened sample locations. "
                + pd_planning_guidance(self.trajectory_duration)
            )
        # Keep the templates loaded and expanded for the startup object count by
        # the shared initializer. Rereading them would restore raw placeholders.
        # Demos without PD templates use only the generic PD output schema.
        if base_path is None:
            self.prompt_base_template = ""
        if update_path is None:
            self.prompt_update_template = self.prompt_base_template
        self.max_trajectory_duration = getattr(args, "max_trajectory_duration", None)
        if self.max_trajectory_duration is not None and (
            not np.isfinite(self.max_trajectory_duration) or self.max_trajectory_duration < self.trajectory_duration
        ):
            raise ValueError("Maximum trajectory duration must be finite and at least "
                             f"{self.trajectory_duration:g} seconds")
        channels_file = "lcm_channels_hardware.yaml" if args.hardware else "lcm_channels_simulation.yaml"
        channels_path = demo_dir / "parameters" / channels_file
        channels = base.yaml.safe_load(channels_path.read_text()) if channels_path.exists() else {}
        self.trajectory_channel = args.trajectory_channel or channels.get("LLM_ee_trajectory", "LLM_ee_trajectory")
        self.trajectory_json_file = Path(args.trajectory_json_file)
        self.broadcaster = PDLCMBroadcaster(
            self.lcm_url, self.sample_channel, self.subgoal_channel,
            rate_hz=args.publish_rate, trajectory_channel=self.trajectory_channel,
        )

    def build_prompt(self, template_or_actual, actual_or_final=None, final_parsed=None):
        prompt = super().build_prompt(template_or_actual, actual_or_final, final_parsed)
        if getattr(self, "demo_name", None) == "wuji":
            config_path = Path(self.demo_dir) / "parameters" / f"{getattr(self.args, 'hand', 'right')}_kinematics.json"
            prompt = prompt.replace("{wuji geometry and workspaces}", config_path.read_text())
            return prompt + "\n\n" + self.response_format
        actual = actual_or_final if isinstance(template_or_actual, str) else template_or_actual
        actual = actual or {}
        options_path = getattr(self, "c3plus_options_path", None)
        options = base.yaml.safe_load(Path(options_path).read_text()) if options_path and Path(options_path).is_file() else {}
        options = options or {}
        controller_path = Path(getattr(self, "demo_dir", Path(base.DAIRLIB_DIR) / "examples/sampling_c3" / self.demo_name)) / "parameters/sampling_c3_controller_params.yaml"
        controller_options = base.yaml.safe_load(controller_path.read_text()) if controller_path.is_file() else {}
        osc_path = (controller_options or {}).get("osc_params_file")
        osc_options = base.yaml.safe_load((Path(base.DAIRLIB_DIR) / osc_path).read_text()) if osc_path else {}
        osc_options = osc_options or {}

        planar = self.prompt_type in ("anything", "T_in_hole")
        if planar:
            self.z_height = self.load_sampling_z_height()
            vertical = f"planar motion at fixed center height z = {self.z_height:g} m"
        else:
            z_limits = [row[3:5] for row in (self.workspace_limits or []) if row[:3] == [0, 0, 1]]
            vertical = f"spatial motion; permitted center z range: {z_limits or 'not supplied'}"
        velocity_bounds = options.get("ee_velocity_limits")
        velocity_limits = "not supplied"
        if velocity_bounds and len(velocity_bounds) == 2:
            cap = min(abs(float(value)) for value in velocity_bounds)
            velocity_limits = json.dumps([cap, cap, 0.0 if planar else cap]) + " m/s"
        additional_limits = "No robot joint or actuator bounds are supplied for LLM verification."
        if osc_options.get("enforce_acceleration_constraints"):
            additional_limits += (
                f" OSC clamps commanded end-effector acceleration componentwise to "
                f"{osc_options['end_effector_acceleration']} m/s^2; this is a controller bound, "
                "not a smooth reference interpolation. " + (
                    "The controller interpolates the knots with a cubic spline."
                    if self.spline else "This pipeline supports first-order holds only."))
        else:
            additional_limits += " No finite acceleration limit is imposed on the reference."

        # Use the environment model and transform definitions from the same
        # resources as the simulator, rather than guessing table/obstacle poses.
        resource_dir = Path(base.DAIRLIB_DIR) / "examples/sampling_c3"
        constants = (resource_dir / "sampling_c3_utils.h").read_text()
        def environment_model(name, offset):
            model = resource_dir / "urdf" / f"{name}.urdf"
            translation = re.search(rf"{offset}\s*=\s*\{{([^}}]+)\}}", constants).group(1)
            return (f"{name}.urdf, identity rotation, world translation [{translation}]. "
                    f"Collision origins below are relative to that frame:\n{model.read_text()}")

        obstacles = [environment_model("platform", "kFrankaToPlatformOffset")]
        if options.get("include_walls") and self.demo_name != "3d_printer":
            wall_constants = re.findall(
                r"static const [^;]*(?:kWall|kGroundTo(?:Left|Right|Front|Back)WallOffset)[^;]*;", constants
            )
            obstacles.append(
                "Fixed left/right/front/back box walls from AddWallsToPlant. Their dimensions "
                "and ground-relative center offsets are defined below; add the ground world "
                "translation above. Side box sizes are [kWallLengthX, kWallWidth, kWallHeight]; "
                "front/back sizes are [kWallWidth, kWallLengthY + 2*kWallWidth, kWallHeight].\n" +
                "\n".join(wall_constants)
            )
        for environment in getattr(self, "env_contexts", []):
            obstacles.append(f"{environment['env_name']}: geometry retained in the OBJ/URDF context")
        raw = actual.get("raw_vector", [])
        n_ee = 3 * getattr(self, "num_end_effectors", 1)
        velocity_start = n_ee + 7 * self.num_objects
        ee_state = {
            "position": actual.get("ee_position"),
            "velocity": raw[velocity_start:velocity_start + n_ee] or None,
        }
        object_velocities = []
        for i in range(self.num_objects):
            start = velocity_start + n_ee + 6 * i
            if len(raw) >= start + 6:
                object_velocities.append({
                    "object_index": i,
                    "angular_velocity_xyz": raw[start:start + 3],
                    "linear_velocity_xyz": raw[start + 3:start + 6],
                })
        history = (
            "Previous plans are retained in the conversation context; the current measured object poses "
            "and velocities are the observed outcome. Do not assume previous subgoals were reached."
            if self.conversation_history else "none"
        )
        observed_history = json.dumps({
            "history": history,
            "object_velocities": object_velocities or None,
        })
        d = self.trajectory_duration
        spelled = {5.0: "five", 8.0: "eight"}.get(float(d), f"{d:g}")
        start_mode = (f"The controller repositions to the selected sample before t=0; the {spelled}-second "
                      "playback starts at that sample.")
        replacements = {
            "fixed center height z, or permitted z range": vertical,
            "velocity limits": velocity_limits,
            "limits or explicitly none": additional_limits,
            "duration": (f"{d:g} s (exactly {num_knots(d)} spline knots 0.25 s apart; the final knot is held until {d:g} s)"
                         if self.spline else f"{d:g} s (exactly {num_states(d)} timesteps at dt = 0.05 s)"),
            "a reset location / a location that must be reached from the supplied current end-effector state":
                "a reset location for playback: the controller reaches it with its separate repositioning phase before t=0",
            "reset to selected sample / start from supplied current state": start_mode,
            "reset to selected sample / start from current state": start_mode,
            "position and velocity": json.dumps(ee_state),
            "state": json.dumps(ee_state),
            "sample or none": json.dumps(getattr(self, "previous_sample", None)),
            "current ee velocity": json.dumps(ee_state["velocity"]) if ee_state["velocity"] is not None else "not available",
            "details or none": additional_limits + (
                " OSC tracks the spline's position and velocity." if self.spline else
                " OSC tracks the supplied position and velocity references independently."),
            "parameters": "Mass, inertia, friction, and collision/contact parameters are provided in the object SDF and environment URDF files retained in this context.",
            "history and velocities or none": observed_history,
            "velocities and history or none": observed_history,
            "history or none": observed_history,
            "changes or none": f"No additional changes reported. Current componentwise end-effector velocity limits: {velocity_limits}. {additional_limits}",
            "table geometry and pose": environment_model("ground", "kFrankaToGroundOffset"),
            "geometry and poses, or none": "\n".join(obstacles),
            "details, or none": "Physical parameters are supplied in the object SDF and environment URDF files. No dynamics rollout or robot joint-feasibility tool is available to the LLM. Return a best-effort trajectory reference with estimated contact effects; do not claim dynamic validation.",
            "history, or none": history,
        }
        for key, value in replacements.items():
            prompt = prompt.replace("{" + key + "}", value)
        prompt += (
            "\n\nRuntime Cartesian constraints also apply (use the intersection with template bounds):\n" +
            base.format_limits_summary(self.workspace_limits, self.robot_radius_limits)
        )
        # A text API cannot create an attached file. Match the template's fallback
        # exactly; avoid appending a competing legacy end_effector_states schema.
        if "first_stage_trajectory.json" in prompt:
            guidance = (spline_planning_guidance if self.spline else pd_planning_guidance)(d)
            return prompt + "\n\n" + guidance + "\nReturn the JSON in one code block followed by the requested sample/subgoal lines."
        single = (spline_trajectory_format if self.spline else trajectory_format)(d)
        return prompt + "\n\n" + (self.response_format if getattr(self, "num_end_effectors", 1) > 1 else single)

    def check_trajectory_mode(self, data):
        """Reject a dense trajectory in spline mode, and spline knots otherwise."""
        if is_spline_data(data) != self.spline:
            raise ValueError(
                f"Return knot_dt and exactly {num_knots(self.trajectory_duration)} spline knots, "
                "not dense trajectory records"
                if self.spline else
                f"Return dt and exactly {num_states(self.trajectory_duration)} trajectory records, "
                "not spline knots")

    def parse_response(self, text, num_objects=None, prompt_type=None):
        data = extract_trajectory_json(text)
        self.check_trajectory_mode(data)
        # Keep trajectory arrays out of the legacy single-object goal parser.
        goals = {key: value for key, value in data.items() if key not in (
            "dt", "trajectory", "sample_index", "end_effector_states", "times", "end_effector_position",
            "end_effector_velocity", "knot_dt", "knots"
        )}
        goal_text = json.dumps(goals) if any("sample" in key.lower() for key in goals) else text
        parsed = super().parse_response(goal_text, num_objects=num_objects, prompt_type=prompt_type)
        if parsed is None:
            return None
        count = getattr(self, "num_end_effectors", 1)
        _, positions, _, canonical = validate_end_effector_states(data, count, self.trajectory_duration)
        if getattr(self, "demo_name", None) == "T_in_hole" and not np.allclose(
            positions[:, 2::3], self.z_height, rtol=0, atol=1e-6
        ):
            raise ValueError("T_in_hole trajectories must keep every end-effector position at the configured planar z-height")
        if "sample_index" in data and (
            isinstance(data["sample_index"], bool) or not isinstance(data["sample_index"], numbers.Integral)
            or data["sample_index"] != 0
        ):
            raise ValueError("PD playback starts at the sample; sample_index must be 0 if provided")
        duration = getattr(self, "max_trajectory_duration", None)
        if duration is not None and self.trajectory_duration > duration + 1e-8:
            raise ValueError(f"Trajectory duration exceeds the {duration:g}-second maximum")
        sample_z = parsed.get("sample_z")
        if sample_z is None and self.z_height is None and "samples_xyz" not in parsed:
            raise ValueError("A 3D sample location is required for this demo")
        sample = np.asarray(parsed.get("samples_xyz", [*parsed["sample_xy"], self.z_height if sample_z is None else sample_z])).reshape(-1)
        if sample.shape != (3 * count,) or not np.allclose(positions[0], sample, atol=0.005, rtol=0):
            raise ValueError("The first trajectory position must match the sample within 5 mm")
        parsed["end_effector_trajectory"] = canonical
        return parsed

    def publish_llm_messages(self, parsed_llm, sample_msg, subgoal_msg):
        data = parsed_llm["end_effector_trajectory"]
        message = create_trajectory_message(data, num_end_effectors=self.num_end_effectors,
                                            duration=self.trajectory_duration)
        self.trajectory_json_file.write_text(json.dumps(data, indent=2, allow_nan=False) + "\n")
        self.previous_sample = list(sample_msg.state)
        print(f"[PD] Saved end-effector states to {self.trajectory_json_file}")
        self.broadcaster.start_broadcasting(sample_msg, subgoal_msg, message)


def configure_parser(parser):
    parser.description = "Query an LLM for LLM_pd_controller samples, subgoals, and trajectories."
    # Hard cap on output tokens (thinking included); the user's budget limit.
    parser.set_defaults(max_tokens=10000)
    for action in parser._actions:
        if action.dest == "max_tokens":
            action.help = "Maximum generation/completion tokens for LLM response (later prompts in a context; PD default: 10000; use -1 for unlimited)"
    parser.add_argument("--trajectory-channel", default=None,
                        help="Override LLM_ee_trajectory LCM channel")
    parser.add_argument("--trajectory-json-file", default="first_stage_trajectory.json",
                        help="Write validated end-effector states to this JSON file")
    parser.add_argument("--spline", action="store_true",
                        help="Ask for position knots 0.25 s apart (20 over 5 s; block_ramp: 32 over 8 s), "
                             "interpolated by a MuJoCo MPC-style "
                             "cubic spline (run the PD controller with --spline); uses the demo's "
                             "model_prompt*_pd_spline_{base,update}.txt prompts")
    parser.add_argument("--max-trajectory-duration", type=float, default=None,
                        help="Optional duration cap in seconds; must allow the demo's required trajectory "
                             "duration (5 s; block_ramp 8 s)")


if __name__ == "__main__":
    base.main(controller_cls=LLMPDQueryController, configure_parser=configure_parser)
