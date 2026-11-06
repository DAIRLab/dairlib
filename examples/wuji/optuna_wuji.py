#!/usr/bin/env python3
"""Tune eleven C3 costs for the native Wuji 20-second yaw MPC experiment.

References:
  DAIRLab/dairlib eric/iC3_tracking: examples/iC3/plate/optuna_franka_plate.py
  cuie23/iC3 MS-iC3: optuna_point_hand_pivot_pruning.py
The signed U-ratio conversion is intentionally identical to the latter.
"""
import argparse
import atexit
import copy
import ctypes
import hashlib
import json
import logging
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import tempfile
import threading
import time

import yaml
from model import HandModel

ROOT = Path(__file__).resolve().parents[2]
DEMO = ROOT / "examples/wuji"
DEFAULT_LCM_URL = "udpm://239.255.76.67:7667?ttl=0"
TUNABLES = (
    "w_G", "w_R", "joint_position_cost", "cube_quaternion_cost",
    "cube_position_cost", "joint_velocity_cost", "cube_velocity_cost",
    "g_lambda", "g_eta", "u_ratio_finger_cube", "u_ratio_cube_ground",
)
LOG = logging.getLogger("wuji_optuna")


def quaternion_error(goal, actual):
    """SO(3) geodesic error in radians, including normalization and q/-q."""
    if len(goal) != 4 or len(actual) != 4:
        raise ValueError("Expected WXYZ quaternions")
    def normalized(q):
        if not all(math.isfinite(x) for x in q):
            raise ValueError("Non-finite quaternion")
        norm = math.sqrt(sum(x*x for x in q))
        if norm < 1e-12:
            raise ValueError("Zero quaternion")
        return [x/norm for x in q]
    a, b = normalized(goal), normalized(actual)
    return 2*math.acos(min(1.0, abs(sum(x*y for x, y in zip(a, b)))))


def projection_ratio(ratio):
    """Reference (b): signed tenths, with a +1 only on the nonnegative side."""
    if not isinstance(ratio, int) or not -200 <= ratio <= 199:
        raise ValueError("Projection ratio must be an integer in [-200, 199]")
    return (1.0, abs(ratio)/10.0) if ratio < 0 else (1.0+ratio/10.0, 1.0)


def suggest_parameters(trial):
    # G, position/quaternion, contact, and signed-ratio ranges follow (b).
    # R follows the LCM reference (a); velocity ranges include the Wuji baseline.
    return {
        "w_G": trial.suggest_float("w_G", .01, 50, step=.01),
        "w_R": trial.suggest_int("w_R", 10, 1000, step=10),
        "joint_position_cost": trial.suggest_int("joint_position_cost", 100, 5000, step=100),
        "cube_quaternion_cost": trial.suggest_int("cube_quaternion_cost", 10000, 1000000, step=10000),
        "cube_position_cost": trial.suggest_int("cube_position_cost", 100, 10000, step=100),
        "joint_velocity_cost": trial.suggest_float("joint_velocity_cost", .01, 100, log=True),
        "cube_velocity_cost": trial.suggest_float("cube_velocity_cost", .01, 100, log=True),
        "g_lambda": trial.suggest_int("g_lambda", 2, 100, step=2),
        "g_eta": trial.suggest_int("g_eta", 2, 100, step=2),
        "u_ratio_finger_cube": trial.suggest_int("u_ratio_finger_cube", -200, 199),
        "u_ratio_cube_ground": trial.suggest_int("u_ratio_cube_ground", -200, 199),
    }


def apply_parameters(base, params):
    """Change only requested costs in this repository's flat SamplingC3 schema."""
    if set(params) != set(TUNABLES):
        raise ValueError("Exactly the eleven documented parameters are required")
    if not all(math.isfinite(v) for v in params.values()):
        raise ValueError("Non-finite parameter")
    if any(params[k] <= 0 for k in TUNABLES if not k.startswith("u_ratio_")):
        raise ValueError("Cost weights must be positive")
    if base["resolve_contacts_to_lists"] != [[2, 2, 2, 2, 2, 8]]:
        raise ValueError("Expected two segment/cube contacts per finger and eight corner-sphere/palm-box contacts")
    if base["num_friction_directions"] != 2 or base["resolve_as_planar_contacts_list"] != [0]*6:
        raise ValueError("Expected four friction rays per spatial contact")
    result = copy.deepcopy(base)
    result["w_G"], result["w_R"] = params["w_G"], params["w_R"]
    q = result["q_vector"]
    if len(q) != 53:
        raise ValueError("Expected [20 hand q, 7 cube q, 20 hand v, 6 cube v]")
    q[:20] = [params["joint_position_cost"]]*20
    q[20:24] = [params["cube_quaternion_cost"]]*4
    q[24:27] = [params["cube_position_cost"]]*3
    q[27:47] = [params["joint_velocity_cost"]]*20
    q[47:53] = [params["cube_velocity_cost"]]*6
    # The enabled quaternion-dependent Hessian replaces the four q_vector
    # entries. Tune its effective weight as well; leave its flag/regularizer fixed.
    result["q_quaternion_dependent_weight"] = params["cube_quaternion_cost"]
    finger = projection_ratio(params["u_ratio_finger_cube"])
    ground = projection_ratio(params["u_ratio_cube_ground"])
    for name, rows in result.items():
        if not name.endswith("_list"):
            continue
        if name.startswith("g_lambda") or name.startswith("g_eta"):
            value = params["g_lambda" if name.startswith("g_lambda") else "g_eta"]
            for row in rows:
                row[:] = [value]*len(row)
        elif name.startswith("u_lambda") or name.startswith("u_eta"):
            index = 0 if name.startswith("u_lambda") else 1
            for row in rows:
                if len(row) not in (18, 72):
                    raise ValueError(f"Unexpected contact cost dimension: {name}")
                rays = len(row)//18
                row[:] = [finger[index]]*(10*rays)+[ground[index]]*(8*rays)
    return result


def render_options(template, options):
    """Replace scalar tokens only, preserving the sampling_c3 YAML formatting."""
    document = yaml.compose(template)
    before = yaml.safe_load(template)
    replacements = []
    def visit(node, value):
        if isinstance(node, yaml.SequenceNode):
            if len(node.value) != len(value):
                raise ValueError("Tuning must not change any array dimension")
            for child, entry in zip(node.value, value):
                visit(child, entry)
        elif isinstance(node, yaml.ScalarNode):
            token = str(value)
            if isinstance(value, float) and "e" in token.lower() and "." not in token.split("e")[0]:
                token = token.replace("e", ".0e")
            replacements.append((node.start_mark.index, node.end_mark.index, token))
        else:
            raise ValueError("Only scalar and array cost fields may change")
    for key, node in document.value:
        if before[key.value] != options[key.value]:
            visit(node, options[key.value])
    result = template
    for start, end, value in sorted(replacements, reverse=True):
        result = result[:start]+value+result[end:]
    if yaml.safe_load(result) != options:
        raise ValueError("Rendered options differ from requested options")
    return result


class FixedInputsChanged(Exception):
    """Abort the study instead of mixing experiments with different physics."""


class Monitor:
    """Observe setup, MPC execution, and the final metric exclusively over LCM."""
    def __init__(self, url, hand):
        sys.path.insert(0, str(ROOT / "bazel-bin/lcmtypes"))
        import lcm
        from dairlib import (lcmt_c3_state, lcmt_object_state, lcmt_osc_output,
                             lcmt_robot_input, lcmt_robot_output,
                             lcmt_sampling_c3_debug, lcmt_timestamped_saved_traj)
        self.bus = lcm.LCM(url)
        self.stop_event = threading.Event()
        self.condition = threading.Condition(threading.RLock())
        self.scenario = yaml.safe_load((DEMO/"optuna_scenario.yaml").read_text())
        self.geometry = json.loads((DEMO/f"calibration/{hand}_kinematics.json").read_text())
        self.center = self.scenario[f"cube_center_{hand}"]
        self.initial_q = self.scenario[f"q_init_{hand}"]
        self.object_states, self.joint_states = [], []
        self.goal = None
        self.osc_failures = self.rejected_plans = None
        self.c3_count = self.trajectory_count = self.command_count = 0
        self.last_c3_utime = None
        self.minimum_joint_margin = math.inf
        self.max_joint_speed = 0.0
        self.max_joint_velocity_limit_ratio = 0.0
        self.object_count, self.osc_count = 0, 0
        self.kinematics = HandModel(hand, with_cube=False)
        self.tip_sample_utime = -1000000
        self.initial_tips = None
        self.tip_displacements = [0.0]*5
        self.tip_contact_peaks = [0.0]*5
        self.error = None
        manifest = yaml.safe_load((DEMO/"parameters/sampling_c3_controller_params.yaml").read_text())
        channels = yaml.safe_load((ROOT/manifest["lcm_channels_simulation_file"]).read_text())
        for channel, message_type, handler in (
            (channels["finger_contact_forces_channel"], lcmt_c3_state, self.on_forces),
            (channels["object_state_channels"][0], lcmt_object_state, self.on_object),
            (channels["osc_debug_channel"], lcmt_osc_output, self.on_osc),
            (channels["wuji_state_channel"], lcmt_robot_output, self.on_robot),
            (channels["wuji_input_channel"], lcmt_robot_input, self.on_command),
            (channels["c3_final_target_state_channel"], lcmt_c3_state, self.on_goal),
            (channels["osc_status_channel"], lcmt_c3_state, self.on_status),
            (channels["sampling_c3_debug_channel"], lcmt_sampling_c3_debug, self.on_c3),
            (channels["tracking_trajectory_actor_channel"], lcmt_timestamped_saved_traj, self.on_trajectory),
        ):
            def callback(_, data, decode=message_type.decode, handle=handler):
                with self.condition:
                    handle(decode(data))
                    self.condition.notify_all()
            self.bus.subscribe(channel, callback)
        self.thread = threading.Thread(target=self.spin, daemon=True)
        self.thread.start()

    def on_object(self, msg):
        if msg.num_positions != 7 or msg.num_velocities != 6:
            raise ValueError("Malformed native cube state")
        if not all(math.isfinite(x) for x in (*msg.position, *msg.velocity)):
            raise ValueError("Non-finite native cube state")
        if self.object_states and msg.utime <= self.object_states[-1][0]:
            return
        self.object_states.append((msg.utime, list(msg.position), list(msg.velocity)))
        self.object_count += 1

    def on_osc(self, msg):
        tasks = [task for task in msg.tracking_data if task.name.endswith("_joints")]
        if len(tasks) != 5 or any(task.y_dim != 4 for task in tasks):
            raise ValueError("OSC must publish five four-joint tracking tasks")
        self.osc_count += 1

    def on_forces(self, msg):
        if msg.num_states != 15 or len(msg.state) != 15:
            raise ValueError("Malformed fingertip contact forces")
        if not all(math.isfinite(x) for x in msg.state):
            raise ValueError("Non-finite fingertip contact forces")
        for i in range(5):
            force = math.sqrt(sum(x*x for x in msg.state[3*i:3*i+3]))
            self.tip_contact_peaks[i] = max(self.tip_contact_peaks[i], force)

    def on_robot(self, msg):
        if msg.num_positions != 20 or msg.num_velocities != 20:
            raise ValueError("Malformed native hand state")
        if not all(math.isfinite(x) for x in (*msg.position, *msg.velocity)):
            raise ValueError("Non-finite native hand state")
        if self.joint_states and msg.utime <= self.joint_states[-1][0]:
            return
        self.joint_states.append((msg.utime, list(msg.position), list(msg.velocity)))
        self.minimum_joint_margin = min(self.minimum_joint_margin,
            *(q-lo for q, lo in zip(msg.position, self.geometry["joint_lower"])),
            *(hi-q for q, hi in zip(msg.position, self.geometry["joint_upper"])))
        self.max_joint_speed = max(self.max_joint_speed, *(abs(v) for v in msg.velocity))
        self.max_joint_velocity_limit_ratio = max(self.max_joint_velocity_limit_ratio,
            *(abs(v)/limit for v, limit in zip(msg.velocity, self.kinematics.velocity_limits)))
        if msg.utime - self.tip_sample_utime >= 20000:
            tips = self.kinematics.positions(msg.position)
            if self.initial_tips is None:
                self.initial_tips = tips.copy()
            self.tip_displacements = [max(previous, math.dist(now, initial))
                for previous, now, initial in zip(self.tip_displacements, tips, self.initial_tips)]
            self.tip_sample_utime = msg.utime


    def on_command(self, msg):
        if msg.num_efforts != 20 or not all(math.isfinite(x) for x in msg.efforts):
            raise ValueError("Malformed native OSC torque command")
        self.command_count += 1

    def on_goal(self, msg):
        if msg.num_states != 53 or len(msg.state) != 53:
            raise ValueError("Malformed native C3 goal")
        if self.goal is None:
            self.goal = (msg.utime, list(msg.state))

    def on_status(self, msg):
        if msg.num_states != 2 or len(msg.state) != 2:
            raise ValueError("Malformed OSC status")
        self.osc_failures, self.rejected_plans = (int(x) for x in msg.state)

    def on_c3(self, msg):
        if not msg.is_c3_mode or not msg.is_forced_into_c3:
            raise ValueError("The tuning controller must remain in forced C3 mode")
        # Feedback-driven diagrams can republish a cached plan between solves.
        if msg.utime != self.last_c3_utime:
            self.c3_count += 1
            self.last_c3_utime = msg.utime

    def on_trajectory(self, msg):
        positions = [block for block in msg.saved_traj.trajectories
                     if block.trajectory_name == "joint_position_target"]
        if len(positions) != 1 or positions[0].num_datatypes != 20:
            raise ValueError("C3 must publish twenty joint position targets")
        self.trajectory_count += 1

    def settled(self):
        """Require a full simulated-time window of measured stable feedback."""
        with self.condition:
            if not self.object_states or not self.joint_states or self.osc_failures is None:
                return False
            hold = round(self.scenario["settling_duration"]*1e6)
            until = min(self.object_states[-1][0], self.joint_states[-1][0])
            since = until-hold
            if max(self.object_states[0][0], self.joint_states[0][0]) > since:
                return False
            objects = [state for state in self.object_states if since <= state[0] <= until]
            joints = [state for state in self.joint_states if since <= state[0] <= until]
            if len(objects) < 2 or len(joints) < 2 or self.osc_count < 2:
                return False
            # Rigid mesh contact produces small high-frequency velocity jumps.
            # As in reference (a), certify settling from a measured pose window.
            first = objects[0][1]
            return (all(math.dist(p[4:7], self.center) < .001 and
                        math.dist(p[4:7], first[4:7]) < .0005 and
                        quaternion_error(p[:4], first[:4]) < .01
                        for _, p, v in objects) and
                    all(max(abs(a-b) for a, b in zip(q, self.initial_q)) < .02 and
                        max(map(abs, v)) < .05 for _, q, v in joints))

    def result(self):
        """Score the exact final LCM sample, or the first observed fall."""
        with self.condition:
            if self.goal is None or not self.c3_count or not self.trajectory_count:
                return None
            start, goal = self.goal
            end = start+round(self.scenario["duration"]*1e6)
            states = [state for state in self.object_states if state[0] >= start]
            if not states:
                return None
            final, fell = None, False
            for state in states:
                position = state[1][4:7]
                fell = (position[2] < self.geometry["palm_top"]-self.scenario["fall_drop_below_palm"] or
                        math.dist(position, self.center) > self.scenario["max_cube_distance"])
                if fell or state[0] >= end:
                    final = state
                    break
            if final is None:
                return None
            if not fell and final[0] != end:
                raise RuntimeError("Missing final cube sample at exactly 20 simulated seconds")
            if self.osc_count == 0 or self.command_count == 0 or self.osc_failures is None:
                raise RuntimeError("Missing live OSC tracking, torque commands, or status")
            angle = quaternion_error(goal[20:24], final[1][:4])
            return dict(goal_quaternion=goal[20:24], initial_quaternion=states[0][1][:4],
                        final_quaternion=final[1][:4], final_position=final[1][4:7],
                        start_utime=start, final_utime=final[0], duration=(final[0]-start)*1e-6,
                        fell=fell, fall_penalty=self.scenario["fall_penalty"],
                        angle_error_radians=angle, score=angle+(self.scenario["fall_penalty"] if fell else 0),
                        mpc_plans=self.c3_count, osc_failures=self.osc_failures,
                        rejected_plans=self.rejected_plans,
                        minimum_joint_limit_margin=self.minimum_joint_margin,
                        max_joint_speed=self.max_joint_speed,
                        max_joint_velocity_limit_ratio=self.max_joint_velocity_limit_ratio,
                        fingertip_displacements=self.tip_displacements.copy(),
                        finger_contact_peaks=self.tip_contact_peaks.copy(),
                        lcm_object_messages=self.object_count, lcm_osc_messages=self.osc_count,
                        lcm_command_messages=self.command_count, lcm_trajectory_messages=self.trajectory_count)

    def wait(self):
        with self.condition:
            if self.error:
                raise RuntimeError("LCM monitoring failed") from self.error
            self.condition.wait(timeout=.05)

    def spin(self):
        try:
            while not self.stop_event.is_set():
                self.bus.handle_timeout(50)
        except Exception as error:
            with self.condition:
                self.error = error
                self.condition.notify_all()

    def close(self):
        self.stop_event.set()
        self.thread.join(timeout=2)


def fixed_inputs_hash(template):
    digest = hashlib.sha256(template.encode())
    files = (sorted((DEMO/"parameters").glob("*")) +
             sorted((DEMO/"controller_profiles").glob("*")) +
             sorted((DEMO/"calibration").glob("*")) +
             sorted((DEMO/"urdf").rglob("*")))
    files.append(DEMO/"optuna_scenario.yaml")
    # Executing a different controller must not silently resume a study whose
    # earlier trials used the frozen/stale-reference implementation.
    files.extend(DEMO/name for name in (
        "wuji_utils.cc", "wuji_utils.h", "wuji_osc_controller.cc",
        "wuji_LLM_c3_controller.cc", "wuji_sim.cc"))
    files.extend(ROOT/f"systems/controllers/LLM_c3_controller.{suffix}"
                 for suffix in ("cc", "h"))
    files.extend(ROOT/f"common/update_context.{suffix}" for suffix in ("cc", "h"))
    for path in files:
        if path.is_file():
            digest.update(str(path.relative_to(ROOT)).encode())
            digest.update(path.read_bytes())
    return digest.hexdigest()


def run_trial(bin_dir, options_text, hand, url, timeout, settle_timeout=15):
    # The native controller needs a YAML path; discard it after the processes
    # have stopped, including on exceptions and interrupts.
    with tempfile.TemporaryDirectory(prefix="wuji_optuna_") as temporary:
        options = Path(temporary)/"c3_options.yaml"
        options.write_text(options_text)
        return _run_trial(bin_dir, options, hand, url, timeout, settle_timeout)


PR_SET_PDEATHSIG = 1
try:
    _libc = ctypes.CDLL("libc.so.6")
except Exception:
    _libc = None


def _death_signal_preexec(sig=signal.SIGKILL):
    def _preexec():
        if _libc is not None:
            _libc.prctl(PR_SET_PDEATHSIG, sig)
    return _preexec


_ACTIVE_PROCESSES = set()


def _register_process(process):
    _ACTIVE_PROCESSES.add(process)


def _unregister_process(process):
    _ACTIVE_PROCESSES.discard(process)


def _cleanup_all_processes():
    for p in list(_ACTIVE_PROCESSES):
        if p.poll() is None:
            try:
                os.killpg(p.pid, signal.SIGKILL)
            except (ProcessLookupError, PermissionError):
                pass
            try:
                p.kill()
            except Exception:
                pass
            try:
                p.wait(timeout=0.1)
            except Exception:
                pass
    _ACTIVE_PROCESSES.clear()


atexit.register(_cleanup_all_processes)


def stop_processes(processes):
    handlers = {}
    if threading.current_thread() is threading.main_thread():
        for signum in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
            handlers[signum] = signal.signal(signum, signal.SIG_IGN)
    try:
        _stop_processes(processes)
    finally:
        for signum, handler in handlers.items():
            signal.signal(signum, handler)


def _stop_processes(processes):
    for _, process in reversed(processes):
        if process.poll() is None:
            try:
                os.killpg(process.pid, signal.SIGTERM)
            except (ProcessLookupError, PermissionError):
                pass
            try:
                process.terminate()
            except Exception:
                pass
    deadline = time.monotonic() + 3.0
    for _, process in reversed(processes):
        remaining = max(0.05, deadline - time.monotonic())
        try:
            process.wait(timeout=remaining)
        except subprocess.TimeoutExpired:
            try:
                os.killpg(process.pid, signal.SIGKILL)
            except (ProcessLookupError, PermissionError):
                pass
            try:
                process.kill()
            except Exception:
                pass
            process.wait()
        finally:
            _unregister_process(process)


def _run_trial(bin_dir, options, hand, url, timeout, settle_timeout):
    monitor = Monitor(url, hand)
    processes = []
    deadline = time.monotonic()+timeout
    common = [f"--hand={hand}", f"--lcm_url={url}", "--optuna_scenario"]

    def launch(name, executable, arguments=()):
        process = subprocess.Popen([str(bin_dir/executable), *common, *arguments],
                                   cwd=ROOT, stdout=subprocess.DEVNULL,
                                   stderr=subprocess.STDOUT, start_new_session=True,
                                   preexec_fn=_death_signal_preexec(signal.SIGKILL))
        _register_process(process)
        processes.append((name, process))

    def check_processes(allow_finished_sim=False):
        for name, process in processes:
            code = process.poll()
            if code is not None and not (allow_finished_sim and name == "sim" and code == 0):
                raise RuntimeError(f"{name} exited {code}")
        if time.monotonic() > deadline:
            raise TimeoutError("Trial exceeded its wall-clock timeout")

    try:
        launch("osc", "wuji_osc_controller")
        launch("sim", "wuji_sim", [f"--duration_from_c3_target={monitor.scenario['duration']}"])
        settle_deadline = time.monotonic()+settle_timeout
        while not monitor.settled():
            check_processes()
            if time.monotonic() > settle_deadline:
                raise RuntimeError("Hand and cube did not settle with live OSC feedback")
            monitor.wait()
        launch("c3", "wuji_LLM_c3_controller", [f"--c3_options_file={options}"])
        result = None
        while result is None:
            monitor.wait()
            result = monitor.result()
            if result is None:
                check_processes(allow_finished_sim=True)
        result["lcm_url"] = url
        result["process_ids"] = {name: process.pid for name, process in processes}
        return result
    finally:
        stop_processes(processes)
        monitor.close()


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--trials", type=int, default=10000)
    parser.add_argument("--hand", choices=("right", "left"), default="right")
    parser.add_argument("--output", type=Path, default=DEMO/"test/results/optuna_results")
    parser.add_argument("--study-name", default=None)
    parser.add_argument("--seed", type=int, default=0)
    parser.add_argument("--trial-timeout", type=float, default=600)
    parser.add_argument("--bin-dir", type=Path, default=ROOT/"bazel-bin/examples/wuji")
    parser.add_argument("--lcm-url", default=DEFAULT_LCM_URL,
                        help="Shared LCM bus for sim, OSC, C3, and the visualizer")
    parser.add_argument("--settle-timeout", type=float, default=15)
    args = parser.parse_args(argv)
    if args.trials <= 0 or args.trial_timeout <= 0 or args.settle_timeout <= 0:
        parser.error("Trial count and timeout must be positive")
    for binary in ("wuji_sim", "wuji_osc_controller", "wuji_LLM_c3_controller"):
        if not (args.bin_dir/binary).is_file():
            parser.error(f"Build //examples/wuji:{binary} first")
    import optuna
    optuna.logging.set_verbosity(optuna.logging.ERROR)
    args.output = args.output.resolve()
    args.bin_dir = args.bin_dir.resolve()
    args.output.mkdir(parents=True, exist_ok=True)
    logging.basicConfig(level=logging.INFO, format="%(asctime)s %(message)s")
    template = (DEMO/"parameters/sampling_c3plus_options.yaml").read_text()
    base = yaml.safe_load(template)
    fingerprint = fixed_inputs_hash(template)
    study = optuna.create_study(
        study_name=args.study_name or f"wuji_{args.hand}_yaw90",
        storage=f"sqlite:///{args.output/'study.db'}", direction="minimize", load_if_exists=True,
        sampler=optuna.samplers.TPESampler(seed=args.seed, multivariate=True),
        pruner=optuna.pruners.NopPruner())
    identity = {"fixed_inputs_sha256": fingerprint, "hand": args.hand, "duration": 20.0,
                "tuned_parameters": list(TUNABLES), "workflow": "lcm_full_hand_joint_c3_v3"}
    if study.user_attrs.get("experiment", identity) != identity:
        raise RuntimeError("Study configuration changed; use a new study name/output directory")
    study.set_user_attr("experiment", identity)
    if Path(study.study_name).name != study.study_name:
        raise ValueError("Study names must not contain path separators")

    def objective(trial):
        if fixed_inputs_hash(template) != fingerprint:
            raise FixedInputsChanged("Fixed Wuji parameters/assets changed during optimization")
        params = suggest_parameters(trial)
        options = render_options(template, apply_parameters(base, params))
        url = args.lcm_url
        trial.set_user_attr("lcm_url", url)
        try:
            result = run_trial(args.bin_dir, options, args.hand, url,
                               args.trial_timeout, args.settle_timeout)
        except (RuntimeError, subprocess.TimeoutExpired, ValueError, OSError) as error:
            trial.set_user_attr("failure", str(error))
            raise
        if fixed_inputs_hash(template) != fingerprint:
            raise FixedInputsChanged("Fixed Wuji parameters/assets changed during the trial")
        for key in ("fell", "angle_error_radians", "duration", "osc_failures", "rejected_plans",
                    "minimum_joint_limit_margin", "max_joint_speed", "max_joint_velocity_limit_ratio",
                    "fingertip_displacements", "finger_contact_peaks"):
            if key in result:
                trial.set_user_attr(key, result[key])
        return result["score"]

    handlers = {}
    def terminate(signum, frame):
        # Raising unwinds run_trial's finally block and reaps all three groups.
        raise KeyboardInterrupt("Stopping Wuji Optuna processes")

    if threading.current_thread() is threading.main_thread():
        for signum in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
            handlers[signum] = signal.signal(signum, terminate)
    try:
        study.optimize(objective, n_trials=args.trials,
                       catch=(RuntimeError, subprocess.TimeoutExpired, ValueError, OSError))
    finally:
        for signum, handler in handlers.items():
            signal.signal(signum, handler)
    if study.get_trials(states=(optuna.trial.TrialState.COMPLETE,)):
        LOG.info("Results: %s; best score %.6f rad", args.output, study.best_value)


if __name__ == "__main__":
    def interrupted(signum, frame):
        raise KeyboardInterrupt
    for signum in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
        signal.signal(signum, interrupted)
    try:
        main()
    except KeyboardInterrupt:
        for signum in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
            signal.signal(signum, signal.SIG_IGN)
        _cleanup_all_processes()
        print("\nInterrupted; trial workers stopped.", flush=True)
        raise SystemExit(130)
