#!/usr/bin/env python3

# python3 examples/trifinger_LLM/optuna_trifinger.py

"""Tune Trifinger C3 with separate sim, OSC, and controller processes over LCM."""
import argparse
import atexit
from copy import deepcopy
from contextlib import contextmanager
import ctypes
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import tempfile
import threading
import time
import numpy as np
import yaml
from model import ROOT, REPO, RobotModel, parameters, task_root, support_height

BASE_OPTIONS = task_root() / "parameters/optuna_sampling_c3plus_options.yaml"
MAIN_OPTIONS = task_root() / "parameters/sampling_c3plus_options.yaml"
OUTPUT_DIR = task_root() / "optuna_trifinger"
DEFAULT_STORAGE = f"sqlite:///{OUTPUT_DIR / 'optuna_trifinger.db'}"
DEFAULT_LCM_URL = "udpm://239.255.76.67:7667?ttl=0"
# Keep the yaw-only objective separate from earlier composite-score studies.
DEFAULT_STUDY = "trifinger_yaw_180_lcm_yaw_only"
SUBGOAL_ANGLES = {
    "yaw_180": (math.pi / 4, math.pi / 2, 3 * math.pi / 4, math.pi),
    "pivot": (math.pi / 2, math.pi),
}

# Names and integer distributions from optuna_point_hand_180_parallel_admm_defects.py.
# w_G is sampled in hundredths; yaw fixes N=5 while pivot tunes N from 3 to 6.
SEARCH_SPACE = {
    "w_G": (1, 500, 1),
    "g_lambda": (1, 100, 1),
    "g_eta": (1, 100, 1),
    "u_ratio_finger": (-200, 199, 1),
    "u_ratio_cube": (-200, 199, 1),
    "admm_iter": (3, 5, 1),
    "finger_position_weight": (1000, 50000, 1000),
    "cube_position_weight": (1000, 50000, 1000),
    "quat_weight": (1000, 10000, 500),
}
FLOAT_SEARCH_SPACE = {"rho_scale": (1.0, 10.0, 0.5)}


def search_space(task="yaw_180"):
    if task == "yaw_180":
        return SEARCH_SPACE
    return dict(SEARCH_SPACE, w_G=(1, 5000, 1), admm_iter=(3, 6, 1),
                quat_weight=(10000, 500000, 10000), N=(3, 6, 1))


def task_defaults(task):
    root = task_root(task)
    output = root / "optuna_trifinger"
    return dict(options=root / "parameters/optuna_sampling_c3plus_options.yaml",
                storage=f"sqlite:///{output / 'optuna_trifinger.db'}",
                study=DEFAULT_STUDY if task == "yaw_180" else "trifinger_pivot_lcm_orientation")


def apply_trial_parameters(params, base, task="yaw_180"):
    """Translate the reference trial into both sampling_c3 cost modes."""
    for name, (low, high, step) in search_space(task).items():
        # Older pivot studies predate N tuning; retain their evaluated baseline.
        value = params.get(name, base["N"]) if name == "N" else params[name]
        if (not isinstance(value, (int, float)) or not math.isfinite(value)
                or int(value) != value or not low <= value <= high
                or (value - low) % step):
            raise ValueError(f"Invalid {name}={value}; expected {low}..{high}, step {step}")
    options = deepcopy(base)
    if "rho_scale" in params:
        low, high, step = FLOAT_SEARCH_SPACE["rho_scale"]
        value = params["rho_scale"]
        grid_index = (value - low) / step
        if (not isinstance(value, (int, float)) or not math.isfinite(value)
                or not low <= value <= high or not math.isclose(grid_index, round(grid_index),
                                                                rel_tol=0, abs_tol=1e-9)):
            raise ValueError(f"Invalid rho_scale={value}; expected {low}..{high}, step {step}")
        options["rho_scale"] = float(value)
    ground_contacts = 8 if task == "pivot" else 4
    rays = 4 * (3 + ground_contacts)
    if (options["contact_model"] != "anitescu" or options["projection_type"] != "C3+"
            or options["resolve_contacts_to_lists"] != [[1, 1, 1, ground_contacts]]
            or options["num_friction_directions"] != 2
            or options["resolve_as_planar_contacts_list"] != [0, 0, 0, 0]):
        raise ValueError(f"Expected three finger contacts and {ground_contacts} ground contacts, four rays each")

    # The first 12 rays belong to cube/finger; the rest belong to cube/ground.
    def ratio_weights(value):
        return (1., abs(value)) if value < 0 else (value + 1, 1.)
    finger_lambda, finger_eta = ratio_weights(params["u_ratio_finger"])
    ground_lambda, ground_eta = ratio_weights(params["u_ratio_cube"])
    if task == "pivot":
        options["N"] = int(params.get("N", base["N"]))
    else:
        options["N"] = 5
    options["admm_iter"] = int(params["admm_iter"])
    options["q_quaternion_dependent_weight"] = params["quat_weight"]
    # This repo switches between pose and position costs. Apply the reference's
    # single cost configuration to both so tuning survives a cost-mode switch.
    for suffix in ("", "_position"):
        options["w_G" + suffix] = params["w_G"] / 100.
        q = options["q_vector" + suffix]
        if len(q) != 31:
            raise ValueError("Expected the 31-state Trifinger reduced model")
        q[:9] = [params["finger_position_weight"]] * 9
        q[13:15] = [params["cube_position_weight"]] * 2
        if task == "yaw_180":
            q[15:] = [1000] + [1] * 15
        for kind in ("lambda", "eta"):
            options[f"g_{kind}{suffix}_list"] = [[params[f"g_{kind}"]] * rays]
        options[f"u_lambda{suffix}_list"] = [[finger_lambda] * 12 + [ground_lambda] * (rays - 12)]
        options[f"u_eta{suffix}_list"] = [[finger_eta] * 12 + [ground_eta] * (rays - 12)]
    return options


def update_yaml_values(source, updates, destination=None):
    """Replace top-level values while retaining comments and flow-style vectors."""
    source = Path(source)
    text = source.read_text()
    nodes = {key.value: value for key, value in yaml.compose(text).value}
    replacements = []
    for name, value in updates.items():
        node = nodes[name]  # Reject unsupported fields rather than adding them.
        rendered = yaml.safe_dump(value, default_flow_style=True, width=100000,
                                  sort_keys=False).split("\n...")[0].strip()
        replacements.append((node.start_mark.index, node.end_mark.index, rendered))
    for start, end, rendered in sorted(replacements, reverse=True):
        text = text[:start] + rendered + text[end:]
    Path(destination or source).write_text(text)


def trial_options(trial, base=None, task="yaw_180"):
    if base is None:
        base = yaml.safe_load(task_defaults(task)["options"].read_text())
    params = {name: trial.suggest_int(name, low, high, step=step)
              for name, (low, high, step) in search_space(task).items()}
    params.update({name: trial.suggest_float(name, low, high, step=step)
                   for name, (low, high, step) in FLOAT_SEARCH_SPACE.items()})
    return apply_trial_parameters(params, base, task)


def quaternion_error(quaternion, target):
    quaternion = np.asarray(quaternion, dtype=float)
    target = np.asarray(target, dtype=float)
    norm = np.linalg.norm(quaternion) * np.linalg.norm(target)
    if not np.isfinite(norm) or norm < 1e-12:
        raise ValueError("Invalid object quaternion on LCM")
    return 2 * math.acos(np.clip(abs(float(quaternion @ target)) / norm, 0., 1.))


def yaw_distance_to_180(quaternion):
    """Shortest wrapped distance from world yaw to pi, in radians."""
    q = np.asarray(quaternion, dtype=float)
    norm = np.linalg.norm(q)
    if q.shape != (4,) or not np.isfinite(q).all() or not math.isfinite(norm) or norm < 1e-12:
        raise ValueError("Invalid object quaternion on LCM")
    w, x, y, z = q / norm
    yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
    return abs(math.atan2(math.sin(yaw - math.pi), math.cos(yaw - math.pi)))


class TrialMonitor:
    """Measure the episode from the sim's LCM states while all workers run."""
    def __init__(self, bus, messages, channels, duration, task="yaw_180"):
        self.task = task
        self.messages = messages
        self.model = RobotModel(task)
        self.duration = duration
        self.goal = parameters("goal_params.yaml", task)
        self.target_quat = np.asarray(self.goal["fixed_target_orientations"][0])
        self.target_position = np.asarray(self.goal["fixed_target_positions"][0])
        self.initial_cube = np.asarray(parameters("sim_params.yaml", task)["q_init_objects"][0])
        self.object = self.joints = self.tips = None
        self.object_wall = self.joints_wall = self.osc_wall = -math.inf
        self.last_fk_time = -math.inf
        self.start_time = None
        self.last_error = None
        self.max_violation = self.max_drift = self.max_tip_motion = 0.
        self.planner_updates = self.active_updates = self.tracking_messages = self.osc_commands = 0
        self.active_duration = 0.
        self.last_mode_time = None
        self.active = False
        for channel, callback in (
                (channels["object_state_channels"][0], self.on_object),
                (channels["franka_state_channel"], self.on_joints),
                (channels["sampling_c3_debug_channel"], self.on_mode),
                (channels["tracking_trajectory_actor_channel"], self.on_tracking),
                (channels["franka_input_channel"], self.on_torque)):
            subscription = bus.subscribe(channel, callback)
            subscription.set_queue_capacity(1000 if callback == self.on_object else 1)

    def on_object(self, channel, data):
        message = self.messages.lcmt_object_state.decode(data)
        if len(message.position) != 7 or len(message.velocity) != 6:
            raise ValueError("Malformed cube state on LCM")
        pose = np.asarray(message.position)
        if not np.isfinite(pose).all() or not np.isfinite(message.velocity).all():
            raise ValueError("Nonfinite cube state on LCM")
        error = quaternion_error(pose[:4], self.target_quat)
        if self.start_time is not None:
            self.max_drift = max(self.max_drift, float(np.linalg.norm(pose[4:6])))
        self.last_error = error
        self.object = message
        self.object_wall = time.monotonic()

    def on_joints(self, channel, data):
        message = self.messages.lcmt_robot_output.decode(data)
        if (len(message.position) != 9 or len(message.velocity) != 9
                or not np.isfinite(message.position).all()
                or not np.isfinite(message.velocity).all()):
            raise ValueError("Malformed or nonfinite robot state on LCM")
        self.joints = message
        self.joints_wall = time.monotonic()
        stamp = message.utime * 1e-6
        # FK at 100 Hz is sufficient for excursion metrics; the native OSC
        # still consumes robot state and publishes torques at its normal rate.
        if stamp - self.last_fk_time < .01 - 1e-9:
            return
        self.last_fk_time = stamp
        self.tips = self.model.positions(np.asarray(message.position))
        if self.start_time is not None:
            self.max_violation = max(self.max_violation, float(np.max(self.model.lower - self.tips)),
                                     float(np.max(self.tips - self.model.upper)))
            self.max_tip_motion = max(self.max_tip_motion,
                                      float(np.abs(self.tips - self.model.initial).max()))

    def on_mode(self, channel, data):
        message = self.messages.lcmt_sampling_c3_debug.decode(data)
        stamp = message.utime * 1e-6
        if self.start_time is not None:
            self.planner_updates += 1
            self.active_updates += bool(message.is_c3_mode)
            if self.last_mode_time is not None and self.active:
                self.active_duration += max(0., stamp - self.last_mode_time)
        self.active, self.last_mode_time = bool(message.is_c3_mode), stamp

    def on_tracking(self, channel, data):
        if self.start_time is not None:
            self.tracking_messages += 1

    def on_torque(self, channel, data):
        self.osc_wall = time.monotonic()
        if self.start_time is not None:
            self.osc_commands += 1

    def settled(self):
        now = time.monotonic()
        return (self.object is not None and self.joints is not None and self.tips is not None
                and now - min(self.object_wall, self.joints_wall, self.osc_wall) < .25
                and abs(self.object.utime - self.joints.utime) < 50000
                and np.max(np.linalg.norm(self.tips - self.model.initial, axis=1)) < .003
                and np.max(np.abs(self.joints.velocity)) < .02
                and np.linalg.norm(np.asarray(self.object.position[4:]) - self.initial_cube[4:]) < .005
                and np.max(np.abs(self.object.velocity)) < .02)

    def begin(self):
        self.start_time = self.object.utime * 1e-6
        self.max_drift = float(np.linalg.norm(self.object.position[4:6]))

    def metrics(self):
        if not self.active_updates or not self.tracking_messages or not self.osc_commands:
            raise RuntimeError("Trial did not receive active C3 plans and OSC commands over LCM")
        position_error = float(np.linalg.norm(np.asarray(self.object.position[4:]) - self.target_position))
        pivot = getattr(self, "task", "yaw_180") == "pivot"
        score = self.last_error if pivot else yaw_distance_to_180(self.object.position[:4])
        return dict(score=score, final_yaw_error_radians=yaw_distance_to_180(self.object.position[:4]),
                    final_angle_error=self.last_error, position_error=position_error,
                    max_workspace_violation=self.max_violation, max_xy_drift=self.max_drift,
                    max_tip_motion=self.max_tip_motion, active_updates=self.active_updates,
                    planner_updates=self.planner_updates, tracking_messages=self.tracking_messages,
                    osc_commands=self.osc_commands,
                    c3_update_hz=self.active_updates / max(self.active_duration, 1e-9))


class LcmBusInUseError(RuntimeError):
    """Another simulation or controller is already publishing trial channels."""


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


@contextmanager
def trial_interrupts(check_interrupted=None):
    """Raise interrupts in Python after native LCM/process calls return."""
    if check_interrupted is not None:
        yield check_interrupted
        check_interrupted()
        return
    requested = False
    handlers = {}
    def request_stop(signum, frame):
        nonlocal requested
        requested = True
    def check_interrupted():
        if requested:
            raise KeyboardInterrupt
    if threading.current_thread() is threading.main_thread():
        for signum in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
            handlers[signum] = signal.signal(signum, request_stop)
    try:
        yield check_interrupted
        check_interrupted()
    finally:
        for signum, handler in handlers.items():
            signal.signal(signum, handler)


def stop_processes(processes):
    # Repeated signals during wait() must not abandon workers on the shared bus.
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


def run_trial(options, binary, duration, timeout, *, osc_binary=None, controller_binary=None,
              settle_timeout=10., lcm_url=DEFAULT_LCM_URL,
              task="yaw_180", check_interrupted=None):
    import lcm
    generated = REPO / "bazel-bin/lcmtypes"
    if generated.is_dir() and str(generated) not in sys.path:
        sys.path.insert(0, str(generated))
    import dairlib as messages
    binary = Path(binary).resolve()
    osc_binary = Path(osc_binary or binary.with_name("trifinger_osc_controller")).resolve()
    controller_binary = Path(controller_binary or binary.with_name("trifinger_LLM_c3_controller")).resolve()
    for path in (binary, osc_binary, controller_binary):
        if not path.is_file():
            raise RuntimeError(f"Build the Trifinger sim, OSC, and C3 controller first: missing {path}")
    deadline = time.monotonic() + timeout
    with tempfile.TemporaryDirectory(prefix="trifinger_optuna_") as temporary, \
            trial_interrupts(check_interrupted) as check_interrupted:
        directory = Path(temporary)
        def write(name, value):
            path = directory / name
            path.write_text(yaml.safe_dump(value, sort_keys=False))
            return path
        options_file = write("options.yaml", options)
        channels = parameters("lcm_channels_simulation.yaml", task)
        channels_file = write("channels.yaml", channels)
        sim = parameters("sim_params.yaml", task)
        sim.update(realtime_rate=1., visualize_drake_sim=False)
        sim_file = write("sim.yaml", sim)
        controller = parameters("sampling_c3_controller_params.yaml", task)
        controller.update(sampling_c3_options_file=str(options_file), sim_params_file=str(sim_file),
                          lcm_channels_simulation_file=str(channels_file),
                          lcm_channels_hardware_file=str(channels_file))
        controller_file = write("controller.yaml", controller)
        bus = lcm.LCM(lcm_url)
        monitor = TrialMonitor(bus, messages, channels, duration, task)
        def handle_messages():
            check_interrupted()
            try:
                bus.handle_timeout(10)
            except OSError:
                # LCM reports EINTR as OSError. Deliver the recorded interrupt
                # here instead of raising asynchronously inside the extension.
                check_interrupted()
                raise
            check_interrupted()
        # Old workers can survive a killed tuner. Mixing their clocks and
        # torques with a fresh simulation prevents settling and corrupts scores.
        probe_deadline = time.monotonic() + .25
        while time.monotonic() < probe_deadline:
            handle_messages()
            if monitor.object is not None or monitor.joints is not None or math.isfinite(monitor.osc_wall):
                raise LcmBusInUseError(
                    f"{task} state/torque publishers are already active on {lcm_url}. "
                    "Stop the existing sim/controllers, or select a separate --lcm-url "
                    "and use that URL for the visualizer too.")
        processes = []
        def launch(name, path, args=()):
            check_interrupted()
            process = subprocess.Popen(
                [str(path), f"--task={task}", f"--lcm_url={lcm_url}", f"--controller_parameters={controller_file}", *args],
                cwd=REPO, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
                start_new_session=True, preexec_fn=_death_signal_preexec(signal.SIGKILL))
            _register_process(process)
            processes.append((name, process))
            check_interrupted()
        def check_timeout():
            if time.monotonic() >= deadline:
                raise RuntimeError(f"LCM trial exceeded {timeout:g} seconds of wall time")
        def poll():
            check_timeout()
            for name, process in processes:
                if process.poll() is not None:
                    raise RuntimeError(f"{name} exited with code {process.returncode}")
            handle_messages()
            check_timeout()
        try:
            launch("osc", osc_binary)
            launch("sim", binary, ["--realtime_rate=1"])
            settle_deadline = min(deadline, time.monotonic() + settle_timeout)
            settled_since = None
            while True:
                poll()
                stamp = monitor.object.utime * 1e-6 if monitor.object else 0.
                if monitor.settled():
                    if settled_since is None:
                        settled_since = stamp
                    if stamp - settled_since >= .25:
                        break
                else:
                    settled_since = None
                if time.monotonic() >= settle_deadline:
                    check_timeout()
                    raise RuntimeError("Sim and OSC did not settle before controller startup")
            launch("c3", controller_binary)
            monitor.begin()
            start_wall = time.monotonic()
            stage, next_publish = 1, -math.inf
            samples = np.asarray(parameters("sampling_params.yaml", task)["fixed_sample_locations"]).reshape(9)
            goal = np.zeros(31)
            goal[:9] = monitor.model.initial.reshape(9)
            if task == "pivot":
                goal[:9] = samples
            goal[13:16] = monitor.target_position
            def publish(channel, values):
                message = messages.lcmt_c3_state()
                message.utime = monitor.object.utime
                message.num_states = len(values)
                message.state = list(values)
                message.state_names = [f"x{i}" for i in range(len(values))]
                bus.publish(channel, message.encode())
            while monitor.object.utime * 1e-6 - monitor.start_time < duration:
                poll()
                goal[9:16] = stage_pose(task, stage, monitor.target_position)
                if (stage < len(SUBGOAL_ANGLES[task])
                        and quaternion_error(monitor.object.position[:4], goal[9:13]) < .12):
                    stage += 1
                    goal[9:16] = stage_pose(task, stage, monitor.target_position)
                    next_publish = -math.inf
                # Repeat proposals to survive UDP loss and controller startup.
                # Identical samples leave an active C3 attempt undisturbed.
                if time.monotonic() >= next_publish:
                    publish(channels["LLM_subgoal"], goal)
                    publish(channels["LLM_sample"], samples)
                    next_publish = time.monotonic() + .05
                if time.monotonic() - min(monitor.object_wall, monitor.joints_wall, monitor.osc_wall) > 2:
                    raise RuntimeError("Lost sim/OSC state or torque messages on LCM")
            metrics = monitor.metrics()
            metrics.update(wall_seconds=time.monotonic() - start_wall, stage=stage)
            if not all(math.isfinite(value) for value in metrics.values()):
                raise ValueError("LCM trial returned nonfinite metrics")
            return metrics
        finally:
            stop_processes(processes)


def stage_pose(task, stage, target_position):
    angle = SUBGOAL_ANGLES[task][stage - 1]
    q = [math.cos(angle / 2), 0, 0, math.sin(angle / 2)]
    position = np.array(target_position, dtype=float)
    if task == "pivot":
        q = [math.cos(angle / 2), math.sin(angle / 2), 0, 0]
        position[2] = support_height(q)
    return np.r_[q, position]


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--task", choices=("yaw_180", "pivot"), default="yaw_180")
    parser.add_argument("--trials", type=int, default=10000)
    parser.add_argument("--duration", type=float, default=20.)
    parser.add_argument("--timeout", type=float, default=300.)
    parser.add_argument("--settle-timeout", type=float, default=10.)
    parser.add_argument("--lcm-url", default=DEFAULT_LCM_URL,
                        help="Shared LCM URL for the trial processes and visualizer")
    parser.add_argument("--seed", type=int, default=0)
    parser.add_argument("--storage", default=DEFAULT_STORAGE)
    parser.add_argument("--study", default=DEFAULT_STUDY)
    parser.add_argument("--options", type=Path, default=BASE_OPTIONS,
                        help="Complete, separate C3 parameter template used only for tuning")
    parser.add_argument("--binary", type=Path, default=REPO / "bazel-bin/examples/trifinger_LLM/trifinger_sim")
    parser.add_argument("--osc-binary", type=Path,
                        default=REPO / "bazel-bin/examples/trifinger_LLM/trifinger_osc_controller")
    parser.add_argument("--controller-binary", type=Path,
                        default=REPO / "bazel-bin/examples/trifinger_LLM/trifinger_LLM_c3_controller")
    selected, _ = parser.parse_known_args(argv)
    parser.set_defaults(**task_defaults(selected.task))
    args = parser.parse_args(argv)
    if min(args.duration, args.timeout, args.settle_timeout, args.trials) <= 0:
        parser.error("duration, timeout, settle-timeout and trials must be positive")
    for binary in (args.binary, args.osc_binary, args.controller_binary):
        if not binary.is_file():
            parser.error(f"Build the Trifinger sim, OSC, and C3 controller first: missing {binary}")
    base = yaml.safe_load(args.options.read_text())
    # Preserve the current live final augmented cost settings in every trial.
    live = parameters("sampling_c3plus_options.yaml", args.task)
    for name in ("final_augmented_cost_contact_scaling", "final_augmented_cost_contact_indices"):
        base[name] = live[name]
    import optuna
    optuna.logging.set_verbosity(optuna.logging.ERROR)
    from sqlalchemy.engine import make_url
    database = make_url(args.storage)
    if database.get_backend_name() != "sqlite" or database.database in (None, "", ":memory:"):
        parser.error("--storage must select a persistent SQLite database")
    database_path = Path(database.database).expanduser().resolve()
    database_path.parent.mkdir(parents=True, exist_ok=True)
    args.storage = database.set(database=str(database_path)).render_as_string(hide_password=False)
    study = optuna.create_study(study_name=args.study, storage=args.storage, direction="minimize",
                                load_if_exists=True, sampler=optuna.samplers.TPESampler(seed=args.seed))
    print(f"Tuning {args.task}: {args.trials} trials, {args.duration:g}s per rollout; "
          f"LCM {args.lcm_url}", flush=True)
    def objective(trial):
        check_interrupted()
        print(f"Trial {trial.number}: starting sim/OSC, waiting for settling", flush=True)
        options = trial_options(trial, base, args.task)
        trial.set_user_attr("options", options)
        try:
            metrics = run_trial(options, args.binary, args.duration, args.timeout,
                                osc_binary=args.osc_binary, controller_binary=args.controller_binary,
                                settle_timeout=args.settle_timeout, lcm_url=args.lcm_url, task=args.task,
                                check_interrupted=check_interrupted)
        except LcmBusInUseError as error:
            trial.set_user_attr("failure", str(error))
            raise
        except (RuntimeError, subprocess.TimeoutExpired, ValueError) as error:
            trial.set_user_attr("failure", str(error))
            print(f"Trial {trial.number}: pruned: {error}", flush=True)
            raise optuna.TrialPruned(str(error))
        trial.set_user_attr("metrics", metrics)
        print(f"Trial {trial.number}: score {metrics['score']:g}", flush=True)
        return metrics["score"]
    try:
        # Keep the cooperative handler installed through Optuna's SQLite
        # finalization too; repeated signals must not interrupt its transaction.
        with trial_interrupts() as check_interrupted:
            study.optimize(objective, n_trials=args.trials)
    except LcmBusInUseError as error:
        raise SystemExit(str(error)) from None
    complete = study.get_trials(states=(optuna.trial.TrialState.COMPLETE,))
    if not complete:
        raise SystemExit("No completed rollouts; inspect trial failure attributes")
    print(f"Best score {study.best_value:g}; study saved to {args.storage}")


if __name__ == "__main__":
    def interrupted(signum, frame):
        raise KeyboardInterrupt
    for signum in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
        signal.signal(signum, interrupted)
    try:
        main()
    except KeyboardInterrupt:
        # Keep repeated signals from interrupting interpreter shutdown after
        # the trial and Optuna have already finished their cleanup.
        for signum in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
            signal.signal(signum, signal.SIG_IGN)
        _cleanup_all_processes()
        print("\nInterrupted; trial workers stopped.", flush=True)
        raise SystemExit(130)
