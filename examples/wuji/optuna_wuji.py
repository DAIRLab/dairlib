#!/usr/bin/env python3
"""Tune eleven C3 costs for the native Wuji 20-second yaw MPC experiment.

References:
  DAIRLab/dairlib eric/iC3_tracking: examples/iC3/plate/optuna_franka_plate.py
  cuie23/iC3 MS-iC3: optuna_point_hand_pivot_pruning.py
The signed U-ratio conversion is intentionally identical to the latter.
"""
import argparse
import copy
import csv
import hashlib
import json
import logging
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import threading
import time

import yaml

ROOT = Path(__file__).resolve().parents[2]
DEMO = ROOT / "examples/wuji"
TUNABLES = (
    "w_G", "w_R", "ee_position_cost", "cube_quaternion_cost",
    "cube_position_cost", "ee_velocity_cost", "cube_velocity_cost",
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
        "ee_position_cost": trial.suggest_int("ee_position_cost", 100, 5000, step=100),
        "cube_quaternion_cost": trial.suggest_int("cube_quaternion_cost", 10000, 1000000, step=10000),
        "cube_position_cost": trial.suggest_int("cube_position_cost", 100, 10000, step=100),
        "ee_velocity_cost": trial.suggest_float("ee_velocity_cost", .01, 100, log=True),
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
    if base["resolve_contacts_to_lists"] != [[5, 4]]:
        raise ValueError("Expected five fingertip/cube and four cube/palm contacts")
    if base["num_friction_directions"] != 2 or base["resolve_as_planar_contacts_list"] != [0, 0]:
        raise ValueError("Expected four friction rays per spatial contact")
    result = copy.deepcopy(base)
    result["w_G"], result["w_R"] = params["w_G"], params["w_R"]
    q = result["q_vector"]
    if len(q) != 43:
        raise ValueError("Expected [15 EE q, 7 cube q, 15 EE v, 6 cube v]")
    q[:15] = [params["ee_position_cost"]]*15
    q[15:19] = [params["cube_quaternion_cost"]]*4
    q[19:22] = [params["cube_position_cost"]]*3
    q[22:37] = [params["ee_velocity_cost"]]*15
    q[37:43] = [params["cube_velocity_cost"]]*6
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
                if len(row) not in (9, 36):
                    raise ValueError(f"Unexpected contact cost dimension: {name}")
                rays = len(row)//9
                row[:] = [finger[index]]*(5*rays)+[ground[index]]*(4*rays)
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


def atomic_json(path, value):
    path = Path(path)
    temporary = path.with_suffix(path.suffix+".tmp")
    temporary.write_text(json.dumps(value, indent=2, allow_nan=False)+"\n")
    temporary.replace(path)


class FixedInputsChanged(Exception):
    """Abort the study instead of mixing experiments with different physics."""


class Monitor:
    """Record actual native LCM object states and all five OSC tip tasks."""
    def __init__(self, url, directory):
        sys.path.insert(0, str(ROOT / "bazel-bin/lcmtypes"))
        import lcm
        from dairlib import lcmt_object_state, lcmt_osc_output
        self.bus = lcm.LCM(url)
        self.stop_event = threading.Event()
        self.object_file = (directory/"object_states.csv").open("w")
        self.osc_file = (directory/"osc_tracking.csv").open("w")
        self.objects, self.osc = csv.writer(self.object_file), csv.writer(self.osc_file)
        self.objects.writerow(["utime", "qw", "qx", "qy", "qz", "x", "y", "z"])
        self.osc.writerow(["utime", "task", "error_x", "error_y", "error_z"])
        self.object_count, self.osc_count = 0, 0
        self.error = None
        manifest = yaml.safe_load((DEMO/"parameters/sampling_c3_controller_params.yaml").read_text())
        channels = yaml.safe_load((ROOT/manifest["lcm_channels_simulation_file"]).read_text())
        self.bus.subscribe(channels["object_state_channels"][0],
                           lambda _, data: self.on_object(lcmt_object_state.decode(data)))
        self.bus.subscribe(channels["osc_debug_channel"],
                           lambda _, data: self.on_osc(lcmt_osc_output.decode(data)))
        self.thread = threading.Thread(target=self.spin, daemon=True)
        self.thread.start()

    def on_object(self, msg):
        if msg.num_positions != 7:
            raise ValueError("Malformed native cube state")
        self.objects.writerow([msg.utime, *msg.position])
        self.object_count += 1

    def on_osc(self, msg):
        tips = [task for task in msg.tracking_data if task.name.endswith("_position")]
        if len(tips) != 5:
            raise ValueError("OSC must publish five fingertip tracking tasks")
        for task in tips:
            self.osc.writerow([msg.utime, task.name, *task.error_y])
        self.osc_count += 1

    def spin(self):
        try:
            while not self.stop_event.is_set():
                self.bus.handle_timeout(50)
        except Exception as error:
            self.error = error

    def close(self):
        self.stop_event.set()
        self.thread.join(timeout=2)
        self.object_file.close()
        self.osc_file.close()


def fixed_inputs_hash(template):
    digest = hashlib.sha256(template.encode())
    files = sorted((DEMO/"parameters").glob("*"))+sorted((DEMO/"urdf").rglob("*"))
    files.append(DEMO/"optuna_scenario.yaml")
    for path in files:
        if path.is_file():
            digest.update(str(path.relative_to(DEMO)).encode())
            digest.update(path.read_bytes())
    return digest.hexdigest()


def run_trial(executable, directory, options_text, hand, url, timeout):
    directory.mkdir(parents=True, exist_ok=False)
    options = directory/"c3_options.yaml"
    options.write_text(options_text)
    result_path = directory/"result.json"
    command = [str(executable), f"--hand={hand}", f"--lcm_url={url}",
               f"--c3_options_file={options}", f"--result_file={result_path}"]
    monitor = Monitor(url, directory)
    process = None
    try:
        with (directory/"process.log").open("w") as log:
            process = subprocess.Popen(command, cwd=ROOT, stdout=log, stderr=subprocess.STDOUT,
                                       start_new_session=True)
            process.wait(timeout=timeout)
        # Drain final datagrams before closing the recorder.
        time.sleep(.1)
        if process.returncode:
            raise RuntimeError(f"Native rollout exited {process.returncode}; see {directory/'process.log'}")
        if not result_path.is_file():
            raise RuntimeError("Native rollout did not write its final metric")
        result = json.loads(result_path.read_text())
        if monitor.error:
            raise RuntimeError("LCM recording failed") from monitor.error
        if monitor.object_count == 0 or monitor.osc_count == 0:
            raise RuntimeError("Native rollout did not publish object and OSC tracking data")
        angle = quaternion_error(result["goal_quaternion"], result["final_quaternion"])
        if not result["fell"] and abs(result["duration"]-20.0) > 1e-6:
            raise RuntimeError("Successful trials must run exactly 20 simulated seconds")
        score = angle+(result["fall_penalty"] if result["fell"] else 0)
        result.update(angle_error_radians=angle, score=score,
                      lcm_object_messages=monitor.object_count, lcm_osc_messages=monitor.osc_count)
        atomic_json(result_path, result)
        return result
    finally:
        if process is not None and process.poll() is None:
            os.killpg(process.pid, signal.SIGTERM)
            try:
                process.wait(timeout=3)
            except subprocess.TimeoutExpired:
                os.killpg(process.pid, signal.SIGKILL)
                process.wait()
        monitor.close()


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--trials", type=int, default=100)
    parser.add_argument("--hand", choices=("right", "left"), default="right")
    parser.add_argument("--output", type=Path, default=DEMO/"optuna_results")
    parser.add_argument("--study-name", default=None)
    parser.add_argument("--seed", type=int, default=0)
    parser.add_argument("--trial-timeout", type=float, default=600)
    parser.add_argument("--executable", type=Path, default=ROOT/"bazel-bin/examples/wuji/wuji_optuna_rollout")
    args = parser.parse_args(argv)
    if args.trials <= 0 or args.trial_timeout <= 0:
        parser.error("Trial count and timeout must be positive")
    if not args.executable.is_file():
        parser.error("Build //examples/wuji:wuji_optuna_rollout first")
    import optuna
    args.output = args.output.resolve()
    args.executable = args.executable.resolve()
    args.output.mkdir(parents=True, exist_ok=True)
    logging.basicConfig(level=logging.INFO, format="%(asctime)s %(message)s",
                        handlers=[logging.StreamHandler(), logging.FileHandler(args.output/"study.log")])
    template = (DEMO/"parameters/sampling_c3plus_options.yaml").read_text()
    base = yaml.safe_load(template)
    fingerprint = fixed_inputs_hash(template)
    study = optuna.create_study(
        study_name=args.study_name or f"wuji_{args.hand}_yaw90",
        storage=f"sqlite:///{args.output/'study.db'}", direction="minimize", load_if_exists=True,
        sampler=optuna.samplers.TPESampler(seed=args.seed, multivariate=True),
        pruner=optuna.pruners.NopPruner())
    identity = {"fixed_inputs_sha256": fingerprint, "hand": args.hand, "duration": 20.0,
                "tuned_parameters": list(TUNABLES)}
    if study.user_attrs.get("experiment", identity) != identity:
        raise RuntimeError("Study configuration changed; use a new study name/output directory")
    study.set_user_attr("experiment", identity)
    if Path(study.study_name).name != study.study_name:
        raise ValueError("Study names must not contain path separators")
    artifacts = args.output/study.study_name
    artifacts.mkdir(parents=True, exist_ok=True)
    (artifacts/"baseline_c3_options.yaml").write_text(template)

    def objective(trial):
        if fixed_inputs_hash(template) != fingerprint:
            raise FixedInputsChanged("Fixed Wuji parameters/assets changed during optimization")
        params = suggest_parameters(trial)
        options = render_options(template, apply_parameters(base, params))
        directory = artifacts/f"trial_{trial.number:06d}"
        # A different multicast port for each trial prevents stale cross-trial messages.
        url = f"udpm://239.255.76.67:{20000+(os.getpid()+trial.number)%40000}?ttl=0"
        trial.set_user_attr("artifacts", str(directory))
        trial.set_user_attr("lcm_url", url)
        try:
            result = run_trial(args.executable, directory, options, args.hand, url, args.trial_timeout)
        except (RuntimeError, subprocess.TimeoutExpired, ValueError, OSError) as error:
            trial.set_user_attr("failure", str(error))
            LOG.error("Trial %s failed: %s; artifacts: %s", trial.number, error, directory)
            raise
        if fixed_inputs_hash(template) != fingerprint:
            raise FixedInputsChanged("Fixed Wuji parameters/assets changed during the trial")
        for key in ("fell", "angle_error_radians", "duration", "osc_failures", "rejected_plans"):
            trial.set_user_attr(key, result[key])
        LOG.info("Trial %s score=%.6f rad fell=%s parameters=%s", trial.number,
                 result["score"], result["fell"], params)
        return result["score"]

    def log_best(study, trial):
        with (artifacts/"trials.csv").open("w") as stream:
            writer = csv.writer(stream)
            writer.writerow(["trial", "state", "score", *TUNABLES])
            for item in study.trials:
                writer.writerow([item.number, item.state.name, item.value,
                                 *(item.params.get(key) for key in TUNABLES)])
        completed = study.get_trials(states=(optuna.trial.TrialState.COMPLETE,))
        if not completed:
            return
        best = study.best_trial
        payload = {"trial": best.number, "score": best.value,
                   "parameters": best.params, "attributes": best.user_attrs, "experiment": identity}
        atomic_json(artifacts/"best_params.json", payload)
        best_options = Path(best.user_attrs["artifacts"])/"c3_options.yaml"
        (artifacts/"best_c3_options.yaml").write_text(best_options.read_text())
        LOG.info("Best trial %s score=%.6f parameters=%s", best.number, best.value, best.params)

    study.optimize(objective, n_trials=args.trials, callbacks=[log_best],
                   catch=(RuntimeError, subprocess.TimeoutExpired, ValueError, OSError))
    if study.get_trials(states=(optuna.trial.TrialState.COMPLETE,)):
        LOG.info("Results: %s; best score %.6f rad", args.output, study.best_value)


if __name__ == "__main__":
    main()
