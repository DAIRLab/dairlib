"""Load the sampling_c3-style Wuji parameter files without silent defaults."""
from pathlib import Path
import json
import numpy as np
import yaml

ROOT = Path(__file__).resolve().parent


def read_yaml(path):
    path = Path(path)
    if not path.is_absolute():
        path = ROOT.parents[1] / path
    with path.open() as stream:
        result = yaml.safe_load(stream)
    if not isinstance(result, dict):
        raise ValueError(f"Expected a parameter mapping: {path}")
    return result


# The object/scene task folder (examples/wuji/<object>/<scene>/, e.g.
# "jack/palm_up"; wuji_task.h), or None for the legacy parameters/ setups.
_TASK = None


def use_task(task):
    """Read every parameter file from the task folder from now on."""
    global _TASK
    if task:
        params = read_yaml(ROOT / task / "parameters/task_params.yaml")
        if f"{params['object']}/{params['scene']}" != task:
            raise ValueError(f"task_params.yaml of {task} names {params['object']}/{params['scene']}")
    _TASK = task or None


def current_task():
    return _TASK


def parameter_root():
    return ROOT / _TASK / "parameters" if _TASK else ROOT / "parameters"


def task_params():
    """The task folder's task_params.yaml (object, scene, hand pose, ...);
    the legacy setups: the palm-up cube."""
    if not _TASK:
        return {"object": "cube", "scene": "palm_up"}
    return read_yaml(parameter_root() / "task_params.yaml")


def controller_params():
    return read_yaml(parameter_root() / "sampling_c3_controller_params.yaml")


def load_parameters(field):
    return read_yaml(controller_params()[field])


def channels():
    return load_parameters("lcm_channels_simulation_file")


def load_sim_parameters():
    params = load_parameters("sim_params_file")
    for name in ("wuji_publish_rate", "object_publish_rate", "dt", "command_timeout",
                 "standby_joint_kp", "standby_joint_kd", "standby_joint_acceleration"):
        if not np.isfinite(params[name]) or params[name] <= 0:
            raise ValueError(f"{name} must be positive and finite")
    for name in ("actuator_delay", "realtime_rate"):
        if not np.isfinite(params[name]) or params[name] < 0:
            raise ValueError(f"{name} must be finite and nonnegative")
    fastest = max(params["wuji_publish_rate"], params["object_publish_rate"])
    for rate in (fastest, params["wuji_publish_rate"], params["object_publish_rate"]):
        if not np.isclose(1/(rate*params["dt"]), round(1/(rate*params["dt"]))):
            raise ValueError("Simulation output periods must be integer multiples of dt")
        if not np.isclose(fastest/rate, round(fastest/rate)):
            raise ValueError("Simulation publish rates must divide the fastest publish rate")
    if len(params["object_models"]) != 1 or len(params["q_init_objects"]) != 1:
        raise ValueError("Wuji requires exactly one object model and initial pose")
    cube = np.asarray(params["q_init_objects"][0])
    if cube.shape != (7,) or not np.isfinite(cube).all() or not np.isclose(np.linalg.norm(cube[:4]), 1):
        raise ValueError("Initial cube pose requires a normalized WXYZ quaternion and XYZ position")
    return params


def matrix(values, size, name):
    values = np.asarray(values, dtype=float)
    if values.size != size*size or not np.isfinite(values).all():
        raise ValueError(f"{name} requires a finite {size} by {size} matrix")
    result = values.reshape(size, size)
    if not np.allclose(result, result.T) or np.linalg.eigvalsh(result).min() < 0:
        raise ValueError(f"{name} must be symmetric positive semidefinite")
    return result


def diagonal(values, size, name):
    values = np.asarray(values, dtype=float)
    if values.shape != (size,) or not np.isfinite(values).all() or np.any(values < 0):
        raise ValueError(f"{name} requires {size} finite nonnegative values")
    return np.diag(values)


def load_osc_parameters():
    gains = load_parameters("osc_params_file")
    # Exactly the fields some Wuji controller or query reads (OscParams in
    # wuji_utils.h, plus the LLM queries' Python-only keys).
    vectors = {"JointSpaceKp", "JointSpaceKd", "W_posture", "W_reposition", "joint_pd_kp", "joint_pd_kd"}
    positive = {
        "controller_frequency", "joint_acceleration", "joint_velocity", "joint_limit_horizon",
        "reposition_joint_speed", "flatten_tolerance", "settled_joint_velocity", "max_plan_age",
        "end_effector_acceleration",
    }
    nonnegative = {"joint_pd_damping_limit", "joint_pd_reference_speed", "w_elbow", "elbow_kp", "elbow_kd"}
    other = {"publish_debug_info", "force_tracking", "non_tip_clearance", "contact_torque_compensation",
             "enforce_acceleration_constraints", "EndEffectorW", "EndEffectorKp", "EndEffectorKd",
             "LambdaEndEffectorW", "W_accel", "W_input_reg", "w_input", "w_input_reg", "w_accel"}
    expected = vectors | positive | nonnegative | other
    missing, unknown = expected - gains.keys(), gains.keys() - expected
    if missing or unknown:
        raise ValueError(f"OSC parameters: missing={sorted(missing)}, unknown={sorted(unknown)}")
    if not 0 <= gains["contact_torque_compensation"] < 1:
        raise ValueError("contact_torque_compensation must lie in [0, 1)")
    for name in ("EndEffectorW", "EndEffectorKp", "EndEffectorKd", "LambdaEndEffectorW"):
        matrix(gains[name], 3, name)
    for name in ("W_accel", "W_input_reg"):
        diagonal(gains[name], 20, name)
    for name in ("w_input", "w_input_reg", "w_accel"):
        if not np.isfinite(gains[name]) or gains[name] < 0:
            raise ValueError(f"{name} must be finite and nonnegative")
    for name in vectors:
        diagonal(gains[name], 20, name)
    for name in positive:
        if not np.isfinite(gains[name]) or gains[name] <= 0:
            raise ValueError(f"{name} must be positive and finite")
    for name in nonnegative:
        if not np.isfinite(gains[name]) or gains[name] < 0:
            raise ValueError(f"{name} must be finite and nonnegative")
    return gains


def hand_configuration(hand):
    if hand not in ("right", "left"):
        raise ValueError("hand must be right or left")
    config = json.loads((ROOT / "calibration" / f"{hand}_kinematics.json").read_text())
    sim = load_sim_parameters()
    config["initial_q"] = sim["q_init_wuji"] if hand == "right" else sim["q_init_wuji_left"]
    cube = list(sim["q_init_objects"][0])
    if hand == "left":
        cube[4] *= -1  # Mirror the right-hand initial center in world X.
    config["cube_position"] = cube[4:]
    config["initial_cube_pose"] = cube
    lower, upper, q = (np.asarray(config[name]) for name in ("joint_lower", "joint_upper", "initial_q"))
    if q.shape != (20,) or not np.isfinite(q).all() or np.any(q < lower) or np.any(q > upper):
        raise ValueError("Initial Wuji joints must lie inside all twenty URDF limits")
    return config
