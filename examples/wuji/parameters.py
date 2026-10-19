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


def controller_params():
    return read_yaml(ROOT / "parameters/sampling_c3_controller_params.yaml")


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
        raise ValueError("Wuji requires exactly one cube model and initial pose")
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
    # Every field in OSCGains and SamplingC3OSCParams is explicit in the YAML.
    shared = {
        "controller_frequency", "w_input", "w_input_reg", "w_accel", "w_lambda",
        "w_soft_constraint", "impact_threshold", "impact_tau", "mu", "W_accel",
        "W_input_reg", "W_lambda_c_reg", "W_lambda_h_reg", "neutral_position",
        "teleop_neutral_position", "x_scale", "y_scale", "z_scale",
        "end_effector_acceleration", "track_end_effector_orientation",
        "cancel_gravity_compensation", "enforce_acceleration_constraints", "publish_debug_info",
        "w_elbow", "elbow_kp", "elbow_kd", "EndEffectorW", "EndEffectorKp", "EndEffectorKd",
        "EndEffectorRotW", "EndEffectorRotKp", "EndEffectorRotKd", "LambdaEndEffectorW",
    }
    extra = {
        "JointSpaceKp", "JointSpaceKd", "W_posture", "W_reposition", "joint_acceleration",
        "joint_velocity", "joint_limit_horizon", "reference_update_period", "reposition_joint_speed",
        "reposition_tip_speed", "flatten_tolerance", "approach_joint_tolerance",
        "settled_joint_velocity", "target_tolerance", "non_tip_clearance",
        "collision_influence_distance", "collision_kp", "collision_kd", "collision_slack_weight", "force_contact_distance",
        "force_limit", "force_tracking", "max_plan_age", "transition_duration", "force_admittance", "max_force_offset", "contact_approach_speed",
    }
    missing, unknown = (shared | extra) - gains.keys(), gains.keys() - (shared | extra)
    if missing or unknown:
        raise ValueError(f"OSC parameters: missing={sorted(missing)}, unknown={sorted(unknown)}")
    # Inapplicable shared features remain explicitly disabled, rather than ignored.
    disabled = ("w_soft_constraint", "w_lambda", "impact_threshold", "impact_tau",
                "teleop_neutral_position", "x_scale", "y_scale", "z_scale", "w_elbow",
                "elbow_kp", "elbow_kd", "track_end_effector_orientation", "cancel_gravity_compensation")
    if any(gains[name] != 0 for name in disabled) or any(gains[name] for name in (
            "W_lambda_c_reg", "W_lambda_h_reg", "neutral_position")):
        raise ValueError("Wuji has no teleop, orientation, elbow, holonomic, or impact task")
    for name in ("EndEffectorRotW", "EndEffectorRotKp", "EndEffectorRotKd"):
        if np.any(matrix(gains[name], 3, name)):
            raise ValueError("Wuji sphere actors do not track orientation")
    for name in ("EndEffectorW", "EndEffectorKp", "EndEffectorKd", "LambdaEndEffectorW"):
        matrix(gains[name], 3, name)
    for name in ("W_accel", "W_input_reg", "JointSpaceKp", "JointSpaceKd", "W_posture", "W_reposition"):
        diagonal(gains[name], 20, name)
    positive = extra - {"force_tracking", "JointSpaceKp", "JointSpaceKd", "W_posture", "W_reposition"}
    for name in positive | {"controller_frequency", "end_effector_acceleration", "mu"}:
        if not np.isfinite(gains[name]) or gains[name] <= 0:
            raise ValueError(f"{name} must be positive and finite")
    for name in ("w_input", "w_input_reg", "w_accel"):
        if not np.isfinite(gains[name]) or gains[name] < 0:
            raise ValueError(f"{name} must be finite and nonnegative")
    return gains


def hand_configuration(hand):
    if hand not in ("right", "left"):
        raise ValueError("hand must be right or left")
    config = json.loads((ROOT / "parameters" / f"{hand}_kinematics.json").read_text())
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
