#!/usr/bin/env python3
"""Query fingertip samples, supported cube subgoals, and fingertip trajectories.

For wuji_fingertip_c3_controller --llm --pd: LLMPDController repositions the
fingertips to the sample, then plays the trajectory; the fingertip OSC tracks
both with PD gains on the fingertip-sphere centers.
"""
import json
import numpy as np

from query_wuji_fingertip import (ROOT, HandModel, FINGERS, FINGERTIP_SAMPLE_FORMAT,
                                  WujiFingertipQueryMixin, check_fingertips,
                                  configure_parser as configure_fingertip_parser,
                                  fingertip_array, load_limits)
import query_LLM_pd as pd
from parameters import load_parameters

FINGERTIP_TRAJECTORY_FORMAT = FINGERTIP_SAMPLE_FORMAT + (
    ' Add "dt": 0.05 and "trajectory": exactly 100 records '
    '{"t": ..., "position": [five [x, y, z]], "velocity": [five [vx, vy, vz]]}, '
    'in meters and meters/second in finger order. t[k]=k*0.05; '
    'velocity[k]=(position[k+1]-position[k])/0.05, with five final [0, 0, 0]. '
    'The first position equals the fingertip sample. The last state at 4.95 seconds '
    'is held until 5.00 seconds.')
FINGERTIP_SPLINE_FORMAT = FINGERTIP_SAMPLE_FORMAT + (
    ' Add "knot_dt": 0.25 and "knots": exactly 20 records '
    '{"t": ..., "position": [five [x, y, z]]} in meters, in finger order, without velocities. '
    't[k]=k*0.25; the final knot at 4.75 seconds is held until 5.00 seconds. The first position '
    'equals the fingertip sample. The controller interpolates the knots with a MuJoCo MPC-style '
    'cubic spline (zero velocity at the first and last knot, interior velocity '
    '(position[k+1]-position[k-1])/0.5); the whole spline must respect the tip limits.')


def osc_tracking_details(model, kp, kd, acceleration):
    """The fingertip OSC's tip gains and, at the initial grasp posture, each
    fingertip's effective mass along each world axis and what the gains mean
    in force."""
    osc = load_parameters("osc_params_file")
    model.set_state(np.asarray(model.config["initial_q"], dtype=float))
    mass = model.plant.CalcMassMatrix(model.pc)[np.ix_(model.v_indices, model.v_indices)]
    inverse = np.linalg.inv(mass)
    # m along axis e: 1 / (e^T J M^-1 J^T e), the mass felt pushing along e.
    effective = np.array([1/np.diag(J @ inverse @ J.T) for J in model.jacobians()])
    round3 = lambda values: np.vectorize(lambda v: float(f"{v:.3g}"))(values).tolist()
    return {
        "control_rate_hz": osc["controller_frequency"],
        "tip_kp_per_s2": kp, "tip_kd_per_s": kd,
        "tip_acceleration_bound_per_axis_m_per_s2": acceleration,
        "planned_contact_force": "none: the plan carries zero force targets",
        "effective_fingertip_mass_xyz_kg (initial grasp posture)": dict(zip(FINGERS, round3(effective))),
        "fingertip_stiffness_xyz_n_per_m (mass x kp)": dict(zip(FINGERS, round3(effective*kp))),
        "largest_pd_force_xyz_n (mass x acceleration bound)":
            dict(zip(FINGERS, round3(effective*acceleration))),
    }


class WujiFingertipPDQueryController(WujiFingertipQueryMixin, pd.LLMPDQueryController):
    reasoning_trace_filename = "test/results/query_LLM_fingertip_pd_reasoning_trace.txt"
    start_event = "trajectory playback starts once every fingertip is within 0.005 m of its sample"

    def __init__(self, args):
        self.hand_model = HandModel(args.hand, with_cube=True)
        super().__init__(args)
        self.configure_fingertip_query()
        self.response_format = FINGERTIP_SPLINE_FORMAT if self.spline else FINGERTIP_TRAJECTORY_FORMAT
        osc = load_parameters("osc_params_file")
        gain = lambda value, matrix: value if value is not None else float(np.asarray(osc[matrix])[0])
        self.osc_details = osc_tracking_details(
            self.hand_model, gain(args.tip_kp, "EndEffectorKp"), gain(args.tip_kd, "EndEffectorKd"),
            args.tip_acceleration if args.tip_acceleration is not None
            else float(osc["end_effector_acceleration"]))

    def build_prompt(self, template_or_actual, actual_or_final=None, final_parsed=None):
        prompt = super().build_prompt(template_or_actual, actual_or_final, final_parsed)
        return prompt.replace("{fingertip osc tracking parameters}",
                              json.dumps(self.osc_details, indent=2))

    def parse_response(self, text, num_objects=None, prompt_type=None):
        if not text:
            return None
        parsed, data = self.parse_fingertip_proposal(text)
        self.check_trajectory_mode(data)
        if self.spline:
            try:
                flat = {"knot_dt": data["knot_dt"], "knots": [
                    {"t": knot["t"],
                     "position": fingertip_array(knot["position"], "Knot position").reshape(-1).tolist()}
                    for knot in data["knots"]]}
            except (KeyError, TypeError) as error:
                raise ValueError(FINGERTIP_SPLINE_FORMAT) from error
        else:
            try:
                records = data["trajectory"]
                if not isinstance(records, list):
                    raise TypeError("trajectory must be a list")
                flat = {"dt": data["dt"], "trajectory": [
                    {"t": record["t"],
                     "position": fingertip_array(record["position"], "Trajectory position").reshape(-1).tolist(),
                     "velocity": fingertip_array(record["velocity"], "Trajectory velocity").reshape(-1).tolist()}
                    for record in records]}
            except (KeyError, TypeError) as error:
                raise ValueError(FINGERTIP_TRAJECTORY_FORMAT) from error
        _, positions, velocities, canonical = pd.validate_end_effector_states(flat, 5)
        if not np.allclose(positions[0], np.reshape(parsed["samples_xyz"], -1), rtol=0, atol=1e-5):
            raise ValueError("The first trajectory position must match the fingertip sample within 1e-5 m")
        limits = load_limits(self.limits_file)
        lower, upper = limits["velocity"]
        if np.any(velocities < lower - 1e-8) or np.any(velocities > upper + 1e-8):
            raise ValueError(f"Fingertip trajectory velocities must stay within "
                             f"tip_velocity_limit_per_axis [{lower:g}, {upper:g}] m/s")
        # Boxes and bands are convex: the records bound each segment. Check
        # separation at segment midpoints too.
        cube = self.measured_cube()
        midpoints = (positions[1:] + positions[:-1])/2
        for k, position in enumerate(np.vstack((positions, midpoints))):
            label = (f"Trajectory record {k}" if k < len(positions)
                     else f"Trajectory segment {k - len(positions)}")
            check_fingertips(position.reshape(5, 3), limits, cube, label, clearance=False)
        parsed["end_effector_trajectory"] = canonical
        return parsed


def configure_parser(parser):
    pd.configure_parser(parser)
    configure_fingertip_parser(parser)
    parser.add_argument("--tip-kp", type=float, default=None,
                        help="The fingertip OSC's --tip_kp (default: osc_params EndEffectorKp)")
    parser.add_argument("--tip-kd", type=float, default=None,
                        help="The fingertip OSC's --tip_kd (default: osc_params EndEffectorKd)")
    parser.add_argument("--tip-acceleration", type=float, default=None,
                        help="The fingertip OSC's --tip_acceleration "
                             "(default: osc_params end_effector_acceleration)")
    parser.set_defaults(prompt_base_file=str(ROOT/"model_prompt_fingertip_pd_base.txt"),
                        prompt_update_file=str(ROOT/"model_prompt_fingertip_pd_update.txt"),
                        trajectory_json_file=str(ROOT/"test/results/first_stage_fingertip_trajectory.json"),
                        max_tokens=32768)
    for action in parser._actions:
        if action.dest == "max_tokens":
            action.help = "Maximum response tokens (Wuji fingertip PD default: 32768 for 100 five-fingertip records)"


if __name__ == "__main__":
    pd.base.main(controller_cls=WujiFingertipPDQueryController, configure_parser=configure_parser)
