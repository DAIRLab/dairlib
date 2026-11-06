#!/usr/bin/env python3
# Usage:
#   python3 examples/trifinger_LLM/write_yaml_optuna_trifinger.py --trial 42
#   python3 examples/trifinger_LLM/write_yaml_optuna_trifinger.py --best
"""Apply a completed Optuna trial to the live Trifinger C3 parameter YAML."""
import argparse
from pathlib import Path

import yaml

from optuna_trifinger import (
    BASE_OPTIONS, DEFAULT_STORAGE, DEFAULT_STUDY, MAIN_OPTIONS,
    apply_trial_parameters, update_yaml_values,
    task_defaults,
)
from model import task_root

# Only C3 tuning and its fixed reference baseline are exported. Keep the live
# workspace/velocity/force bounds, geometry, and final augmented scaling.
EXPORT_KEYS = {
    "N", "admm_iter", "rho_scale", "gamma", "penalize_input_change",
    "warm_start", "scale_lcs", "end_on_qp_step", "delta_option", "num_threads",
    "planning_dt_pose", "planning_dt_position", "use_quaternion_dependent_cost",
    "q_quaternion_dependent_weight", "q_quaternion_dependent_regularizer_fraction",
}
for suffix in ("", "_position"):
    EXPORT_KEYS.update(name + suffix for name in (
        "w_Q", "w_R", "w_G", "w_U", "q_vector", "r_vector", "g_x", "g_u", "u_x", "u_u"))
    EXPORT_KEYS.update(f"{name}{suffix}_list" for name in (
        "g_lambda", "g_eta", "u_lambda", "u_eta"))


def export_trial(trial, output=MAIN_OPTIONS, main_options=MAIN_OPTIONS,
                 base_options=BASE_OPTIONS, task="yaw_180"):
    # Stored complete options retain fixed settings from the evaluated trial.
    # The fallback also accepts trials from the linked reference study, whose
    # additional MS-iC3 parameters are intentionally ignored.
    base = trial.user_attrs.get("options")
    if base is None:
        base = yaml.safe_load(Path(base_options).read_text())
    options = apply_trial_parameters(trial.params, base, task)
    update_yaml_values(main_options, {key: options[key] for key in EXPORT_KEYS}, output)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--task", choices=("yaw_180", "pivot"), default="yaw_180")
    parser.add_argument("--storage", default=DEFAULT_STORAGE)
    parser.add_argument("--study", default=DEFAULT_STUDY)
    selection = parser.add_mutually_exclusive_group(required=True)
    selection.add_argument("--trial", type=int, help="Optuna trial number, not database trial ID")
    selection.add_argument("--best", action="store_true", help="Use the best completed trial")
    parser.add_argument("--output", type=Path, default=MAIN_OPTIONS,
                        help="Defaults to the live sampling_c3plus_options.yaml")
    # Select task defaults before parsing the required trial/best selection.
    task_parser = argparse.ArgumentParser(add_help=False)
    task_parser.add_argument("--task", default="yaw_180")
    selected, _ = task_parser.parse_known_args()
    defaults = task_defaults(selected.task)
    main_options = task_root(selected.task) / "parameters/sampling_c3plus_options.yaml"
    parser.set_defaults(storage=defaults["storage"], study=defaults["study"], output=main_options)
    args = parser.parse_args()
    import optuna
    study = optuna.load_study(study_name=args.study, storage=args.storage)
    if args.best:
        trial = study.best_trial
    else:
        trial = next((t for t in study.get_trials(deepcopy=False)
                      if t.number == args.trial), None)
        if trial is None:
            parser.error(f"Trial {args.trial} does not exist in {args.study}")
    if trial.state != optuna.trial.TrialState.COMPLETE:
        parser.error(f"Trial {trial.number} is {trial.state.name}; select a completed trial")
    try:
        export_trial(trial, args.output, main_options, defaults["options"], args.task)
    except (KeyError, ValueError) as error:
        parser.error(f"Trial {trial.number} is incompatible: {error}")
    print(f"Wrote trial {trial.number} (score {trial.value:g}) to {args.output}")


if __name__ == "__main__":
    main()
