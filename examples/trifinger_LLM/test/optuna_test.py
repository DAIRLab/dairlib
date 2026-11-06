"""Check reference cost translation and trial export without a tuning study."""
import sys
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import subprocess
from copy import deepcopy
import math
import signal
import tempfile
from types import SimpleNamespace
import unittest
from unittest import mock

import optuna
import numpy as np
import yaml

from optuna_trifinger import (
    BASE_OPTIONS, MAIN_OPTIONS, SEARCH_SPACE, FLOAT_SEARCH_SPACE,
    apply_trial_parameters, main, trial_options,
    TrialMonitor, yaw_distance_to_180,
    stop_processes,
)
from write_yaml_optuna_trifinger import export_trial

# The default trial represented by the linked iC3 YAML, with N fixed to five.
REFERENCE_PARAMS = dict(w_G=98, g_lambda=52, g_eta=5, u_ratio_finger=-10,
                        u_ratio_cube=-63, admm_iter=5,
                        finger_position_weight=44000, cube_position_weight=7000,
                        quat_weight=1500)


class OptunaTest(unittest.TestCase):
    def test_cleanup_reaps_workers_despite_repeated_interrupts(self):
        previous = {}
        received = []
        handler = lambda signum, frame: received.append(signum)
        process = mock.Mock(pid=12345)
        process.poll.return_value = None
        def interrupted_wait(timeout=None):
            if timeout is not None:
                signal.raise_signal(signal.SIGINT)
                signal.raise_signal(signal.SIGTERM)
                raise subprocess.TimeoutExpired("worker", timeout)
        process.wait.side_effect = interrupted_wait
        try:
            for signum in (signal.SIGINT, signal.SIGTERM):
                previous[signum] = signal.signal(signum, handler)
            with mock.patch("optuna_trifinger.os.killpg") as killpg:
                stop_processes([("sim", process)])
            self.assertEqual(received, [])
            self.assertEqual(killpg.call_args_list, [mock.call(12345, signal.SIGTERM),
                                                    mock.call(12345, signal.SIGKILL)])
            self.assertEqual(process.wait.call_count, 2)
            for signum in previous:
                self.assertIs(signal.getsignal(signum), handler)
        finally:
            for signum, original in previous.items():
                signal.signal(signum, original)

    def test_yaw_objective_wraps_and_ignores_other_errors(self):
        for yaw_degrees, expected_degrees in ((0, 180), (90, 90), (180, 0),
                                              (-180, 0), (179, 1), (-179, 1), (270, 90)):
            yaw = math.radians(yaw_degrees)
            q = np.array([math.cos(yaw / 2), 0, 0, math.sin(yaw / 2)])
            self.assertAlmostEqual(yaw_distance_to_180(-3 * q), math.radians(expected_degrees))
        # A tilted cube with yaw 180 still has zero yaw error.
        self.assertAlmostEqual(yaw_distance_to_180([0, 0, .5, math.sqrt(.75)]), 0.)
        monitor = TrialMonitor.__new__(TrialMonitor)
        monitor.object = SimpleNamespace(position=[math.sqrt(.5), 0, 0, math.sqrt(.5), 100, 100, 100])
        monitor.target_position = np.zeros(3)
        monitor.last_error = 9.
        monitor.max_violation = monitor.max_drift = monitor.max_tip_motion = 100.
        monitor.active_updates = monitor.planner_updates = monitor.tracking_messages = monitor.osc_commands = 1
        monitor.active_duration = 1.
        metrics = monitor.metrics()
        self.assertAlmostEqual(metrics["score"], math.pi / 2)
        self.assertEqual(metrics["score"], metrics["final_yaw_error_radians"])

    def test_only_sqlite_is_saved_across_trials_failures_and_resume(self):
        for task in ("yaw_180", "pivot"):
            with self.subTest(task=task), tempfile.TemporaryDirectory() as directory:
                directory = Path(directory)
                binaries = [directory / name for name in ("sim", "osc", "c3")]
                for binary in binaries:
                    binary.touch()
                output = directory / "results"
                storage = f"sqlite:///{output / 'study.db'}"
                arguments = [f"--task={task}", "--trials=2", f"--storage={storage}",
                             "--study=database_only", f"--binary={binaries[0]}",
                             f"--osc-binary={binaries[1]}",
                             f"--controller-binary={binaries[2]}"]
                results = [dict(score=2.), RuntimeError("trial failed"),
                           dict(score=3.), dict(score=1.)]
                with mock.patch("optuna_trifinger.run_trial", side_effect=results), \
                        self.assertNoLogs("optuna", level="INFO"):
                    main(arguments)
                    main(arguments)
                self.assertEqual({path.name for path in output.iterdir()}, {"study.db"})
                study = optuna.load_study(storage=storage, study_name="database_only")
                self.assertEqual([trial.value for trial in study.trials], [2., None, 3., 1.])
                self.assertEqual(study.best_value, 1.)
                self.assertEqual(study.trials[1].user_attrs["failure"], "trial failed")
                self.assertEqual(study.trials[3].user_attrs["metrics"], {"score": 1.})
                self.assertIn("options", study.trials[3].user_attrs)

    def test_reference_defaults_and_full_schema(self):
        base = yaml.safe_load(BASE_OPTIONS.read_text())
        options = trial_options(optuna.trial.FixedTrial(dict(REFERENCE_PARAMS, rho_scale=1.0)), base)
        expected = deepcopy(base)
        expected["rho_scale"] = 1.0
        for suffix in ("", "_position"):
            expected["q_vector" + suffix][:9] = [44000] * 9
        self.assertEqual(options, expected)
        self.assertEqual(base["rho_scale"], 1.1)
        self.assertEqual(set(base), set(yaml.safe_load(MAIN_OPTIONS.read_text())))
        self.assertEqual(options["N"], 5)
        self.assertEqual(options["rho_scale"], 1.0)
        self.assertEqual(options["planning_dt_pose"], .025)
        self.assertEqual(options["final_augmented_cost_contact_scaling"], 10)
        for suffix in ("", "_position"):
            self.assertEqual(options["w_G" + suffix], .98)
            self.assertEqual(options["q_vector" + suffix][:9], [44000] * 9)
            self.assertEqual(options["q_vector" + suffix][13:], [7000, 7000, 1000] + [1] * 15)
            self.assertEqual(options["u_lambda" + suffix + "_list"], [[1.] * 28])
            self.assertEqual(options["u_eta" + suffix + "_list"], [[10] * 12 + [63] * 16])

    def test_reference_search_distributions_and_ratio_boundaries(self):
        study = optuna.create_study()
        trial = study.ask()
        trial_options(trial)
        expected = {
            "w_G": (1, 500, 1), "g_lambda": (1, 100, 1), "g_eta": (1, 100, 1),
            "u_ratio_finger": (-200, 199, 1), "u_ratio_cube": (-200, 199, 1),
            "admm_iter": (3, 5, 1), "finger_position_weight": (1000, 50000, 1000),
            "cube_position_weight": (1000, 50000, 1000), "quat_weight": (1000, 10000, 500),
        }
        expected.update(FLOAT_SEARCH_SPACE)
        self.assertEqual(set(trial.distributions), set(expected))
        for name, (low, high, step) in expected.items():
            distribution = trial.distributions[name]
            expected_type = (optuna.distributions.FloatDistribution
                             if name in FLOAT_SEARCH_SPACE else optuna.distributions.IntDistribution)
            self.assertIsInstance(distribution, expected_type)
            self.assertEqual((distribution.low, distribution.high, distribution.step), (low, high, step))
        for ratio, lambda_weight, eta_weight in ((-200, 1, 200), (-1, 1, 1),
                                                 (0, 1, 1), (199, 200, 1)):
            params = dict(REFERENCE_PARAMS, rho_scale=5.,
                          u_ratio_finger=ratio, u_ratio_cube=-ratio - 1)
            options = apply_trial_parameters(params, yaml.safe_load(BASE_OPTIONS.read_text()))
            self.assertEqual(options["u_lambda_list"][0][:12], [lambda_weight] * 12)
            self.assertEqual(options["u_eta_list"][0][:12], [eta_weight] * 12)
            self.assertEqual(options["u_lambda_list"][0][12:], [eta_weight] * 16)
            self.assertEqual(options["u_eta_list"][0][12:], [lambda_weight] * 16)

    def test_export_uses_evaluated_baseline_and_preserves_live_limits_and_format(self):
        base = yaml.safe_load(BASE_OPTIONS.read_text())
        options = apply_trial_parameters(dict(REFERENCE_PARAMS, rho_scale=1.0), base)
        options["w_R"] = options["w_R_position"] = 73
        options["final_augmented_cost_contact_scaling"] = 999
        trial_params = dict(REFERENCE_PARAMS, rho_scale=1.0)
        distributions = {
            name: (optuna.distributions.FloatDistribution(low, high, step=step)
                   if name in FLOAT_SEARCH_SPACE else
                   optuna.distributions.IntDistribution(low, high, step=step))
            for name, (low, high, step) in {**SEARCH_SPACE, **FLOAT_SEARCH_SPACE}.items()
        }
        trial = optuna.trial.create_trial(value=1., params=trial_params,
            distributions=distributions,
            user_attrs={"options": options})
        with tempfile.TemporaryDirectory() as directory:
            output = Path(directory) / "options.yaml"
            export_trial(trial, output)
            actual = yaml.safe_load(output.read_text())
            live = yaml.safe_load(MAIN_OPTIONS.read_text())
            self.assertEqual(actual["w_R"], 73)
            for key in ("ee_velocity_limits", "workspace_limits", "u_horizontal_limits",
                        "u_vertical_limits", "final_augmented_cost_contact_scaling",
                        "final_augmented_cost_contact_indices"):
                self.assertEqual(actual[key], live[key])
            self.assertEqual(actual["q_vector"], options["q_vector"])
            self.assertIn("# State: three XYZ tips", output.read_text())
            self.assertIn("q_vector: [44000, 44000", output.read_text())
            self.assertEqual(set(actual), set(live))

    def test_cli_selects_trial_number_from_sqlite(self):
        with tempfile.TemporaryDirectory() as directory:
            storage = f"sqlite:///{directory}/study.db"
            study = optuna.create_study(storage=storage, study_name="export_test")
            for weight, score in ((1000, 2.), (2000, 1.)):
                study.enqueue_trial(dict(REFERENCE_PARAMS, finger_position_weight=weight))
                trial = study.ask()
                options = trial_options(trial)
                trial.set_user_attr("options", options)
                study.tell(trial, score)
            output = Path(directory) / "live.yaml"
            command = [sys.executable, str(BASE_OPTIONS.parents[1] / "write_yaml_optuna_trifinger.py"),
                       "--storage", storage, "--study", "export_test", "--output", str(output)]
            subprocess.run(command + ["--trial", "0"], check=True, capture_output=True, text=True)
            self.assertEqual(yaml.safe_load(output.read_text())["q_vector"][:9], [1000] * 9)
            subprocess.run(command + ["--best"], check=True, capture_output=True, text=True)
            self.assertEqual(yaml.safe_load(output.read_text())["q_vector"][:9], [2000] * 9)



class PivotOptunaTest(unittest.TestCase):
    def test_reference_cost_translation_export_and_supported_stages(self):
        from model import parameters, task_root
        from optuna_trifinger import task_defaults, stage_pose, SUBGOAL_ANGLES
        base = parameters("optuna_sampling_c3plus_options.yaml", "pivot")
        params = dict(w_G=4455, g_lambda=94, g_eta=74, u_ratio_finger=186,
                      u_ratio_cube=-89, admm_iter=3, finger_position_weight=5000,
                      cube_position_weight=8000, quat_weight=300000, rho_scale=1.0,
                      N=3)
        actual = trial_options(optuna.trial.FixedTrial(params), base, "pivot")
        expected = deepcopy(base)
        expected["rho_scale"] = 1.0
        for suffix in ("", "_position"):
            expected["q_vector" + suffix][:9] = [5000] * 9
        self.assertEqual(actual, expected)
        for horizon in range(3, 7):
            tuned = trial_options(optuna.trial.FixedTrial(dict(params, N=horizon)), base, "pivot")
            self.assertEqual(tuned["N"], horizon)
        self.assertEqual(apply_trial_parameters(
            {key: value for key, value in params.items() if key != "N"},
            base, "pivot")["N"], 3)
        self.assertEqual(len(actual["g_lambda_list"][0]), 44)
        self.assertEqual(len(SUBGOAL_ANGLES["pivot"]), 2)
        for stage, q in enumerate(([np.sqrt(.5), np.sqrt(.5), 0, 0],
                                    [0, 1, 0, 0]), start=1):
            pose = stage_pose("pivot", stage, [0, 0, .052])
            np.testing.assert_allclose(pose, [*q, 0, 0, .052], atol=1e-12)
        self.assertEqual(len(SUBGOAL_ANGLES["yaw_180"]), 4)
        for stage in range(1, 5):
            pose = stage_pose("yaw_180", stage, [0, 0, .052])
            np.testing.assert_allclose(pose[:4],
                [np.cos(stage*np.pi/8), 0, 0, np.sin(stage*np.pi/8)], atol=1e-12)
        with tempfile.TemporaryDirectory() as directory:
            destination = Path(directory) / "pivot.yaml"
            export_trial(SimpleNamespace(params=params, user_attrs={"options": actual}),
                         destination, task_root("pivot") / "parameters/sampling_c3plus_options.yaml",
                         task_defaults("pivot")["options"], "pivot")
            exported = yaml.safe_load(destination.read_text())
            self.assertEqual(exported["q_quaternion_dependent_weight"], 300000)
            self.assertEqual(exported["q_vector"][25:28], [.2]*3)
            self.assertEqual(exported["N"], 3)
            self.assertEqual(len(exported["u_eta_list"][0]), 44)
        self.assertNotEqual(task_defaults("pivot")["storage"], task_defaults("yaw_180")["storage"])
        # A yaw half turn is not a pivot success.
        from optuna_trifinger import quaternion_error
        self.assertAlmostEqual(quaternion_error([0, 0, 0, 1], [0, 1, 0, 0]), np.pi)


if __name__ == "__main__":
    unittest.main()
