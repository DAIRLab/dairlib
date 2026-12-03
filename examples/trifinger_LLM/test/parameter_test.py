import sys
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

"""Keep Trifinger configuration compatible with sampling_c3's full schemas."""
from pathlib import Path
import unittest

import yaml

from model import task_root, ROOT, REPO


ROOT = task_root()

class ParameterTest(unittest.TestCase):
    def test_anything_retains_shared_noise_toggle_without_airborne_launchers(self):
        from model import parameters
        self.assertIs(parameters("sampling_c3_controller_params.yaml", "anything")["enable_object_pose_noise"], False)
        for pmd in task_root("anything").glob("*.pmd"):
            text = pmd.read_text()
            self.assertNotIn("--airborne-goals", text)
            self.assertNotIn("--goal_height", text)
            self.assertNotIn("--goal_initial_orientation", text)

    def test_pivot_assets_are_separate_and_share_models(self):
        pivot = task_root("pivot")
        for path in (pivot / "parameters").glob("*.yaml"):
            with self.subTest(file=path.name):
                self.assertNotIn("yaw_180/", path.read_text())
                yaw = yaml.safe_load((ROOT / "parameters" / path.name).read_text())
                actual = yaml.safe_load(path.read_text())
                self.assertEqual(set(actual), set(yaw))
        for task in ("yaw_180", "pivot", "jack"):
            for path in task_root(task).glob("*.pmd"):
                commands = [line for line in path.read_text().splitlines()
                            if 'exec = ' in line and "examples/trifinger_LLM/" in line]
                expected = (9 if path.name == "trifinger_LLM_pd_air_sim.pmd" else
                            # both C3 and PD experiments, for figures
                            8 if path.name == "trifinger_LLM_figures.pmd" else
                            6 if path.name == "trifinger_LLM_c3_air_sim.pmd" else
                            7 if path.name == "trifinger_LLM_pd_sim.pmd" else
                            # sampling C3 replaces the LLM query client
                            4 if path.name == "trifinger_sampling_c3_sim.pmd" else 5)
                self.assertEqual(len(commands), expected, path.name)
                self.assertTrue(all(f"--task={task}" in line for line in commands))
        from model import parameters
        for name, key in (("sim_params.yaml", "object_models"),
                          ("vis_params.yaml", "object_vis_models")):
            self.assertEqual(parameters(name, "pivot")[key], parameters(name)[key])
        yaw_lcs = parameters("sampling_c3_controller_params.yaml", "yaw_180")["object_models"]
        pivot_lcs = parameters("sampling_c3_controller_params.yaml", "pivot")["object_models"]
        self.assertNotEqual(pivot_lcs, yaw_lcs)
        self.assertEqual(yaw_lcs, ["examples/trifinger_LLM/urdf/cube_for_lcs.sdf"])
        self.assertEqual(pivot_lcs, ["examples/trifinger_LLM/urdf/cube_for_lcs_pivot_heavy.sdf"])
        sim_cube = REPO / "examples/trifinger_LLM/urdf/cube.sdf"
        with sim_cube.open() as stream:
            self.assertIn("<mass>0.05</mass>", stream.read())
        with (REPO / pivot_lcs[0]).open() as stream:
            heavy_sdf = stream.read()
        for value in ("<mass>0.25</mass>", "<ixx>0.0005</ixx>",
                      "<iyy>0.0005</iyy>", "<izz>0.0005</izz>"):
            self.assertIn(value, heavy_sdf)
        c3 = parameters("sampling_c3plus_options.yaml", "pivot")
        self.assertEqual(c3["resolve_contacts_to_lists"], [[1, 1, 1, 8]])
        for prefix in ("g", "u"):
            for suffix in ("", "_position"):
                for kind in ("lambda", "eta"):
                    self.assertEqual(len(c3[f"{prefix}_{kind}{suffix}_list"][0]), 44)

    def test_jack_assets_use_jacktoy_models_and_contacts(self):
        from model import parameters
        jack = task_root("jack")
        self.assertEqual({path.name for path in jack.glob("*.pmd")},
                         {"trifinger_LLM_c3_sim.pmd", "trifinger_LLM_pd_sim.pmd",
                          "trifinger_manual_c3_sim.pmd", "trifinger_LLM_c3_air_sim.pmd",
                          "trifinger_LLM_pd_air_sim.pmd", "trifinger_sampling_c3_sim.pmd",
                          "trifinger_LLM_figures.pmd"})
        for path in (jack / "parameters").glob("*.yaml"):
            with self.subTest(file=path.name):
                self.assertNotIn("pivot/", path.read_text())
                pivot = yaml.safe_load((task_root("pivot") / "parameters" / path.name).read_text())
                self.assertEqual(set(yaml.safe_load(path.read_text())), set(pivot))
        self.assertEqual(parameters("sim_params.yaml", "jack")["object_models"],
                         ["examples/trifinger_LLM/urdf/jack.sdf"])
        self.assertEqual(parameters("vis_params.yaml", "jack")["object_vis_models"],
                         ["examples/trifinger_LLM/urdf/jack.sdf"])
        controller = parameters("sampling_c3_controller_params.yaml", "jack")
        self.assertEqual(controller["object_models"], ["examples/trifinger_LLM/urdf/jack_for_lcs.sdf"])
        self.assertEqual(controller["base_names"], ["capsule_1"])
        self.assertEqual(parameters("goal_params.yaml", "jack")["goal_mode"], 0)
        c3 = parameters("sampling_c3plus_options.yaml", "jack")
        self.assertEqual(c3["resolve_contacts_to_lists"], [[1, 1, 1, 3]])
        task = parameters("task_params.yaml", "jack")
        self.assertEqual((task["tip_contacts"], task["ground_contacts"]), (1, 3))
        for prefix in ("g", "u"):
            for suffix in ("", "_position"):
                for kind in ("lambda", "eta"):
                    self.assertEqual(len(c3[f"{prefix}_{kind}{suffix}_list"][0]), 24)
                self.assertEqual(len(c3[f"{prefix}_gamma{suffix}_list"][0]), 6)
        for name in ("model_prompt_base.txt", "model_prompt_update.txt",
                     "model_prompt_pd_base.txt", "model_prompt_pd_update.txt"):
            text = (jack / name).read_text()
            for placeholder in ("{object current poses}", "{object final poses}", "{subgoal output format}"):
                self.assertIn(placeholder, text)

    def test_reference_schema_fields_are_complete(self):
        reference = REPO / "examples/sampling_c3/3d_printer/parameters"
        def check_keys(actual, expected, name):
            self.assertEqual(set(actual), set(expected), name)
            for key, value in expected.items():
                if isinstance(value, dict):
                    check_keys(actual[key], value, f"{name}.{key}")
        for path in (ROOT / "parameters").glob("*.yaml"):
            source = reference / ("sampling_c3plus_options.yaml" if
                                  path.name == "optuna_sampling_c3plus_options.yaml" else path.name)
            if not source.exists():
                self.assertIn(path.name, ("radial_reposition_params.yaml", "execution_params.yaml", "task_params.yaml"))
                continue
            with self.subTest(path=path.name):
                check_keys(yaml.safe_load(path.read_text()), yaml.safe_load(source.read_text()), path.name)

    def test_robot_and_contact_dimensions(self):
        def load(name):
            return yaml.safe_load((ROOT / "parameters" / name).read_text())
        osc = load("osc_params.yaml")
        sim = load("sim_params.yaml")
        c3 = load("sampling_c3plus_options.yaml")
        self.assertEqual(len(sim["q_init_franka"]), 9)
        self.assertEqual(len(sim["q_init_objects"]), 1)
        self.assertEqual(len(sim["q_init_objects"][0]), 7)
        for key in ("W_accel", "W_input_reg", "neutral_position"):
            self.assertEqual(len(osc[key]), 9)
        for key in ("EndEffectorKp", "EndEffectorKd", "EndEffectorW", "LambdaEndEffectorW",
                    "EndEffectorRotKp", "EndEffectorRotKd", "EndEffectorRotW"):
            self.assertEqual(len(osc[key]), 9)  # shared 3x3 task matrices
        for suffix in ("", "_position"):
            for name in ("q_vector", "g_x", "u_x"):
                self.assertEqual(len(c3[name + suffix]), 31)
            for name in ("r_vector", "g_u", "u_u"):
                self.assertEqual(len(c3[name + suffix]), 9)
        self.assertEqual(c3["resolve_contacts_to_lists"], [[1, 1, 1, 4]])
        for prefix in ("g", "u"):
            for suffix in ("", "_position"):
                for kind in ("lambda", "eta"):
                    self.assertEqual(len(c3[f"{prefix}_{kind}{suffix}_list"][0]), 28)


if __name__ == "__main__":
    unittest.main()
