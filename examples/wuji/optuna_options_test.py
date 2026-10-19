"""Optuna invariants: only requested costs change and all contact groups map correctly."""
import copy
import math
from pathlib import Path
import unittest

import yaml

from optuna_wuji import apply_parameters, projection_ratio, quaternion_error, render_options


class OptunaOptionsTest(unittest.TestCase):
    def setUp(self):
        self.template = (Path(__file__).resolve().parent/
                         "parameters/sampling_c3plus_options.yaml").read_text()
        self.base = yaml.safe_load(self.template)
        self.params = dict(w_G=12.34, w_R=50, ee_position_cost=300,
                           cube_quaternion_cost=40000, cube_position_cost=500,
                           ee_velocity_cost=.3, cube_velocity_cost=.7,
                           g_lambda=24, g_eta=42,
                           u_ratio_finger_cube=-100, u_ratio_cube_ground=99)

    def test_requested_fields_only_and_immutable_baseline(self):
        original = copy.deepcopy(self.base)
        result = apply_parameters(self.base, self.params)
        allowed = {"w_G", "w_R", "q_vector", "q_quaternion_dependent_weight"}
        allowed |= {key for key in original if key.endswith("_list") and
                    key.startswith(("g_lambda", "g_eta", "u_lambda", "u_eta"))}
        for key in original:
            if key not in allowed:
                self.assertEqual(result[key], original[key], key)
        self.assertEqual(self.base, original)
        self.assertEqual(result["q_vector"][:15], [300]*15)
        self.assertEqual(result["q_vector"][15:19], [40000]*4)
        self.assertEqual(result["q_vector"][19:22], [500]*3)
        self.assertEqual(result["q_vector"][22:37], [.3]*15)
        self.assertEqual(result["q_vector"][37:], [.7]*6)
        self.assertEqual(result["q_quaternion_dependent_weight"], 40000)

    def test_all_contact_lists_share_weights_and_use_five_plus_four_groups(self):
        result = apply_parameters(self.base, self.params)
        for key, value in result.items():
            if not key.endswith("_list"):
                continue
            if key.startswith(("g_lambda", "g_eta")):
                expected = 24 if key.startswith("g_lambda") else 42
                self.assertTrue(all(x == expected for row in value for x in row), key)
            if key.startswith(("u_lambda", "u_eta")):
                for row in value:
                    rays = len(row)//9
                    expected = ([1.0]*(5*rays)+[10.9]*(4*rays)
                                if key.startswith("u_lambda") else
                                [10.0]*(5*rays)+[1.0]*(4*rays))
                    self.assertEqual(row, expected, key)

    def test_reference_ratio_edges_and_quaternion_symmetry(self):
        for ratio, expected in [(-200, (1, 20)), (-100, (1, 10)), (-1, (1, .1)),
                                (0, (1, 1)), (199, (20.9, 1))]:
            self.assertEqual(projection_ratio(ratio), expected)
        self.assertAlmostEqual(quaternion_error([1, 0, 0, 0], [math.sqrt(.5), 0, 0, math.sqrt(.5)]), math.pi/2)
        self.assertEqual(quaternion_error([2, 0, 0, 0], [-3, 0, 0, 0]), 0)
        with self.assertRaises(ValueError):
            quaternion_error([0, 0, 0, 0], [1, 0, 0, 0])
        with self.assertRaises(ValueError):
            apply_parameters(self.base, {**self.params, "admm_iter": 5})

    def test_yaml_style_and_state_annotations_are_preserved(self):
        result = apply_parameters(self.base, self.params)
        rendered = render_options(self.template, result)
        self.assertEqual(yaml.safe_load(rendered), result)
        self.assertEqual(len(self.template.splitlines()), len(rendered.splitlines()))
        self.assertEqual([line for line in self.template.splitlines() if line.startswith("#")],
                         [line for line in rendered.splitlines() if line.startswith("#")])
        for annotation in ("# five fingertip XYZ positions", "# cube quaternion WXYZ",
                           "# cube angular velocity", "# cube linear velocity"):
            self.assertIn(annotation, rendered)


if __name__ == "__main__":
    unittest.main()
