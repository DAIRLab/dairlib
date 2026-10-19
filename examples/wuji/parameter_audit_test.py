"""Audit every Wuji YAML key against sampling_c3 and check coupled dimensions."""
from pathlib import Path
import re
import unittest
import numpy as np
from parameters import (ROOT, channels, controller_params, hand_configuration,
                        load_osc_parameters, load_parameters, load_sim_parameters, read_yaml)

REFERENCE = ROOT.parent / "sampling_c3" / "3d_printer" / "parameters"
SHARED = ROOT.parent / "sampling_c3" / "shared_parameters"


class ParameterAuditTest(unittest.TestCase):
    def test_every_yaml_key_matches_the_sampling_c3_schema_and_order(self):
        for path in sorted((ROOT / "parameters").glob("*.yaml")):
            with self.subTest(file=path.name):
                reference = REFERENCE / path.name
                if path.name.endswith("qp_settings.yaml") or path.name == "osqp_settings.yaml":
                    reference = SHARED / ("osc_qp_settings.yaml" if path.name == "osc_qp_settings.yaml"
                                          else "sampling_c3_qp_settings.yaml")
                self.assertTrue(reference.is_file(), f"No sampling_c3 counterpart for {path}")
                expected, actual = read_yaml(reference), read_yaml(path)
                # Hardware names change; retain their positions in the file.
                if path.name == "sim_params.yaml":
                    expected = {({"franka_publish_rate": "wuji_publish_rate", "q_init_franka": "q_init_wuji"}.get(k, k)): v
                                for k, v in expected.items()}
                missing = expected.keys()-actual.keys()
                self.assertFalse(missing, f"Missing sampling_c3 keys: {missing}")
                self.assertEqual([k for k in actual if k in expected], list(expected))
                self.assertFalse(re.search(r"^\s*- ", path.read_text(), flags=re.M),
                                 "Use sampling_c3 flow arrays, not block-style lists")
                # Solver option groups also require exact nested key coverage.
                if "int_options" in expected:
                    for group in ("int_options", "double_options", "string_options"):
                        expected_keys = set(expected[group])
                        if group == "double_options":
                            expected_keys.discard("time_limit")  # zero is invalid for OSQP
                        self.assertEqual(set(actual[group]), expected_keys)
                        self.assertTrue(all(np.isfinite(float(x)) for x in actual[group].values()))
        self.assertEqual(read_yaml(ROOT / "parameters/osqp_settings.yaml"),
                         load_parameters("osqp_settings_file"))

    def test_manifest_channels_and_control_rates_are_consistent(self):
        params = controller_params()
        for name, value in params.items():
            if name.endswith("_file"):
                self.assertTrue((ROOT.parents[1]/value).is_file(), (name, value))
        osc, sim = load_osc_parameters(), load_sim_parameters()
        self.assertEqual(osc["controller_frequency"], sim["wuji_publish_rate"])
        self.assertGreaterEqual(sim["object_publish_rate"], osc["controller_frequency"])
        self.assertLess(1/osc["controller_frequency"], sim["command_timeout"])
        self.assertLess(osc["non_tip_clearance"], osc["collision_influence_distance"])
        self.assertLessEqual(osc["reposition_joint_speed"], osc["joint_velocity"])
        ch = channels()
        self.assertEqual(ch["franka_state_channel"], ch["wuji_state_channel"])
        self.assertEqual(ch["franka_input_channel"], ch["wuji_input_channel"])
        for name in ("wuji_state_channel", "wuji_input_channel", "lcs_state_channel",
                     "reposition_ready_channel", "sampling_c3_debug_channel", "LLM_sample",
                     "LLM_subgoal", "tracking_trajectory_actor_channel"):
            self.assertTrue(ch[name])

    def test_all_c3_cost_and_contact_dimensions_and_gains(self):
        c3, osc = load_parameters("sampling_c3_options_file"), load_osc_parameters()
        self.assertEqual(c3["resolve_contacts_to_lists"], [[5, 4]])
        self.assertEqual(c3["resolve_as_planar_contacts_list"], [0, 0])
        self.assertEqual(len(c3["mu_per_pair_type"]), 2)
        self.assertEqual(c3["final_augmented_cost_contact_indices"], list(range(9)))
        for name, value in c3.items():
            size = None
            if name.startswith(("q_vector", "g_x", "u_x")):
                size = 43
            elif name.startswith(("r_vector", "g_u", "u_u")):
                size = 15
            elif name.endswith("_list") and name.startswith(("g_", "u_")):
                self.assertEqual(len(value), 1, name)
                size = 36 if any(word in name for word in ("lambda_t", "eta_t", "lambda_list", "lambda_position_list", "eta_list", "eta_position_list")) else 9
                value = value[0]
            if size is not None:
                self.assertEqual(len(value), size, name)
                self.assertTrue(np.isfinite(value).all(), name)
                self.assertTrue(np.all(np.asarray(value) >= 0), name)
        for kind in ("Kp", "Kd"):
            expected = np.tile(np.diag(np.asarray(osc[f"EndEffector{kind}"]).reshape(3,3)), 5)
            np.testing.assert_allclose(c3[f"{kind}_for_ee_pd_rollout"], expected)
        self.assertLessEqual(osc["reposition_tip_speed"], c3["ee_velocity_limits"][1])
        self.assertLessEqual(osc["force_limit"], c3["u_horizontal_limits"][1])
        self.assertTrue(all(mu == osc["mu"] for mu in c3["mu_per_pair_type"]))
        for name in ("N", "admm_iter", "lcs_dt_resolution", "num_threads", "num_outer_threads"):
            self.assertGreater(c3[name], 0)
        self.assertEqual(c3["planning_dt_pose"], c3["planning_dt_position"])

    def test_goal_and_initial_poses_are_supported_for_both_hands(self):
        goal = load_parameters("goal_params_file")
        for side in ("right", "left"):
            config = hand_configuration(side)
            # Mirrored URDF mesh exports differ by less than 0.1 micrometers.
            np.testing.assert_allclose(config["cube_position"][2], config["palm_top"]+.025+.00005, atol=2e-7)
            self.assertAlmostEqual(goal["resting_object_heights"][0], config["palm_top"]+.025, delta=2e-7)
            self.assertAlmostEqual(goal["fixed_target_positions"][0][2], goal["resting_object_heights"][0])
            np.testing.assert_allclose(goal["fixed_target_orientations"], [[0,0,0,1]])
            self.assertTrue(np.all(np.asarray(config["flat_q"]) >= config["joint_lower"]))
            self.assertTrue(np.all(np.asarray(config["flat_q"]) <= config["joint_upper"]))

if __name__ == "__main__":
    unittest.main()
