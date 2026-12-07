"""Fixed-slot geometry, planar queries, and task configuration regressions."""

import io
import json
from pathlib import Path
import re
import sys
import tempfile
import unittest
import xml.etree.ElementTree as ET
from contextlib import redirect_stdout
from unittest import mock

import numpy as np
import trimesh
import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT.parents[1] / "systems" / "llm"))
import query_LLM as base
from systems.llm.llm_query import controller as query_controller
from systems.llm.llm_query import providers as query_providers
import query_LLM_pd as pd


def parameters(name):
    return yaml.safe_load((ROOT / "T_in_hole/parameters" / name).read_text())


class TInHoleTest(unittest.TestCase):
    def controller(self, use_pd=False):
        cls = pd.LLMPDQueryController if use_pd else base.LLMQueryController
        with mock.patch.object(sys, "argv", [
            "query_LLM_pd.py" if use_pd else "query_LLM.py",
            "--demo-name", "T_in_hole", "--llm-backend", "api", "--api-key", "test", "--token-log-file", "",
        ]), mock.patch.object(base.lcm, "LCM"), mock.patch.object(query_controller, "ReasoningTraceLogger"), \
                mock.patch.object(cls, "run", autospec=True) as run, redirect_stdout(io.StringIO()):
            base.main(controller_cls=cls, configure_parser=pd.configure_parser if use_pd else None)
        return run.call_args.args[0]

    def states(self):
        initial = parameters("sim_params.yaml")["q_init_objects"][0]
        actual = base.parse_state_vector([0.65, 0.15, 0.002] + initial + [0] * 9)
        goal = parameters("goal_params.yaml")
        final = base.parse_state_vector([0.65, 0.15, 0.002] + goal["fixed_target_orientations"][0]
                                        + goal["fixed_target_positions"][0] + [0] * 9)
        return actual, final

    def response(self):
        return "\n".join([
            "sample location: [0.65, 0.15]",
            "object 0 goal orientation: [1, 0, 0, 0]",
            "object 0 goal position: [0.27, 0, -0.009]",
        ])

    def trajectory(self):
        return {"dt": 0.05, "trajectory": [
            {"t": i * 0.05, "position": [0.65 - i * 0.0005, 0.15, 0.002],
             "velocity": [-0.01, 0, 0] if i < 99 else [0, 0, 0]}
            for i in range(100)
        ]}

    def test_queries_load_planar_demo_and_fill_all_four_templates(self):
        for use_pd in (False, True):
            controller = self.controller(use_pd)
            self.assertEqual(controller.prompt_type, "T_in_hole")
            self.assertEqual(controller.num_objects, 1)
            self.assertEqual(controller.z_height, 0.002)
            self.assertIn("T_hole", controller.env_meshes)
            self.assertEqual(controller.context_limit_tokens, 260000)
            for kind in ("base", "update"):
                template = getattr(controller, f"prompt_{kind}_template")
                filename = f"model_prompt_{'pd_' if use_pd else ''}{kind}.txt"
                self.assertEqual(template, (ROOT / "T_in_hole" / filename).read_text())
                controller.conversation_history = [] if kind == "base" else [{"role": "assistant", "content": "Previous plan"}]
                prompt = controller.build_prompt(template, *self.states())
                with self.subTest(use_pd=use_pd, kind=kind):
                    for placeholder in re.findall(r"\{[^{}\n]+\}", template):
                        self.assertNotIn(placeholder, prompt)
                    if use_pd and kind == "base":
                        self.assertIn("fixed center height z = 0.002", prompt)
                    self.assertNotIn("{current ee position}", template)
                    self.assertNotIn("{current ee velocity}", template)
                    self.assertNotIn("{position and velocity}", template)
                    self.assertNotIn("{state}", template)
                    self.assertIn("[0.2, 0.0, -0.009]", prompt)
                    self.assertIn("OBJ/SDF", prompt)
                    self.assertIn("sample location: [x, y]", prompt)
                    self.assertNotIn("object 1 goal", prompt)
            context = base.format_object_files_context_str(
                controller.object_contexts, env_contexts=controller.env_contexts)
            self.assertIn("Fixed Environment: T_hole", context)
            self.assertIn("T_hole_convex_", context)
            self.assertIn("T_peg_convex_", context)

    def test_query_response_preserves_single_planar_goal(self):
        c3 = self.controller()
        parsed = c3.parse_response(self.response(), num_objects=1, prompt_type="T_in_hole")
        self.assertEqual(parsed["sample_xy"], [0.65, 0.15])
        self.assertEqual(parsed["objects_pos"], [[0.27, 0, -0.009]])
        controller = self.controller(use_pd=True)
        trajectory = self.trajectory()
        text = "```json\n" + json.dumps(trajectory) + "\n```\n" + self.response()
        parsed = controller.parse_response(text, num_objects=1, prompt_type="T_in_hole")
        message = pd.create_trajectory_message(parsed["end_effector_trajectory"])
        decoded = base.dairlib.lcmt_saved_traj.decode(message.encode())
        self.assertEqual(decoded.trajectories[0].num_points, 101)
        self.assertEqual(decoded.trajectories[0].time_vec[-1], 5.0)
        np.testing.assert_allclose(decoded.trajectories[0].datapoints[2], 0.002)
        np.testing.assert_allclose(decoded.trajectories[1].datapoints[2], 0)
        for record in trajectory["trajectory"]:
            record["position"][2] = 0.003
        text = "```json\n" + json.dumps(trajectory) + "\n```\n" + self.response()
        with self.assertRaisesRegex(ValueError, "configured planar z-height"):
            controller.parse_response(text, num_objects=1, prompt_type="T_in_hole")

    def test_revised_prompts_through_provider_retries_updates_and_publication(self):
        for use_pd in (False, True):
            with self.subTest(use_pd=use_pd), tempfile.TemporaryDirectory() as directory:
                controller = self.controller(use_pd)
                controller.broadcaster = mock.Mock()
                actual, final = self.states()
                controller.latest_actual_msg = mock.Mock(state=actual["raw_vector"])
                controller.latest_final_target_msg = mock.Mock(state=final["raw_vector"])
                if use_pd:
                    controller.trajectory_json_file = Path(directory) / "first_stage_trajectory.json"
                response = self.response()
                if use_pd:
                    response = "```json\n" + json.dumps(self.trajectory()) + "\n```\n" + response
                requests = []

                def reply(request, *args, **kwargs):
                    requests.append(json.loads(request.data))
                    return {
                        "id": f"response_{len(requests)}",
                        "output_text": "invalid response" if len(requests) == 1 else response,
                    }

                with mock.patch.object(query_providers, "read_json_http_response", side_effect=reply), \
                        mock.patch.object(base.time, "sleep"), redirect_stdout(io.StringIO()):
                    controller.handle_repositioning_event()
                    controller.handle_repositioning_event()
                    controller.reset_context()
                    controller.handle_repositioning_event()

                self.assertEqual(len(requests), 4)
                self.assertEqual(controller.broadcaster.start_broadcasting.call_count, 3)
                first_context = requests[0]["input"][0]["content"]
                self.assertIn("Fixed Environment: T_hole", first_context)
                self.assertIn("T_hole_convex_", first_context)
                self.assertIn("T_peg_convex_", first_context)
                self.assertEqual(requests[2]["previous_response_id"], "response_2")
                self.assertNotIn("previous_response_id", requests[3])
                self.assertIn("T_hole_convex_", requests[3]["input"][0]["content"])
                for request in (requests[0], requests[2], requests[3]):
                    task = request["input"][-1]["content"]
                    self.assertNotRegex(task, r"\{(?:object|hole|current ee)[^}]*\}")
                    self.assertNotIn("object 1 goal", task)
                    self.assertNotIn("Current end-effector position", task)
                if not use_pd:
                    feedback = requests[1]["input"][-1]["content"]
                    self.assertIn("3 lines", feedback)
                    self.assertNotIn("object 1 goal", feedback)
                for call in controller.broadcaster.start_broadcasting.call_args_list:
                    sample, subgoal = call.args[:2]
                    np.testing.assert_allclose(sample.state, [0.65, 0.15, 0.002])
                    parsed_goal = base.parse_state_vector(subgoal.state)
                    self.assertEqual(len(parsed_goal["objects"]), 1)
                    np.testing.assert_allclose(parsed_goal["objects"][0]["position_xyz"], [0.27, 0, -0.009])
                    if use_pd:
                        self.assertEqual(call.args[2].trajectories[0].num_points, 101)
                if use_pd:
                    self.assertEqual(json.loads(controller.trajectory_json_file.read_text()), self.trajectory())

    def test_hole_opening_and_seated_peg_do_not_interpenetrate(self):
        pose = parameters("hole_pose.yaml")
        rotation = base.quat_to_rot_matrix(pose["quaternion_wxyz"])
        position = np.array(pose["position_xyz"])
        opening = rotation @ np.array([0, 0.1, 0]) + position
        np.testing.assert_allclose(opening, [0.3, 0, -0.009], atol=1e-12)
        np.testing.assert_allclose(rotation @ [0, 1, 0], [1, 0, 0], atol=1e-12)
        peg_goal = np.array(parameters("goal_params.yaml")["fixed_target_positions"][0])
        peg_parts = list((ROOT / "urdf/T_peg").glob("*_convex_*.obj"))
        hole_parts = list((ROOT / "urdf/T_hole").glob("*_convex_*.obj"))
        self.assertEqual(len(peg_parts), 3)
        self.assertEqual(len(hole_parts), 3)
        for peg_path in peg_parts:
            peg = trimesh.load(peg_path, force="mesh")
            peg.apply_translation(peg_goal)
            for hole_path in hole_parts:
                hole = trimesh.load(hole_path, force="mesh")
                hole.vertices = (rotation @ hole.vertices.T).T + position
                overlap = np.maximum(0, np.minimum(peg.bounds[1], hole.bounds[1])
                                     - np.maximum(peg.bounds[0], hole.bounds[0]))
                self.assertLess(np.prod(overlap), 1e-12)
        np.testing.assert_allclose(peg_goal[0] + np.array([-0.13, 0.03]), [0.14, 0.30])
        for name in ("T_peg", "T_hole"):
            mesh = trimesh.load(ROOT / f"urdf/{name}/{name}.obj", force="mesh")
            parts = [trimesh.load(p, force="mesh") for p in (ROOT / f"urdf/{name}").glob("*_convex_*.obj")]
            self.assertAlmostEqual(sum(part.volume for part in parts), mesh.volume, places=10)

    def test_parameters_keep_anything_limits_and_requested_contact_groups(self):
        options = parameters("sampling_c3plus_options.yaml")
        baseline = yaml.safe_load((ROOT / "anything/parameters/sampling_c3plus_options.yaml").read_text())
        for key in ("workspace_limits", "robot_radius_limits", "ee_velocity_limits"):
            self.assertEqual(options[key], baseline[key])
        self.assertTrue(options["planar_demo"])
        self.assertTrue(options["include_fixed_environment"])
        self.assertFalse(options["include_walls"])
        self.assertEqual(options["resolve_contacts_to_lists"], [[1, 1, 1, 3, 2]])
        for name in ("sampling_c3plus_options.yaml", "sampling_c3_options.yaml"):
            config = parameters(name)
            contacts = sum(config["resolve_contacts_to_lists"][0])
            self.assertEqual(contacts, 8)
            for key, rows in config.items():
                if key.startswith(("g_", "u_")) and key.endswith("_list"):
                    size = 4 * contacts if any(suffix in key for suffix in (
                        "lambda_list", "lambda_position_list", "lambda_t_", "eta_list",
                        "eta_position_list", "eta_t_")) else contacts
                    self.assertEqual(len(rows[0]), size, key)
        self.assertEqual(len(options["mu_per_pair_type"]), 5)
        self.assertEqual(len(options["q_vector"]), 19)
        progress = yaml.safe_load((ROOT / "anything/parameters/progress_params_c3plus.yaml").read_text())
        self.assertEqual(parameters("progress_params_c3plus.yaml"), progress)

    def test_planning_model_keeps_intentional_one_kg_inertia_after_regeneration(self):
        from sampling_generation.controller_sdf_generation import make_sdf

        for name in ("T_peg", "T_hole"):
            directory = ROOT / "urdf" / name
            expected = ET.parse(directory / f"{name}_controller.sdf").find("./model/link/inertial")
            self.assertEqual(float(expected.findtext("mass")), 1.0)
            with tempfile.TemporaryDirectory() as temporary:
                generated = Path(temporary) / "controller.sdf"
                with redirect_stdout(io.StringIO()):
                    make_sdf(str(directory / f"{name}.obj"), generated)
                for path in (directory / f"{name}_controller.sdf", generated):
                    actual = ET.parse(path).find("./model/link/inertial")
                    for element in ("pose", "mass", "inertia/ixx", "inertia/iyy", "inertia/izz",
                                    "inertia/ixy", "inertia/ixz", "inertia/iyz"):
                        np.testing.assert_allclose(
                            np.fromstring(actual.findtext(element), sep=" "),
                            np.fromstring(expected.findtext(element), sep=" "))


if __name__ == "__main__":
    unittest.main()
