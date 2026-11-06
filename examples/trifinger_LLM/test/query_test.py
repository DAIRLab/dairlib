import sys
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import contextlib
import copy
import io
import json
from pathlib import Path
import re
import shutil
import sys
import tempfile
import unittest
from unittest.mock import patch

import numpy as np
from model import task_root, ROOT, RobotModel, validate_proposal
from query_LLM import TrifingerC3Query, base, configure_parser
from query_LLM_pd import TrifingerPDQuery, configure_parser as configure_pd, pd


ROOT = task_root()

def arguments(configure, task="yaw_180"):
    captured = []
    class Capture:
        def __init__(self, args): captured.append(args)
        def run(self): pass
    with patch.object(sys, "argv", ["query", f"--task={task}", "--provider=ollama", "--lcm-url=memq://"]):
        base.main(controller_cls=Capture, configure_parser=configure)
    return captured[0]


class QueryTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.directory = tempfile.TemporaryDirectory()
        shutil.copytree(ROOT / "parameters", Path(cls.directory.name) / "parameters")
        (Path(cls.directory.name) / "test/results").mkdir(parents=True)
        cls.clients = []
        with contextlib.redirect_stdout(io.StringIO()):
            for controller, config in ((TrifingerC3Query, configure_parser), (TrifingerPDQuery, configure_pd)):
                args = arguments(config)
                args.demo_dir = cls.directory.name
                args.token_log_file = ""
                cls.clients.append(controller(args))

    @classmethod
    def tearDownClass(cls):
        cls.directory.cleanup()

    def samples(self, client):
        samples = client.robot.initial.copy()
        samples[:, :2] += .02 * samples[:, :2] / np.linalg.norm(samples[:, :2], axis=1)[:, None]
        return samples

    def text(self, client):
        return ("sample locations: " + json.dumps(self.samples(client).tolist()) +
                "\nobject 0 goal orientation: [0,0,0,1]\nobject 0 goal position: [0,0,0.052]")

    def trajectory(self, client):
        return {"dt": .05, "trajectory": [
            {"t": k*.05, "position": self.samples(client).reshape(9).tolist(), "velocity": [0]*9}
            for k in range(100)]}

    def test_real_clients_parse_three_fingers_and_serialize_31_states(self):
        client = self.clients[0]
        parsed = client.parse_response(self.text(client))
        message = base.create_sample_message(parsed["samples_xyz"], num_end_effectors=3)
        self.assertEqual(message.num_states, 9)
        subgoal = base.create_subgoal_message(parsed["objects_pos"], parsed["objects_quat"],
                    ee_pos=parsed["samples_xyz"], num_end_effectors=3)
        self.assertEqual(subgoal.num_states, 31)
        decoded = base.parse_state_vector(subgoal.state, num_end_effectors=3)
        np.testing.assert_allclose(decoded["ee_positions"], self.samples(client), atol=1e-7)
        with self.assertRaises(ValueError):
            parsed["samples_xyz"][1][0] += .061
            validate_proposal(parsed, client.robot)

    def test_sample_center_clearance_is_15_mm_for_both_clients(self):
        for client in self.clients:
            with self.subTest(client=type(client).__name__):
                for template in (client.prompt_base_template, client.prompt_update_template):
                    self.assertEqual(client.load_sample_clearance(template), .015)
                samples = self.samples(client)
                samples[0] = [0, .065, .05]
                proposal = {
                    "samples_xyz": samples.tolist(),
                    "objects_quat": [[0, 0, 0, 1]],
                    "objects_pos": [[0, 0, .052]],
                }
                # The fingertip center is 15 mm from the cube surface;
                # its 10 mm radius leaves a 5 mm surface gap.
                validate_proposal(copy.deepcopy(proposal), client.robot)
                proposal["samples_xyz"][0][1] = .064
                with self.assertRaisesRegex(ValueError, "at least 0.015 m"):
                    validate_proposal(proposal, client.robot)

    def test_comma_separated_response_preserves_cube_goals(self):
        response = ("Return sample locations: [[0.06,0.08,0.0631384212],"
                    "[0.0848075047,-0.0489636357,0.0631384212],"
                    "[-0.0848075047,-0.0489636357,0.0631384212]], "
                    "object 0 goal orientation: [0.7071067812,0,0,0.7071067812], "
                    "object 0 goal position: [0,0,0.052]")
        parsed = base.parse_llm_response(response, num_objects=1, prompt_type="anything",
                                         num_end_effectors=3)
        self.assertIsNotNone(parsed)
        np.testing.assert_allclose(parsed["objects_quat"], [[2**-.5,0,0,2**-.5]])
        np.testing.assert_allclose(parsed["objects_pos"], [[0,0,.052]])
        self.assertEqual(len(parsed["samples_xyz"]), 3)
        # The syntax is valid; this particular sample exceeds the existing
        # conservative sample margin and must report the coordinate and allowed range.
        with self.assertRaisesRegex(ValueError, r"Workspace violation: fingertip_1 x=0.06.*0.057"):
            self.clients[0].parse_response(response)
        valid = "Return " + self.text(self.clients[0]).replace("\n", ", ")
        self.assertIsNotNone(self.clients[0].parse_response(valid))

    def test_reposition_check_matches_bisector_route(self):
        proposal = {
            "samples_xyz": [[.045, .09, .05], [.079, -.026, .05], [-.08, -.05, .05]],
            "objects_quat": [[2**-.5, 0, 0, 2**-.5]],
            "objects_pos": [[0, 0, .052]],
        }
        for client in self.clients:
            with self.subTest(client=type(client).__name__):
                validate_proposal(copy.deepcopy(proposal), client.robot)
                # Capture the actual waypoints passed to the geometry check.
                import model
                with patch.object(model, "cube_distance", wraps=model.cube_distance) as distances:
                    validate_proposal(copy.deepcopy(proposal), client.robot)
                # First call checks samples; then 51 points check the first leg.
                waypoint = distances.call_args_list[51].args[0]
                for i, (start, end) in enumerate(zip(client.robot.initial, proposal["samples_xyz"])):
                    middle = .5 * (start + end)
                    segment = (np.asarray(end) - start)[:2]
                    direction = np.array([-segment[1], segment[0]]) / np.linalg.norm(segment)
                    if direction @ (-middle[:2]) > 0:
                        direction = -direction
                    expected = middle.copy()
                    expected[:2] += .075 * direction
                    # The planner clamps waypoints, like every OSC reference, into the workspace.
                    expected = np.clip(expected, client.robot.lower[i], client.robot.upper[i])
                    np.testing.assert_allclose(waypoint[i], expected, atol=1e-12)

    def test_pd_all_fingers_and_plan_identity(self):
        client = self.clients[1]
        data = self.trajectory(client)
        response = "```json\n" + json.dumps(data) + "\n```\nReturn " + self.text(client).replace("\n", ", ")
        parsed = client.parse_response(response)
        self.assertIsNotNone(parsed)
        message = pd.create_trajectory_message(data, num_end_effectors=3, plan_id="test")
        self.assertEqual(message.num_trajectories, 2)
        for block in message.trajectories:
            self.assertEqual(block.num_datatypes, 9)
            self.assertEqual(block.num_points, 101)
            self.assertEqual(block.time_vec[-1], 5)
        data["trajectory"][40]["position"][6] += .07
        with self.assertRaises(ValueError):
            client.parse_response("```json\n"+json.dumps(data)+"\n```\n"+self.text(client))

    def test_templates_fill_without_franka_constraints(self):
        for client in self.clients:
            x = np.r_[client.robot.initial.reshape(9), [1,0,0,0,0,0,.052], np.zeros(15)]
            actual = client.parse_controller_state(x)
            for template in (client.prompt_base_template, client.prompt_update_template):
                prompt = client.build_prompt(template, actual, client.parse_controller_state(
                    np.r_[client.robot.initial.reshape(9), [0,0,0,1,0,0,.052], np.zeros(15)]))
                self.assertNotIn("{trifinger workspaces}", prompt)
                self.assertNotIn("{object ", prompt)
                self.assertNotIn("{state}", prompt)
                self.assertIn("sample locations:", prompt)
                self.assertNotIn("sample location: [x, y]", prompt)
                self.assertNotIn("0.085", prompt)
                self.assertNotIn("Franka", prompt)
                self.assertIn("Hard sample workspace limits", prompt)
                self.assertIn("0.003 m inward sample margin", prompt)
                self.assertIn("including unused fingers", prompt)
                bounds = json.loads(prompt.split("Hard sample workspace limits (world XYZ meters, inclusive): ")[1].split("\n")[0])
                np.testing.assert_allclose([b["lower"] for b in bounds], client.robot.sample_lower)
                np.testing.assert_allclose([b["upper"] for b in bounds], client.robot.sample_upper)



class PivotQueryTest(unittest.TestCase):
    def test_both_clients_select_pivot_assets_and_accept_tilted_subgoals(self):
        from model import parameters, support_height
        for controller, configure in ((TrifingerC3Query, configure_parser),
                                      (TrifingerPDQuery, configure_pd)):
            with self.subTest(controller=controller.__name__), tempfile.TemporaryDirectory() as directory:
                args = arguments(configure, "pivot")
                self.assertEqual(Path(args.demo_dir), task_root("pivot"))
                shutil.copytree(task_root("pivot") / "parameters", Path(directory) / "parameters")
                (Path(directory) / "test/results").mkdir(parents=True)
                args.demo_dir = directory
                args.token_log_file = ""
                with contextlib.redirect_stdout(io.StringIO()):
                    client = controller(args)
                self.assertEqual(client.fallback_goals["orientations"], [[0, 1, 0, 0]])
                samples = np.array(parameters("sampling_params.yaml", "pivot")["fixed_sample_locations"])
                samples[:, 2] = .075  # Above the yaw workspace, inside the pivot workspace.
                q = [np.cos(np.pi / 8), np.sin(np.pi / 8), 0, 0]
                response = ("sample locations: " + json.dumps(samples.tolist()) +
                            "\nobject 0 goal orientation: " + json.dumps(q) +
                            "\nobject 0 goal position: " + json.dumps([0, 0, support_height(q)]))
                if controller is TrifingerPDQuery:
                    response += "\n```json\n" + json.dumps({"dt": .05, "trajectory": [
                        {"t": k*.05, "position": samples.reshape(9).tolist(), "velocity": [0]*9}
                        for k in range(100)]}) + "\n```"
                parsed = client.parse_response(response)
                self.assertIsNotNone(parsed)
                self.assertAlmostEqual(parsed["objects_pos"][0][2], .05*np.sqrt(2)+.002)
                invalid = copy.deepcopy(parsed)
                invalid["objects_pos"][0][2] = .052
                with self.assertRaisesRegex(ValueError, "support the oriented cube"):
                    validate_proposal(invalid, client.robot)
                for template in (client.prompt_base_template, client.prompt_update_template):
                    prompt = client.build_prompt(template, {}, None)
                    self.assertIn("Pivot task", prompt)
                    self.assertNotIn("world-yaw", prompt)
                    self.assertNotIn("0.007 m in z", prompt)
                    self.assertNotIn("{trifinger workspaces}", prompt)


class JackQueryTest(unittest.TestCase):
    def test_both_clients_select_jack_assets_and_validate_capsule_geometry(self):
        from model import parameters, jack_distance, jack_support_height, JACK_HALF_LENGTH, JACK_RADIUS
        initial = parameters("sim_params.yaml", "jack")["q_init_objects"][0]
        q0, center = initial[:4], np.array(initial[4:])
        self.assertAlmostEqual(jack_distance(center, q0, center), -JACK_RADIUS)
        self.assertAlmostEqual(jack_support_height(q0), center[2])
        # The upper end of capsule 2 points at fingertip_1.
        tip = center + [0, JACK_HALF_LENGTH * np.sqrt(2 / 3), JACK_HALF_LENGTH / np.sqrt(3)]
        self.assertAlmostEqual(jack_distance(tip + [0, JACK_RADIUS + .01, 0], q0, center), .01)
        for controller, configure in ((TrifingerC3Query, configure_parser),
                                      (TrifingerPDQuery, configure_pd)):
            with self.subTest(controller=controller.__name__), tempfile.TemporaryDirectory() as directory:
                args = arguments(configure, "jack")
                self.assertEqual(Path(args.demo_dir), task_root("jack"))
                shutil.copytree(task_root("jack") / "parameters", Path(directory) / "parameters")
                (Path(directory) / "test/results").mkdir(parents=True)
                args.demo_dir = directory
                args.token_log_file = ""
                with contextlib.redirect_stdout(io.StringIO()):
                    client = controller(args)
                # jack.sdf has no OBJ; distances use its capsules.
                self.assertEqual(client.object_contexts[0]["obj_content"], "")
                self.assertIn(0, client.object_meshes)
                samples = np.array(parameters("sampling_params.yaml", "jack")["fixed_sample_locations"])
                tilt = .2  # About world X, onto two supporting ends.
                q = [np.cos(tilt / 2) * q0[0] - np.sin(tilt / 2) * q0[1],
                     np.cos(tilt / 2) * q0[1] + np.sin(tilt / 2) * q0[0],
                     np.cos(tilt / 2) * q0[2] - np.sin(tilt / 2) * q0[3],
                     np.cos(tilt / 2) * q0[3] + np.sin(tilt / 2) * q0[2]]
                def response(points, height):
                    text = ("sample locations: " + json.dumps(points.tolist()) +
                            "\nobject 0 goal orientation: " + json.dumps(q) +
                            "\nobject 0 goal position: " + json.dumps([0, 0, height]))
                    if controller is TrifingerPDQuery:
                        text += "\n```json\n" + json.dumps({"dt": .05, "trajectory": [
                            {"t": k*.05, "position": points.reshape(9).tolist(), "velocity": [0]*9}
                            for k in range(100)]}) + "\n```"
                    return text
                parsed = client.parse_response(response(samples, jack_support_height(q)))
                self.assertIsNotNone(parsed)
                self.assertGreater(jack_support_height(q), center[2])
                with self.assertRaisesRegex(ValueError, "lowest capsule end"):
                    client.parse_response(response(samples, center[2] + .02))
                # The jack allows sample centers 0.013 m from its surface (a 3 mm
                # gap for the 10 mm fingertip), read from its prompts.
                self.assertEqual(args.min_sample_clearance, .013)
                self.assertEqual(client.load_sample_clearance(client.prompt_base_template), .013)
                near = samples.copy()
                near[0] = tip + [0, JACK_RADIUS + .013, 0]
                self.assertIsNotNone(client.parse_response(response(near, jack_support_height(q))))
                near[0] = tip + [0, JACK_RADIUS + .0125, 0]
                with self.assertRaisesRegex(ValueError, "0.013 m from the jack surface"):
                    client.parse_response(response(near, jack_support_height(q)))
                for template in (client.prompt_base_template, client.prompt_update_template):
                    prompt = client.build_prompt(template, {}, None)
                    self.assertFalse(re.findall(r"\{(?!t,position,velocity\})[^{}\n]{1,60}\}", prompt))
                    self.assertNotIn("cube", prompt.lower())
                    self.assertNotIn("{trifinger workspaces}", prompt)


if __name__ == "__main__":
    unittest.main()
