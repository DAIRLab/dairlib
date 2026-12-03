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

def arguments(configure, task="yaw_180", spline=False):
    captured = []
    class Capture:
        def __init__(self, args): captured.append(args)
        def run(self): pass
    argv = ["query", f"--task={task}", "--provider=ollama", "--lcm-url=memq://"]
    if spline:
        argv.append("--spline")
    with patch.object(sys, "argv", argv):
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

    def test_first_context_compacts_meshes_for_both_c3_and_pd(self):
        for client in self.clients:
            with self.subTest(client=type(client).__name__):
                original = copy.deepcopy(client.object_contexts)
                context = dict(original[0], obj_content="v 0.00000 0 0\nvn 0 0 1")
                with patch.object(client, "object_contexts", [context]):
                    first = client.build_system_context(include_obj=True)
                    update = client.build_system_context(include_obj=False)
                self.assertIn("v 0 0 0", first)
                self.assertNotIn("vn 0 0 1", first)
                self.assertIn("compact collision URDF", first)
                self.assertNotIn("<visual>", first)
                self.assertNotIn("trifinger.urdf", update)
                self.assertEqual(client.object_contexts, original)

    def test_reposition_timeout_requeries_once_without_entering_c3(self):
        import threading
        from unittest.mock import Mock
        client = base.LLMQueryController.__new__(base.LLMQueryController)
        client._lock = threading.Lock()
        client._reposition_trigger_event = threading.Event()
        client.prev_is_c3 = False
        client.handled_repositioning = True
        client.broadcaster = Mock(is_broadcasting=True)
        message = base.dairlib.lcmt_sampling_c3_debug()
        message.is_c3_mode = False
        message.mode_switch_reason = 6
        with contextlib.redirect_stdout(io.StringIO()):
            client._on_debug("debug", message.encode())
            self.assertTrue(client._reposition_trigger_event.is_set())
            self.assertFalse(client.prev_is_c3)
            client.broadcaster.stop.assert_called_once()
            client._reposition_trigger_event.clear()
            for _ in range(3):
                client._on_debug("debug", message.encode())
            self.assertFalse(client._reposition_trigger_event.is_set())
            client.broadcaster.stop.assert_called_once()
            message.mode_switch_reason = 0
            client._on_debug("debug", message.encode())
            message.mode_switch_reason = 6
            client._on_debug("debug", message.encode())
            self.assertTrue(client._reposition_trigger_event.is_set())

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
            parsed["samples_xyz"][1][0] = client.robot.sample_upper[1, 0] + .001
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
        # Exceed the expanded box's sample margin and report the coordinate.
        parsed["samples_xyz"][0][0] = .30
        with self.assertRaisesRegex(ValueError, r"Workspace violation: fingertip_1 x=0.3.*0.137"):
            validate_proposal(parsed, self.clients[0].robot)
        valid = "Return " + self.text(self.clients[0]).replace("\n", ", ")
        self.assertIsNotNone(self.clients[0].parse_response(valid))

    def test_reposition_check_matches_rectangular_route(self):
        proposal = {
            "samples_xyz": [[.045, .09, .05], [.079, -.026, .05], [-.08, -.05, .05]],
            "objects_quat": [[2**-.5, 0, 0, 2**-.5]],
            "objects_pos": [[0, 0, .052]],
        }
        import model
        distance = model.parameters("radial_reposition_params.yaml", "yaw_180")["outward_distance"]
        for client in self.clients:
            with self.subTest(client=type(client).__name__):
                validate_proposal(copy.deepcopy(proposal), client.robot)
                # Capture the points passed to the geometry check: the samples,
                # then 51 points per leg (out, across, in).
                with patch.object(model, "cube_distance", wraps=model.cube_distance) as distances:
                    validate_proposal(copy.deepcopy(proposal), client.robot)
                calls = [call.args[0] for call in distances.call_args_list]
                self.assertEqual(len(calls), 1 + 3 * 51)
                first, second = calls[51], calls[102]
                np.testing.assert_allclose(calls[1], client.robot.initial, atol=1e-12)
                np.testing.assert_allclose(calls[52], first, atol=1e-12)
                np.testing.assert_allclose(calls[103], second, atol=1e-12)
                np.testing.assert_allclose(calls[-1], proposal["samples_xyz"], atol=1e-12)
                for i, (start, end) in enumerate(zip(client.robot.initial, proposal["samples_xyz"])):
                    segment = (np.asarray(end) - start)[:2]
                    direction = np.array([-segment[1], segment[0]]) / np.linalg.norm(segment)
                    # The cube center (origin) is on the other side of the line.
                    if direction @ (-start[:2]) > 0:
                        direction = -direction
                    offset = np.r_[distance * direction, 0]
                    np.testing.assert_allclose(first[i], start + offset, atol=1e-12)
                    np.testing.assert_allclose(second[i], np.asarray(end) + offset, atol=1e-12)
                    cross = lambda p: segment[0] * (p[1] - start[1]) - segment[1] * (p[0] - start[0])
                    self.assertLess(cross(first[i][:2]) * cross(np.zeros(2)), 0)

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
                self.assertNotIn("{trifinger workspace intervals}", prompt)
                execution = json.loads(prompt.split("Execution workspace limits (world XYZ meters, fingertip centers): ")[1].split("\n")[0])
                np.testing.assert_allclose([x["lower"] for x in execution], client.robot.lower)
                np.testing.assert_allclose([x["upper"] for x in execution], client.robot.upper)
                self.assertNotIn("{object ", prompt)
                self.assertNotIn("{state}", prompt)
                self.assertIn("sample locations:", prompt)
                self.assertNotIn("sample location: [x, y]", prompt)
                self.assertIn("extending 0.14 m independently in X and Y", prompt)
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
                samples[:, 2] = .075  # Reachable height within the expanded workspace.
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


class RepositionScheduleTest(unittest.TestCase):
    def test_crossing_paths_can_be_staggered(self):
        import model

        current = np.array([[-.12, .02, .06], [-.02, -.04, .06], [-.25, -.28, .06]])
        samples = np.array([[.12, .02, .06], [-.02, .08, .06], [-.25, -.26, .06]])
        knots = model.reposition_knots(current, samples, [-.15, -.15, 0],
                                      "jack", current)
        self.assertFalse(model._sweeps_clear(knots[0][0], knots[1][0],
                                            knots[0][1], knots[1][1]))
        self.assertTrue(model.has_reposition_schedule((current, *knots, samples)))

    def test_finger_stalks_must_stay_clear(self):
        import model

        robot = model.RobotModel("jack")
        plant, context = robot.plant, robot.context
        # The analytic elbow-out knee matches forward kinematics.
        rng = np.random.default_rng(2)
        checked = 0
        while checked < 20:
            target = rng.uniform(robot.sample_lower, robot.sample_upper)
            try:
                q = robot.solve_ik(target)
            except ValueError:
                continue
            checked += 1
            plant.SetPositions(context, q)
            for finger, suffix in enumerate((0, 120, 240)):
                knee = plant.EvalBodyPoseInWorld(
                    context, plant.GetBodyByName(f"finger_lower_link_{suffix}")).translation()
                tip = plant.EvalBodyPoseInWorld(
                    context, plant.GetBodyByName(model.TIPS[finger])).translation()
                np.testing.assert_allclose(model.elbow_out_knee(finger, tip)[0], knee, atol=1e-9)
        # Fingertips 0.18 m apart, but finger 1's lower link lies across
        # finger 0's tip: no reset can end there.
        current = np.array([[-.12, 0, .06], [0, -.06, .06], [-.25, -.28, .06]])
        samples = np.array([[.12, 0, .06], [0, .14, .06], [-.25, -.26, .06]])
        self.assertGreater(np.linalg.norm(samples[0] - samples[1]), .18)
        self.assertLess(model.stalk_clearance(0, samples[0], 1, samples[1]), 0)
        knots = model.reposition_knots(current, samples, [-.15, -.15, 0], "jack", current)
        self.assertFalse(model.has_reposition_schedule((current, *knots, samples)))
        # Fingertip paths alone allow moving together, but finger 1's out leg
        # passes under finger 0's lower link, so finger 1 must wait.
        path = [np.array(corner).reshape(3, 3) for corner in (
            [.0598, .0922, .0681, .0215, .0577, .0381, -.0871, -.0333, .1042],
            [.1030, .1174, .0681, .0350, .1058, .0381, -.1108, .0107, .1042],
            [.0341, .2356, .0706, .2425, .0475, .1096, -.0065, .0668, .0303],
            [-.0091, .2104, .0706, .2290, -.0006, .1096, .0172, .0228, .0303])]
        self.assertTrue(all(model._sweeps_clear(path[k][i], path[k + 1][i], path[k][j], path[k + 1][j])
                            for k in range(3) for i in range(3) for j in range(i)))
        self.assertFalse(model._stalk_sweeps_clear(model._stalk_sweep(0, path[0][0], path[1][0]),
                                                   model._stalk_sweep(1, path[0][1], path[1][1]), 0))
        self.assertTrue(model.has_reposition_schedule(path))
        # The capsule model bounds a dense sampling of its own capsules.
        a, b = model._stalks(0, path[0][0])[0], model._stalks(1, path[1][1])[0]
        dense = min(np.linalg.norm(p - q) - ra - rb
                    for u, ra in enumerate(model.STALK_RADII) for v, rb in enumerate(model.STALK_RADII)
                    for p in np.linspace(a[u], a[u + 1], 60) for q in np.linspace(b[v], b[v + 1], 60))
        self.assertAlmostEqual(model.stalk_clearance(0, path[0][0], 1, path[1][1]), dense, delta=5e-4)


class ElbowOutTest(unittest.TestCase):
    def test_ik_and_reposition_knots_keep_the_knee_bent_outward(self):
        import model

        robot = model.RobotModel("jack")
        plant, context = robot.plant, robot.context
        knees = [plant.GetJointByName(name).position_start() for name in model.KNEE_JOINTS]
        plant.SetPositions(context, robot.initial_q)
        for finger, suffix in enumerate((0, 120, 240)):
            shoulder = plant.EvalBodyPoseInWorld(
                context, plant.GetBodyByName(f"finger_middle_link_{suffix}")).translation()
            np.testing.assert_allclose(shoulder, model.finger_shoulder(finger), atol=1e-9)
        # IK keeps every knee (the joint closest to the tip) bent outward.
        q = robot.solve_ik(robot.initial.reshape(9))
        self.assertTrue(np.all(q[knees] <= model.KNEE_LIMIT + 1e-6))
        # A sample beyond the elbow-out reach is rejected, naming the shoulders.
        far = robot.initial.copy()
        far[0] = model.finger_shoulder(0) + (model.ELBOW_OUT_REACH + .005) * np.array([0, .6, -.8])
        if np.all(far[0] >= robot.sample_lower[0]) and np.all(far[0] <= robot.sample_upper[0]):
            with self.assertRaisesRegex(ValueError, "elbow"):
                robot.solve_ik(far.reshape(9))
        # Reposition knots stay within reach; the outward offset is shortened
        # only where the full offset would exceed it.
        rng = np.random.default_rng(4)
        shortened = 0
        distance = model.parameters("radial_reposition_params.yaml", "jack")["outward_distance"]
        for _ in range(300):
            current, samples = (np.empty((3, 3)) for _ in range(2))
            for finger in range(3):
                for points in (current, samples):
                    while True:
                        p = rng.uniform(robot.lower[finger], robot.upper[finger])
                        if np.linalg.norm(p - model.finger_shoulder(finger)) <= model.ELBOW_OUT_REACH:
                            break
                    points[finger] = p
            knots = model.reposition_knots(current, samples, [*rng.uniform(-.03, .03, 2), 0],
                                           "jack", robot.initial)
            for finger in range(3):
                shoulder = model.finger_shoulder(finger)
                reach = [np.linalg.norm(k[finger] - shoulder) for k in knots]
                self.assertLessEqual(max(reach), model.ELBOW_OUT_REACH + 1e-9)
                if np.linalg.norm(knots[0][finger] - current[finger]) < distance - 1e-9:
                    shortened += 1
                    self.assertAlmostEqual(max(reach), model.ELBOW_OUT_REACH, places=9)
        self.assertGreater(shortened, 0)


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
                def response(points, height, xy=(0, 0)):
                    text = ("sample locations: " + json.dumps(points.tolist()) +
                            "\nobject 0 goal orientation: " + json.dumps(q) +
                            "\nobject 0 goal position: " + json.dumps([*xy, height]))
                    if controller is TrifingerPDQuery:
                        text += "\n```json\n" + json.dumps({"dt": .05, "trajectory": [
                            {"t": k*.05, "position": points.reshape(9).tolist(), "velocity": [0]*9}
                            for k in range(100)]}) + "\n```"
                    return text
                parsed = client.parse_response(response(samples, jack_support_height(q)))
                self.assertIsNotNone(parsed)
                self.assertGreater(jack_support_height(q), center[2])
                self.assertIsNotNone(client.parse_response(
                    response(samples, jack_support_height(q), xy=(.04, .04))))
                with self.assertRaisesRegex(ValueError, "lowest capsule end"):
                    client.parse_response(response(samples, center[2] + .02))
                with patch.object(client, "airborne_goals", True):
                    lifted = client.parse_response(response(samples, .08))
                    self.assertAlmostEqual(lifted["objects_pos"][0][2], .08)
                    with self.assertRaisesRegex(ValueError, "below the ground"):
                        client.parse_response(response(samples, .001))
                    rendered = client.build_prompt(client.prompt_base_template, {}, None)
                    self.assertIn("Airborne jack task", rendered)
                    self.assertIn("model-origin world z is 0.08 m", rendered)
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

                # A near-contact starting fingertip must be checked against
                # the noisy pose sent to the LLM, even if C3_ACTUAL changes
                # during generation. Both adapters use this frozen snapshot.
                import model
                noisy_center = center + np.array([.001, 0, 0])
                current = client.robot.initial.copy()
                current[0] = noisy_center + model.rotation_matrix(q0) @ np.array(
                    [JACK_HALF_LENGTH, JACK_RADIUS + .002, 0])
                prompt_state = client.parse_controller_state(np.r_[
                    current.reshape(9), q0, noisy_center, np.zeros(15)])
                client.build_prompt(client.prompt_base_template, prompt_state, None)
                snapshot = copy.deepcopy(prompt_state)
                request_parser = client.response_parser_for_request(prompt_state)
                # Simulate a later true/sim pose and mutation of the caller's
                # dictionary. Neither may replace the request's noisy state.
                from types import SimpleNamespace
                client.latest_actual_msg = SimpleNamespace(state=np.r_[
                    client.robot.initial.reshape(9), q0, center, np.zeros(15)])
                prompt_state["objects"][0]["position_xyz"][0] += .1
                client.build_prompt(client.prompt_update_template,
                                    client.parse_controller_state(client.latest_actual_msg.state), None)
                with patch.object(model, "jack_distance", wraps=model.jack_distance) as distances:
                    with self.assertRaisesRegex(ValueError, "Repositioning path intersects the jack.*0.003 m"):
                        request_parser(response(samples, jack_support_height(q)))
                self.assertGreater(len(distances.call_args_list), 1)
                for call in distances.call_args_list:
                    np.testing.assert_allclose(call.args[1], snapshot["objects"][0]["quaternion_wxyz"])
                    np.testing.assert_allclose(call.args[2], snapshot["objects"][0]["position_xyz"])
                np.testing.assert_allclose(distances.call_args_list[1].args[0], current)


class JackPromptRenderingTest(unittest.TestCase):
    def test_all_six_templates_render_live_state_goals_history_and_mode(self):
        from model import parameters
        for controller, configure, spline in (
                (TrifingerC3Query, configure_parser, False),
                (TrifingerPDQuery, configure_pd, False),
                (TrifingerPDQuery, configure_pd, True)):
            with self.subTest(controller=controller.__name__, spline=spline), tempfile.TemporaryDirectory() as directory:
                args = arguments(configure, "jack", spline=spline)
                shutil.copytree(task_root("jack") / "parameters", Path(directory) / "parameters")
                args.demo_dir = directory
                args.token_log_file = ""
                if controller is TrifingerPDQuery:
                    args.trajectory_json_file = str(Path(directory) / "trajectory.json")
                with contextlib.redirect_stdout(io.StringIO()):
                    client = controller(args)
                initial = parameters("sim_params.yaml", "jack")["q_init_objects"][0]
                state = np.r_[client.robot.initial.reshape(9), initial, np.linspace(.001, .015, 15)]
                actual = client.parse_controller_state(state)
                goal = client.parse_controller_state(np.r_[client.robot.initial.reshape(9),
                    [1, 0, 0, 0, .0312, -.0234, .06], np.zeros(15)])
                for template in (client.prompt_base_template, client.prompt_update_template):
                    rendered = client.build_prompt(template, actual, goal)
                    placeholders = set(re.findall(r"\{([A-Za-z][^{}\n]{0,70})\}", rendered))
                    self.assertFalse(placeholders - {"t,position", "t,position,velocity"}, placeholders)
                    self.assertIn("[0.0312, -0.0234, 0.0600]", rendered)
                    self.assertIn(json.dumps(actual), rendered)
                    self.assertIn("Configured object count: 1", rendered)
                    self.assertIn("exactly 3 lines", rendered)
                    self.assertIn("sample locations: [[x1,y1,z1],[x2,y2,z2],[x3,y3,z3]]", rendered)
                    self.assertEqual(client.load_sample_clearance(template), .013)
                    if controller is TrifingerC3Query:
                        self.assertIn("C3 mode: return only the three sample/subgoal lines", rendered)
                    elif spline:
                        self.assertIn("exactly 20 spline knots", rendered)
                        self.assertIn("last knot at 4.75 s is held until 5 s", rendered)
                    else:
                        self.assertIn("exactly 100 trajectory records", rendered)
                # Exercise a real parsed proposal and publication hook, without
                # sending LCM messages or calling an LLM provider.
                samples = parameters("sampling_params.yaml", "jack")["fixed_sample_locations"]
                response = ("sample locations: " + json.dumps(samples) +
                            "\nobject 0 goal orientation: " + json.dumps(initial[:4]) +
                            "\nobject 0 goal position: " + json.dumps(initial[4:]))
                if controller is TrifingerPDQuery:
                    trajectory = ({"knot_dt": .25, "knots": [
                        {"t": k*.25, "position": np.ravel(samples).tolist()} for k in range(20)]}
                        if spline else {"dt": .05, "trajectory": [
                            {"t": k*.05, "position": np.ravel(samples).tolist(), "velocity": [0]*9}
                            for k in range(100)]})
                    response += "\n```json\n" + json.dumps(trajectory) + "\n```"
                parsed = client.parse_response(response)
                sample_msg = base.create_sample_message(samples, num_end_effectors=3)
                subgoal_msg = base.create_subgoal_message(parsed["objects_pos"], parsed["objects_quat"],
                    ee_pos=samples, num_end_effectors=3)
                with patch.object(client.broadcaster, "start_broadcasting"):
                    client.publish_llm_messages(parsed, sample_msg, subgoal_msg)
                # Each subsequent prompt uses a fresh observation while keeping
                # the last published command as history, including after a reset.
                updated = copy.deepcopy(actual)
                updated["objects"][0]["position_xyz"][0] = .0123
                rendered = client.build_prompt(client.prompt_update_template, updated, goal)
                self.assertIn("0.0123", rendered)
                if "{execution history}" in (task_root("jack") /
                        ("model_prompt_pd_spline_update.txt" if spline else "model_prompt_update.txt")).read_text():
                    if controller is TrifingerC3Query or spline:
                        self.assertIn("published_samples_xyz", rendered)
                        self.assertIn("execution and success are not confirmed", rendered)
                self.assertEqual(client._execution_history[0]["observed_before_request"], actual)
                self.assertEqual(client._prompt_actual_state, updated)


class AnythingParityTest(unittest.TestCase):
    def test_all_modes_render_compact_context_history_and_frozen_clearance_state(self):
        from types import SimpleNamespace
        from model import parameters
        from prompt_geometry import compact_obj
        for controller, configure, spline in (
                (TrifingerC3Query, configure_parser, False),
                (TrifingerPDQuery, configure_pd, False),
                (TrifingerPDQuery, configure_pd, True)):
            with self.subTest(controller=controller.__name__, spline=spline), tempfile.TemporaryDirectory() as directory:
                args = arguments(configure, "anything", spline=spline)
                shutil.copytree(task_root("anything") / "parameters", Path(directory) / "parameters")
                args.demo_dir, args.token_log_file = directory, ""
                if controller is TrifingerPDQuery:
                    args.trajectory_json_file = str(Path(directory) / "trajectory.json")
                with contextlib.redirect_stdout(io.StringIO()):
                    client = controller(args)
                self.assertFalse(client.airborne_goals)
                originals = copy.deepcopy(client.object_contexts)
                geometry = client.build_system_context()
                self.assertIn("compact collision URDF", geometry)
                self.assertNotIn("<visual>", geometry.split("compact collision URDF", 1)[1].split("Fingertip pads", 1)[0])
                for obj in originals:
                    self.assertTrue(obj["collision_meshes"])
                    for mesh in obj["collision_meshes"]:
                        self.assertIn(compact_obj(mesh["content"]), geometry)
                self.assertEqual(client.object_contexts, originals)
                initial = parameters("sim_params.yaml", "anything")["q_init_objects"][0]
                true_state = np.r_[client.robot.initial.reshape(9), initial, np.zeros(15)]
                noisy_state = true_state.copy()
                noisy_state[13:16] += [.002, -.001, .0005]
                actual = client.parse_controller_state(noisy_state)
                goal = client.parse_controller_state(true_state)
                client._execution_history = [{"published_samples_xyz": client.robot.initial.tolist(),
                                              "status": "published proposal; execution and success are not confirmed"}]
                for template in (client.prompt_base_template, client.prompt_update_template):
                    rendered = client.build_prompt(template, actual, goal)
                    placeholders = set(re.findall(r"\{([A-Za-z][^{}\n]{0,70})\}", rendered))
                    self.assertFalse(placeholders - {"t,position", "t,position,velocity"}, placeholders)
                    self.assertIn(json.dumps(actual), rendered)
                    self.assertNotIn("Airborne jack task", rendered)
                    self.assertEqual(client.load_sample_clearance(template), .013)
                if "{execution history}" in client.prompt_update_template:
                    self.assertIn("published_samples_xyz", rendered)
                snapshot = copy.deepcopy(actual)
                request_parser = client.response_parser_for_request(actual)
                client.latest_actual_msg = SimpleNamespace(state=true_state)
                actual["objects"][0]["position_xyz"][0] += .1
                later_state = true_state.copy()
                later_state[13] += .05  # Object moves 5 cm while the response is pending.
                client.latest_actual_msg = SimpleNamespace(state=later_state)
                client.build_prompt(client.prompt_update_template,
                                    client.parse_controller_state(later_state), goal)
                samples = client.robot.initial.tolist()
                response = ("sample locations: " + json.dumps(samples) +
                            "\nobject 0 goal orientation: " + json.dumps(initial[:4]) +
                            "\nobject 0 goal position: " + json.dumps(initial[4:]))
                if controller is TrifingerPDQuery:
                    trajectory = ({"knot_dt": .25, "knots": [
                        {"t": k*.25, "position": np.ravel(samples).tolist()} for k in range(20)]}
                        if spline else {"dt": .05, "trajectory": [
                            {"t": k*.05, "position": np.ravel(samples).tolist(), "velocity": [0]*9}
                            for k in range(100)]})
                    response += "\n```json\n" + json.dumps(trajectory) + "\n```"
                # Force a 2 mm path clearance after the endpoint-clearance
                # check. Verify every distance query uses the noisy request
                # snapshot, not the later true state or mutated caller data.
                with patch.object(client.robot.object, "distance", side_effect=[
                        np.full(3, .1), np.array([.002, .1, .1])]) as distances:
                    with self.assertRaisesRegex(ValueError, "Repositioning path intersects the object.*0.003 m"):
                        request_parser(response)
                self.assertEqual(distances.call_count, 2)
                for call in distances.call_args_list:
                    np.testing.assert_allclose(call.args[1], snapshot["objects"][0]["quaternion_wxyz"])
                    np.testing.assert_allclose(call.args[2], snapshot["objects"][0]["position_xyz"])
                # A retry's endpoint rejection also keeps the original pose.
                with patch.object(client.robot.object, "distance", return_value=np.array([.012, .1, .1])) as distances:
                    with self.assertRaisesRegex(ValueError, "at least 0.013 m"):
                        request_parser(response)
                np.testing.assert_allclose(distances.call_args.args[2], snapshot["objects"][0]["position_xyz"])


if __name__ == "__main__":
    unittest.main()
