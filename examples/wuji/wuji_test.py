"""Regression tests for shared multi-actor wire formats and the full Wuji model."""
import copy
import json
from pathlib import Path
import sys
import unittest
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/"sampling_c3"))
import query_LLM as query
import query_LLM_pd as pd
from model import (ROOT, CUBE_SIZE, TIP_RADIUS, HandModel, DiagramBuilder, AddMultibodyPlantSceneGraph,
                   Parser, add_hand)
from query_wuji import validate_stable_subgoal
from parameters import load_parameters


class MessageTest(unittest.TestCase):
    def test_single_and_five_actor_state_roundtrip(self):
        for count in (1, 5):
            positions = np.arange(3*count).reshape(count, 3)/10
            velocities = -positions
            goal = query.create_subgoal_message([[.1, .2, .3], [.4, .5, .6]],
                [[1, 0, 0, 0], [0, 0, 0, 1]], ee_pos=positions, ee_vel=velocities,
                num_end_effectors=count)
            decoded = query.dairlib.lcmt_c3_state.decode(goal.encode())
            parsed = query.parse_state_vector(decoded.state, num_end_effectors=count)
            self.assertEqual(goal.num_states, 6*count+26)
            np.testing.assert_allclose(parsed["ee_positions"], positions)
            np.testing.assert_allclose(parsed["ee_velocities"], velocities)
            np.testing.assert_allclose(parsed["objects"][1]["position_xyz"], [.4, .5, .6])
            self.assertEqual(len(set(goal.state_names)), goal.num_states)
            sample = query.create_sample_message(positions, num_end_effectors=count)
            self.assertEqual(query.dairlib.lcmt_c3_state.decode(sample.encode()).num_states, 3*count)
        self.assertEqual(query.generate_state_names(1)[:3], ["end_effector_x", "end_effector_y", "end_effector_z"])
        with self.assertRaises(ValueError):
            query.create_sample_message([0]*3, num_end_effectors=5)

    def test_all_samples_parsed_and_validated(self):
        samples = [[.03*i, .1, .05] for i in range(5)]
        goals = "object 0 goal orientation: [1,0,0,0]\nobject 0 goal position: [0,0,.05]"
        parsed = query.parse_llm_response("sample locations: " + json.dumps(samples) + "\n" + goals,
                                          num_objects=1, num_end_effectors=5)
        self.assertEqual(parsed["samples_xyz"], samples)
        blob = {"sample locations": samples, "object 0 goal orientation": [1,0,0,0], "object 0 goal position": [0,0,.05]}
        self.assertEqual(query.parse_llm_response(json.dumps(blob), 1, num_end_effectors=5)["samples_xyz"], samples)
        invalid = copy.deepcopy(samples); invalid[4][2] = .8
        valid, reason = query.validate_sample_limits(invalid, [[0,0,1,0,.2]], [0,1])
        self.assertFalse(valid); self.assertIn("4", reason)
        with self.assertRaises(ValueError):
            query.parse_llm_response("sample locations: [[0,0,0]]\n"+goals, 1, num_end_effectors=5)

    def test_multi_pd_trajectory_and_response(self):
        samples = [[.1+i*.01, .2, .03] for i in range(5)]
        data = {"dt": .05, "trajectory": [
            {"t": i*.05, "position": np.ravel(samples).tolist(), "velocity": [0]*15}
            for i in range(100)]}
        msg = pd.create_trajectory_message(data, num_end_effectors=5)
        block = msg.trajectories[0]
        self.assertEqual((block.num_datatypes, block.num_points), (15, 101))
        self.assertEqual(block.time_vec[-1], 5)
        controller = pd.LLMPDQueryController.__new__(pd.LLMPDQueryController)
        controller.num_end_effectors = 5; controller.num_objects = 1; controller.z_height = None
        response = "```json\n"+json.dumps(data)+"\n```\nsample locations: "+json.dumps(samples)
        response += "\nobject 0 goal orientation: [1,0,0,0]\nobject 0 goal position: [0,0,.05]"
        parsed = controller.parse_response(response, num_objects=1)
        self.assertEqual(parsed["samples_xyz"], samples)
        data["trajectory"][2]["velocity"][14] = .1
        with self.assertRaisesRegex(ValueError, "velocity"):
            pd.validate_end_effector_states(data, 5)
        with self.assertRaises(ValueError):
            pd.validate_end_effector_states(data)


class WujiTest(unittest.TestCase):
    def test_initial_flat_and_yaw_support_both_hands(self):
        for side in ("right", "left"):
            model = HandModel(side, with_cube=True)
            cfg = model.config
            for pose in (cfg["initial_q"], cfg["flat_q"]):
                self.assertTrue(np.all(np.asarray(pose) >= model.lower))
                self.assertTrue(np.all(np.asarray(pose) <= model.upper))
            for yaw in np.linspace(0, np.pi, 9):
                model.set_cube([np.cos(yaw/2),0,0,np.sin(yaw/2),*cfg["cube_position"]])
                for fraction in np.linspace(0, 1, 5):
                    model.set_state(np.array(cfg["initial_q"])*(1-fraction)+np.array(cfg["flat_q"])*fraction)
                    self.assertGreater(min(pair.distance for pair, _ in model.non_tip_distances()), model.non_tip_clearance)
            model.set_state(cfg["flat_q"])
            np.testing.assert_allclose(model.positions()[:,2], cfg["palm_top"], atol=2e-5)
            np.testing.assert_allclose(model.effort_limits[:4], [.6,.6,.3,.3])
            sample_q = np.array(cfg["flat_q"])+np.tile([.1,0,.05,.05],5)
            targets = model.positions(sample_q).copy()
            model.set_cube([1,0,0,0,*cfg["cube_position"]])
            path = model.reposition_path(targets)
            np.testing.assert_allclose(model.positions(path[-1]), targets, atol=.0015)
            with self.assertRaises(ValueError):
                model.solve_ik(np.full((5,3), 5.0))
            with self.assertRaises(ValueError):
                model.reposition_path(np.tile(cfg["palm_center"], (5,1)))

    def test_reposition_rejects_crossed_finger_links(self):
        model = HandModel("right", with_cube=True)
        q = np.asarray(model.config["flat_q"])+np.tile([0, 0, .10, .05], 5)
        targets = model.positions(q).copy()
        targets[4] = [model.config["cube_position"][0]-.020,
                      model.config["cube_position"][1]+.034,
                      model.config["palm_top"]+CUBE_SIZE/2+.020]
        with self.assertRaisesRegex(ValueError, "self collision"):
            model.reposition_path(targets)

    def test_stable_subgoals_reject_airborne_tilt_and_unsupported(self):
        cfg = HandModel().config
        valid = {"objects_pos": [[*cfg["cube_position"]]], "objects_quat": [[0,0,0,1]]}
        validate_stable_subgoal(valid, cfg)
        for xyz, quat in (([0,0,1], [1,0,0,0]), (cfg["cube_position"], [.7071,.7071,0,0]),
                          ([1,1,cfg["cube_position"][2]], [1,0,0,0]),
                          ([-.025,.05,cfg["cube_position"][2]], [1,0,0,0])):
            with self.assertRaises(ValueError):
                validate_stable_subgoal({"objects_pos": [xyz], "objects_quat": [quat]}, cfg)



if __name__ == "__main__":
    unittest.main()
