#include <algorithm>
#include <random>
#include <set>
#include <gtest/gtest.h>

#include "dairlib/lcmt_radio_out.hpp"
#include "examples/trifinger_LLM/trifinger_utils.h"
#include "systems/visualization/c3_inspector.h"
#include "examples/sampling_c3/goal_generator.h"
#include "drake/systems/analysis/simulator.h"
#include "drake/systems/framework/diagram_builder.h"

namespace dairlib::trifinger_llm {
TEST(Trifinger, PivotUsesTopCornerContactsAndExpandedWorkspace) {
  Settings s("", "pivot");
  EXPECT_TRUE(s.final.segment<4>(9).isApprox(Eigen::Vector4d(0, 1, 0, 0)));
  EXPECT_NEAR(s.initial_tips[4], -.03, 1e-8);
  EXPECT_NEAR(s.upper[0] - s.initial_tips[0], .14, 1e-10);
  EXPECT_NEAR(s.lower[2], .015, 1e-10);
  EXPECT_NEAR(s.upper[2], 2 * (.0625 / std::sqrt(3.) + .025) * 2 / 3 + .04, 1e-10);
  EXPECT_NEAR(s.lower[3] - s.initial_tips[3], -.14, 1e-10);
  EXPECT_NEAR(s.upper[6] - s.initial_tips[6], .14, 1e-10);
  TrifingerLlmController planner(s);
  ASSERT_EQ(planner.model.pairs.size(), 4);
  EXPECT_EQ(planner.model.pairs.back().size(), 8);
  // Start at a measured sample to exercise a real 44-ray C3 solve after
  // the shared reposition gate has completed both stages.
  VectorXd measured = s.final;
  measured.segment<4>(9) = Eigen::Vector4d(1, 0, 0, 0);
  VectorXd target = s.final;
  target.segment<4>(9) = Eigen::Vector4d(std::cos(M_PI / 8),
                                       std::sin(M_PI / 8), 0, 0);
  target[15] = .05 * std::sqrt(2.) + .002;
  ASSERT_TRUE(planner.SetSubgoal(target));
  ASSERT_TRUE(planner.SetSample(s.initial_tips));
  planner.Update(measured, .01);
  for (int knot = 0; knot < 2; ++knot) {  // out, then across
    measured.head(9) = planner.knot(knot);
    planner.Update(measured, .06 + .02 * knot);
  }
  measured.head(9) = s.initial_tips;
  planner.Update(measured, .11);
  ASSERT_TRUE(planner.active());
  const LcmTrajectory output(planner.tracking().saved_traj);
  const auto& positions = output.GetTrajectory("end_effector_position_target");
  EXPECT_EQ(positions.datapoints.rows(), 9);
  EXPECT_TRUE(positions.datapoints.allFinite());
  for (int i = 0; i < positions.datapoints.cols(); ++i)
    EXPECT_TRUE(InWorkspace(s, positions.datapoints.col(i), 2e-5));
  Control osc(s);
  ASSERT_TRUE(osc.SetReference(planner.tracking()));
  EXPECT_TRUE(osc.Compute(s.sim.q_init_franka, VectorXd::Zero(9), .11).allFinite());
  EXPECT_TRUE(osc.success());
}
TEST(Trifinger, DuckBunnyAndBinocularGoalsRequireChangingSupport) {
  for (const auto& name : {"rubber_duck", "bunny", "binoculars"}) {
    const auto poses = Load<StablePoses>(std::string(kRoot) +
        "anything/urdf/" + name + "/" + name + "_stable_poses.yaml");
    ASSERT_TRUE(poses.goal_pose_indices.has_value());
    ASSERT_EQ(poses.goal_pose_indices->size(), 2);
    const auto& q0 = poses.orientations.front();
    const auto up = Eigen::Quaterniond(q0[0], q0[1], q0[2], q0[3])
                        .normalized().toRotationMatrix().row(2).eval();
    for (int index : *poses.goal_pose_indices) {
      const auto& q = poses.orientations.at(index);
      const auto goal_up = Eigen::Quaterniond(q[0], q[1], q[2], q[3])
                              .normalized().toRotationMatrix().row(2).eval();
      EXPECT_GT((goal_up - up).norm(), 2 * std::sin(.1 / 2));
      if (std::string(name) != "binoculars") EXPECT_GT(std::abs(goal_up[1]), .8);
    }
  }
  // Exercise the shared C3/PD sampler against the active catalogue, including
  // a custom initial rest and yaw rather than assuming catalogue entry zero.
  const auto poses = Load<StablePoses>(std::string(kRoot) +
      "anything/parameters/stable_poses.yaml");
  Settings settings("", "anything");
  for (const auto& name : {"rubber_duck", "bunny", "binoculars"}) {
    settings.controller.base_names[0] = name;
    for (const auto& q : poses.orientations) {
      const auto initial = Eigen::Quaterniond(Eigen::AngleAxisd(.7, Vector3d::UnitZ())) *
          Eigen::Quaterniond(q[0], q[1], q[2], q[3]).normalized();
      bool has_alternative = false;
      for (int i = 0; i < poses.orientations.size(); ++i) {
        if (poses.goal_pose_indices &&
            std::find(poses.goal_pose_indices->begin(), poses.goal_pose_indices->end(), i) ==
                poses.goal_pose_indices->end()) continue;
        const auto& candidate = poses.orientations[i];
        const auto up = Eigen::Quaterniond(candidate[0], candidate[1], candidate[2], candidate[3])
                            .normalized().toRotationMatrix().row(2).eval();
        const bool side_ok = std::string(name) == "binoculars" || std::abs(up[1]) > .8;
        has_alternative |= side_ok &&
            (up - initial.toRotationMatrix().row(2)).norm() >= 2 * std::sin(.1 / 2);
      }
      settings.sim.q_init_objects[0].head<4>() << initial.w(), initial.x(), initial.y(), initial.z();
      if (!has_alternative) {
        EXPECT_THROW(RandomizeFinalGoal(&settings, 0), std::exception);
        continue;
      }
      for (unsigned seed = 0; seed < 32; ++seed) {
        RandomizeFinalGoal(&settings, seed);
        const auto goal = Eigen::Quaterniond(settings.final[9], settings.final[10],
            settings.final[11], settings.final[12]).normalized().toRotationMatrix();
        EXPECT_GE((goal.row(2) - initial.toRotationMatrix().row(2)).norm(),
                  2 * std::sin(.1 / 2));
        if (std::string(name) != "binoculars") EXPECT_GT(std::abs(goal(2, 1)), .8);
      }
    }
  }
}
TEST(Trifinger, ElephantFinalGoalsAreOnlyTheTwoSidesWithArbitraryYaw) {
  const auto poses = Load<StablePoses>(std::string(kRoot) +
      "anything/urdf/elephant/elephant_stable_poses.yaml");
  ASSERT_TRUE(poses.goal_pose_indices.has_value());
  ASSERT_EQ(poses.goal_pose_indices->size(), 2);
  std::set<int> signs;
  for (int index : *poses.goal_pose_indices) {
    const auto& q = poses.orientations.at(index);
    const auto up = Eigen::Quaterniond(q[0], q[1], q[2], q[3])
                        .normalized().toRotationMatrix().row(2).eval();
    EXPECT_GT(std::abs(up[1]), .9);
    signs.insert(up[1] > 0 ? 1 : -1);
    EXPECT_NEAR(poses.heights.at(index), .031, .003);
  }
  EXPECT_EQ(signs, std::set<int>({-1, 1}));
  Settings settings("", "anything");
  if (settings.controller.base_names.at(0) != "elephant") return;
  const auto start = settings.sim.q_init_objects.at(0);
  EXPECT_GT(Eigen::Quaterniond(start[0], start[1], start[2], start[3])
                .normalized().toRotationMatrix()(2, 2), .99);
  std::set<std::pair<int, int>> yaw_bins;
  for (unsigned seed = 0; seed < 128; ++seed) {
    RandomizeFinalGoal(&settings, seed);
    const int index = settings.final_orientation_index;
    ASSERT_TRUE(index == poses.goal_pose_indices->at(0) || index == poses.goal_pose_indices->at(1));
    const auto& q = poses.orientations[index];
    const auto nominal = Eigen::Quaterniond(q[0], q[1], q[2], q[3]).normalized().toRotationMatrix();
    const auto goal = Eigen::Quaterniond(settings.final[9], settings.final[10], settings.final[11], settings.final[12])
                          .normalized().toRotationMatrix();
    EXPECT_TRUE(goal.row(2).isApprox(nominal.row(2), 1e-10));
    EXPECT_DOUBLE_EQ(settings.final[15], poses.heights[index]);
    const Eigen::Matrix3d yaw = goal * nominal.transpose();
    const double angle = std::atan2(yaw(1, 0), yaw(0, 0)) + M_PI;
    yaw_bins.emplace(index, std::min(3, int(angle / (M_PI / 2))));
  }
  EXPECT_EQ(yaw_bins.size(), 8);  // Both sides cover every yaw quadrant.
}
TEST(Trifinger, AirborneGoalOverridesKeepSeededXYAndRequestedOrientation) {
  const Settings initial("", "jack");
  for (unsigned seed = 0; seed < 16; ++seed) {
    Settings grounded = initial;
    RandomizeFinalGoal(&grounded, seed);
    Settings airborne = grounded;
    OverrideFinalGoal(&airborne, .08, false);
    EXPECT_EQ(airborne.final.segment<4>(9), grounded.final.segment<4>(9));
    EXPECT_EQ(airborne.final.segment<2>(13), grounded.final.segment<2>(13));
    EXPECT_DOUBLE_EQ(airborne.final[15], .08);
    EXPECT_FALSE(airborne.controller.goal_params.only_use_xy_position);
    EXPECT_EQ(airborne.sim.q_init_objects[0], initial.sim.q_init_objects[0]);
    OverrideFinalGoal(&airborne, .08, true);
    EXPECT_TRUE(airborne.final.segment<4>(9).isApprox(
        initial.sim.q_init_objects[0].head<4>().normalized(), 1e-12));
    EXPECT_EQ(airborne.final.segment<2>(13), grounded.final.segment<2>(13));
    EXPECT_DOUBLE_EQ(airborne.final[15], .08);
    const auto unchanged = grounded.final;
    OverrideFinalGoal(&grounded, -1, false);
    EXPECT_EQ(grounded.final, unchanged);
  }
}
TEST(Trifinger, JackGoalsRequireTiltFromEveryInitialStanceAndYaw) {
  const Settings original("", "jack");
  // Collect all eight stable stances without depending on the current start.
  const auto& poses = kNominalOrientationsJack;
  for (const auto& nominal : poses) {
    for (double yaw : {0., .7, 2.4}) {
      Settings settings = original;
      const auto initial = Eigen::Quaterniond(Eigen::AngleAxisd(yaw, Vector3d::UnitZ())) * nominal;
      settings.sim.q_init_objects[0].head<4>() << initial.w(), initial.x(), initial.y(), initial.z();
      std::set<int> selected;
      for (unsigned seed = 0; seed < 128; ++seed) {
        RandomizeFinalGoal(&settings, seed);
        const auto goal = Eigen::Quaterniond(settings.final[9], settings.final[10],
            settings.final[11], settings.final[12]).normalized().toRotationMatrix();
        EXPECT_GT((goal.row(2) - initial.toRotationMatrix().row(2)).norm(), .1);
        selected.insert(settings.final_orientation_index);
      }
      EXPECT_EQ(selected.size(), poses.size() - 1);
    }
  }
}
TEST(Trifinger, JackUsesJacktoyContactsAndStableRandomGoals) {
  Settings s("", "jack");
  const VectorXd expected_tips = (VectorXd(9) << 0, .12, .08, .104, -.06, .08,
                                  -.104, -.06, .08)
                                     .finished();
  EXPECT_TRUE(s.initial_tips.isApprox(expected_tips, 1e-8));
  const double rest = (.0625 / std::sqrt(3.) + .025) * 2 / 3;
  const VectorXd& start = s.sim.q_init_objects.at(0);
  const Eigen::Quaterniond initial(start[0], start[1], start[2], start[3]);
  for (unsigned seed = 0; seed < 32; ++seed) {
    Settings random = s;
    RandomizeFinalGoal(&random, seed);
    const Eigen::Quaterniond goal(random.final[9], random.final[10],
                                  random.final[11], random.final[12]);
    // Stable: the body diagonal is vertical, resting on three capsule ends.
    EXPECT_NEAR(goal.norm(), 1, 1e-9);
    EXPECT_TRUE(goal.toRotationMatrix().row(2).cwiseAbs().isApprox(
        Eigen::RowVector3d::Constant(1 / std::sqrt(3.)), 1e-6));
    EXPECT_NEAR(random.final[15], rest, 1e-9);
    EXPECT_LE(random.final.segment<2>(13).cwiseAbs().maxCoeff(), .03);
    EXPECT_LE(random.final.segment<2>(13).norm(), .05);
    EXPECT_GT(goal.angularDistance(initial), .5);
    // XY translation and world yaw cannot change body-frame up.
    EXPECT_GT((goal.toRotationMatrix().row(2) - initial.toRotationMatrix().row(2)).norm(), .1);
    EXPECT_TRUE(random.final.head(9).isApprox(s.initial_tips));
    Settings repeated = s;
    RandomizeFinalGoal(&repeated, seed);
    EXPECT_EQ(repeated.final, random.final);
  }
  RandomizeFinalGoal(&s, 7);
  TrifingerLlmController planner(s);
  ASSERT_EQ(planner.model.pairs.size(), 4);
  for (int i = 0; i < 3; ++i) EXPECT_EQ(planner.model.pairs[i].size(), 3);
  EXPECT_EQ(planner.model.pairs.back().size(), 6);
  // Enter C3 from the initial jack pose through the shared reposition gate.
  VectorXd measured = VectorXd::Zero(31);
  measured.head(9) = s.initial_tips;
  measured.segment<7>(9) = start;
  ASSERT_TRUE(planner.SetSubgoal(s.final));
  ASSERT_TRUE(planner.SetSample(s.initial_tips));
  planner.Update(measured, .01);
  for (int knot = 0; knot < 2; ++knot) {  // out, then across
    measured.head(9) = planner.knot(knot);
    planner.Update(measured, .06 + .02 * knot);
  }
  measured.head(9) = s.initial_tips;
  planner.Update(measured, .11);
  ASSERT_TRUE(planner.active());
  const LcmTrajectory output(planner.tracking().saved_traj);
  const auto& positions = output.GetTrajectory("end_effector_position_target");
  EXPECT_TRUE(positions.datapoints.allFinite());
  for (int i = 0; i < positions.datapoints.cols(); ++i)
    EXPECT_TRUE(InWorkspace(s, positions.datapoints.col(i), 2e-5));
}
TEST(Trifinger, JackManualStartTopplesOnceAndWaitsForStart) {
  Settings s("", "jack");
  const Eigen::Matrix<double, 7, 1> start = s.sim.q_init_objects.at(0);
  const Eigen::Matrix3d R0 =
      Eigen::Quaterniond(start[0], start[1], start[2], start[3]).toRotationMatrix();
  const double half = .0625 * 2 / 3, rest = (.0625 / std::sqrt(3.) + .025) * 2 / 3;
  std::set<int> stances;
  for (int arm = 0; arm < 3; ++arm) {
    const auto goal = ToppleJack(start, arm);
    const Eigen::Matrix3d R1 =
        Eigen::Quaterniond(goal[0], goal[1], goal[2], goal[3]).toRotationMatrix();
    // A stable stance at the start's resting height...
    EXPECT_TRUE(R1.row(2).cwiseAbs().isApprox(
        Eigen::RowVector3d::Constant(1 / std::sqrt(3.)), 1e-9));
    EXPECT_NEAR(goal[6], rest, 1e-9);
    // ...that shares exactly the two other arms' ground ends, which stay put.
    int stance = 0;
    for (int i = 0; i < 3; ++i) {
      const bool flipped = (R0(2, i) > 0) != (R1(2, i) > 0);
      EXPECT_EQ(flipped, i == arm);
      if (i == arm) continue;
      const double sign = R0(2, i) > 0 ? -1 : 1;
      EXPECT_TRUE((start.tail<3>() + half * sign * R0.col(i))
                      .isApprox(goal.tail<3>() + half * sign * R1.col(i), 1e-9));
      stance |= (R1(2, i) > 0) << i;
    }
    stances.insert(stance | ((R1(2, arm) > 0) << arm));
  }
  EXPECT_EQ(stances.size(), 3);
  // Preview clearance: a fingertip touching an arm's tip or side is at zero.
  const double tip = .01, radius = .025 * 2 / 3;
  EXPECT_NEAR(JackClearance(start, start.tail<3>() +
                                       (half + radius + tip) * R0.col(0)), 0, 1e-12);
  EXPECT_NEAR(JackClearance(start, start.tail<3>() + .9 * half * R0.col(2) +
                                       (radius + tip + .004) * (R0.col(0) + R0.col(1)).normalized()),
              .004, 1e-12);
  EXPECT_LT(JackClearance(start, start.tail<3>()), 0);
  EXPECT_GT(JackClearance(start, s.initial_tips.head<3>()), .03);
  for (unsigned seed = 0; seed < 8; ++seed) {
    Settings toppled = s;
    ToppleFinalGoal(&toppled, seed);
    bool matches = false;
    for (int arm = 0; arm < 3; ++arm)
      matches |= toppled.final.segment<7>(9).isApprox(ToppleJack(start, arm), 1e-12);
    EXPECT_TRUE(matches);
  }
  // C3 waits at the settled sample until Start(), and needs a new one later.
  ToppleFinalGoal(&s, 1);
  TrifingerLlmController planner(s);
  VectorXd manual_goal = s.final;
  manual_goal.segment<2>(13) << .07, -.04;
  manual_goal.segment<4>(9) = start.head<4>();
  EXPECT_FALSE(planner.SetManualGoal(manual_goal));
  planner.RequireStart();
  ASSERT_TRUE(planner.SetManualGoal(manual_goal));
  EXPECT_EQ(planner.target(), manual_goal);
  EXPECT_EQ(planner.final_goal(), manual_goal);
  VectorXd measured = VectorXd::Zero(31);
  measured.head(9) = s.initial_tips;
  measured.segment<7>(9) = start;
  ASSERT_TRUE(planner.SetSample(s.initial_tips));
  planner.Update(measured, .01);
  for (int knot = 0; knot < 2; ++knot) {  // out, then across
    measured.head(9) = planner.knot(knot);
    planner.Update(measured, .06 + .02 * knot);
  }
  measured.head(9) = s.initial_tips;
  for (double time = .11; time < .3; time += .05) {
    planner.Update(measured, time);
    EXPECT_FALSE(planner.ready());
    EXPECT_FALSE(planner.active());
  }
  planner.Start();
  planner.Update(measured, .31);
  EXPECT_TRUE(planner.active());
}
TEST(Trifinger, ReferenceModelAndContacts) {
  Settings s;
  RobotModel full;
  ReducedModel reduced;
  EXPECT_EQ(full.plant.num_positions(), 9);
  EXPECT_EQ(reduced.plant->num_positions(), 16);
  EXPECT_EQ(reduced.plant->num_velocities(), 15);
  EXPECT_EQ(reduced.plant->num_actuators(), 9);
  ASSERT_EQ(reduced.pairs.size(), 4);
  EXPECT_EQ(reduced.pairs[3].size(), 4);
  const VectorXd expected_tips =
      (VectorXd(9) << 0, .07, .05, .07, -.055, .05, -.07, -.055, .05).finished();
  EXPECT_TRUE(s.initial_tips.isApprox(expected_tips, 1e-8));
  EXPECT_TRUE(s.osc.neutral_position.isApprox(expected_tips, 1e-12));
  const VectorXd measured =
      full.State(s.sim.q_init_franka, VectorXd::Zero(9),
                 (VectorXd(13) << s.sim.q_init_objects.at(0), VectorXd::Zero(6))
                     .finished());
  EXPECT_TRUE(measured.head(9).isApprox(s.initial_tips));
  EXPECT_TRUE(measured.segment<7>(9).isApprox(s.sim.q_init_objects.at(0)));
  EXPECT_TRUE(measured.tail(15).isZero());
  EXPECT_TRUE(s.final.segment<4>(9).isApprox(Eigen::Vector4d(0, 0, 0, 1)));
  VectorXd outside = s.initial_tips;
  outside[3] = s.upper[3] + .001;
  EXPECT_FALSE(InWorkspace(s, outside));
  EXPECT_NEAR(s.upper[3] - s.initial_tips[3], .14, 1e-10);
}
TEST(Trifinger, RepositionBisectorOppositeCube) {
  Settings s;
  TrifingerLlmController planner(s, true);
  VectorXd x = s.final;
  x.segment<2>(13) = Eigen::Vector2d(.02, -.015);
  VectorXd sample = s.initial_tips;
  sample.segment<3>(0) += Eigen::Vector3d(.02, .01, .004);
  sample.segment<3>(3) += Eigen::Vector3d(-.01, .03, -.004);
  sample.segment<3>(6) += Eigen::Vector3d(.03, 0, 0);
  ASSERT_TRUE(planner.SetSample(sample));
  planner.Update(x, .01);
  const VectorXd first = planner.knot(0), second = planner.knot(1);
  EXPECT_EQ(planner.leg(), TrifingerLlmController::kOut);
  EXPECT_TRUE(planner.waypoint().isApprox(first, 1e-12));
  for (int i = 0; i < 3; ++i) {
    const Eigen::Vector3d start = x.segment<3>(3 * i);
    const Eigen::Vector3d goal = sample.segment<3>(3 * i);
    const Eigen::Vector2d segment = (goal - start).head<2>();
    // The translation is perpendicular to the segment, on the side of its
    // line opposite the cube center.
    Eigen::Vector2d direction = Eigen::Vector2d(-segment.y(), segment.x()).normalized();
    const auto side = [&](const Eigen::Vector2d& p) {
      const Eigen::Vector2d r = p - start.head<2>();
      return segment.x() * r.y() - segment.y() * r.x();
    };
    if (side(x.segment<2>(13)) > 0) direction = -direction;
    EXPECT_LE(side(start.head<2>() + direction) * side(x.segment<2>(13)), 0);
    Eigen::Vector3d expected_first = start, expected_second = goal;
    expected_first.head<2>() += s.reposition.outward_distance * direction;
    expected_second.head<2>() += s.reposition.outward_distance * direction;
    EXPECT_TRUE(first.segment<3>(3 * i).isApprox(expected_first, 1e-12));
    EXPECT_TRUE(second.segment<3>(3 * i).isApprox(expected_second, 1e-12));
    // Three sides of a rectangle: out and in are perpendicular to across.
    const Eigen::Vector3d out = first.segment<3>(3 * i) - start;
    const Eigen::Vector3d across = second.segment<3>(3 * i) - first.segment<3>(3 * i);
    const Eigen::Vector3d in = goal - second.segment<3>(3 * i);
    EXPECT_NEAR(out.dot(across), 0, 1e-12);
    EXPECT_TRUE(in.isApprox(-out, 1e-12));
    EXPECT_TRUE(across.isApprox(goal - start, 1e-12));
  }
  // Moving cube feedback must not continually move an in-progress path.
  x.segment<2>(13) = Eigen::Vector2d(-.02, .015);
  planner.Update(x, .02);
  EXPECT_TRUE(planner.knot(0).isApprox(first, 1e-12));
  EXPECT_TRUE(planner.knot(1).isApprox(second, 1e-12));
  // Legs advance only once all fingers settle on each knot.
  x.head(9) = first;
  planner.Update(x, .03);
  EXPECT_EQ(planner.leg(), TrifingerLlmController::kAcross);
  EXPECT_TRUE(planner.waypoint().isApprox(second, 1e-12));
  x.head(9) = second;
  planner.Update(x, .04);
  EXPECT_EQ(planner.leg(), TrifingerLlmController::kIn);
  EXPECT_FALSE(planner.withdrawing());
}
TEST(Trifinger, ElbowOutGeometryMatchesTheUrdf) {
  RobotModel robot;
  const auto& plant = robot.plant;
  std::mt19937 rng(3);
  std::uniform_real_distribution<double> noise(-.8, .8);
  const VectorXd initial = Settings("", "jack").sim.q_init_franka;
  for (int trial = 0; trial < 20; ++trial) {
    VectorXd q = initial;
    for (int j = 0; j < 9; ++j) q[j] += noise(rng);
    plant.SetPositions(robot.context.get(), q);
    for (int finger = 0; finger < 3; ++finger) {
      const std::string suffix = std::to_string(120 * finger);
      const auto pose = [&](const std::string& body) {
        return plant.EvalBodyPoseInWorld(*robot.context,
                                         plant.GetBodyByName(body + suffix))
            .translation();
      };
      EXPECT_TRUE(pose("finger_upper_link_").isApprox(FingerShoulder(finger), 1e-9));
      EXPECT_TRUE(pose("finger_middle_link_").isApprox(FingerShoulder(finger), 1e-9));
      const double knee =
          q[plant.GetJointByName("finger_middle_to_lower_joint_" + suffix).position_start()];
      EXPECT_NEAR((pose("finger_tip_link_") - FingerShoulder(finger)).norm(),
                  .32 * std::cos(knee / 2), 1e-9);
    }
  }
  // Every task starts elbow-out: negative knees, with the joint closest to the
  // tip radially outside the shoulder-to-tip line.
  for (const auto* task : {"yaw_180", "pivot", "jack", "anything"}) {
    const VectorXd q = Settings("", task).sim.q_init_franka;
    plant.SetPositions(robot.context.get(), q);
    for (int finger = 0; finger < 3; ++finger) {
      const std::string suffix = std::to_string(120 * finger);
      EXPECT_LT(q[plant.GetJointByName("finger_middle_to_lower_joint_" + suffix)
                    .position_start()],
                kElbowOutKneeLimit) << task;
      const Eigen::Vector3d shoulder = FingerShoulder(finger);
      const Eigen::Vector3d elbow =
          plant.EvalBodyPoseInWorld(*robot.context,
                                    plant.GetBodyByName("finger_lower_link_" + suffix))
              .translation();
      const Eigen::Vector3d tip =
          plant.EvalBodyPoseInWorld(*robot.context,
                                    plant.GetBodyByName("finger_tip_link_" + suffix))
              .translation();
      const Eigen::Vector3d line = (tip - shoulder).normalized();
      const Eigen::Vector3d offset =
          elbow - shoulder - (elbow - shoulder).dot(line) * line;
      EXPECT_GT(offset.head<2>().dot(shoulder.head<2>().normalized()), .05) << task;
    }
  }
}
TEST(Trifinger, StalkModelBoundsTheLowerLinkHulls) {
  drake::systems::DiagramBuilder<double> builder;
  auto [plant, scene_graph] =
      drake::multibody::AddMultibodyPlantSceneGraph(&builder, 0.0);
  AddRobot(&plant, &scene_graph);
  plant.Finalize();
  const auto diagram = builder.Build();
  auto root = diagram->CreateDefaultContext();
  auto& context = plant.GetMyMutableContextFromRoot(root.get());
  std::array<std::vector<drake::geometry::GeometryId>, 3> stalks;
  for (int finger = 0; finger < 3; ++finger)
    for (const std::string body :
         {"finger_lower_link_" + std::to_string(120 * finger), kTips[finger]})
      for (const auto id : plant.GetCollisionGeometriesForBody(plant.GetBodyByName(body)))
        stalks[finger].push_back(id);
  std::mt19937 rng(5);
  std::uniform_real_distribution<double> noise(-.9, .9);
  const VectorXd initial = Settings("", "jack").sim.q_init_franka;
  int near = 0;
  for (int trial = 0; trial < 1500; ++trial) {
    VectorXd q = initial;
    for (int j = 0; j < 9; ++j) q[j] += noise(rng);
    bool elbows_out = true;
    for (int finger = 0; finger < 3; ++finger) {
      const std::string suffix = std::to_string(120 * finger);
      elbows_out &= q[plant.GetJointByName("finger_middle_to_lower_joint_" + suffix)
                          .position_start()] <= kElbowOutKneeLimit;
    }
    if (!elbows_out) continue;
    plant.SetPositions(&context, q);
    // Fingertips below the shoulders (every workspace and reset corner).
    bool below = true;
    for (int finger = 0; finger < 3; ++finger)
      below &= plant.EvalBodyPoseInWorld(context, plant.GetBodyByName(kTips[finger]))
                   .translation().z() < .2;
    if (!below) continue;
    const auto& query = plant.get_geometry_query_input_port()
        .Eval<drake::geometry::QueryObject<double>>(context);
    std::array<Eigen::Vector3d, 3> tips;
    for (int finger = 0; finger < 3; ++finger) {
      const std::string suffix = std::to_string(120 * finger);
      tips[finger] = plant.EvalBodyPoseInWorld(
          context, plant.GetBodyByName("finger_tip_link_" + suffix)).translation();
      EXPECT_TRUE(ElbowOutKnee(finger, tips[finger]).isApprox(
          plant.EvalBodyPoseInWorld(
              context, plant.GetBodyByName("finger_lower_link_" + suffix))
              .translation(), 1e-9));
    }
    for (int i = 0; i < 3; ++i) {
      for (int j = 0; j < i; ++j) {
        double distance = std::numeric_limits<double>::infinity();
        for (const auto a : stalks[i])
          for (const auto b : stalks[j])
            distance = std::min(
                distance, query.ComputeSignedDistancePairClosestPoints(a, b).distance);
        if (distance > .02) continue;
        ++near;
        const double model = StalkClearance(i, tips[i], j, tips[j]);
        // Conservative: never reports clearance the meshes do not have.
        if (distance < 0) {
          EXPECT_LT(model, 0);
        } else {
          EXPECT_LE(model, distance);
          // Not far too cautious (the knee-end capsule covers an off-axis block).
          EXPECT_GT(model, distance - .025);
        }
      }
    }
  }
  EXPECT_GT(near, 20);
}

TEST(Trifinger, ScheduleStaggersFingersWhoseStalksWouldCross) {
  // Fingertip paths alone allow all three fingers to move together, but on
  // the out leg finger 1's tip passes under finger 0's lower link.
  RepositionPath path;
  path[0] = (VectorXd(9) << .0598, .0922, .0681, .0215, .0577, .0381, -.0871,
             -.0333, .1042).finished();
  path[1] = (VectorXd(9) << .1030, .1174, .0681, .0350, .1058, .0381, -.1108,
             .0107, .1042).finished();
  path[2] = (VectorXd(9) << .0341, .2356, .0706, .2425, .0475, .1096, -.0065,
             .0668, .0303).finished();
  path[3] = (VectorXd(9) << -.0091, .2104, .0706, .2290, -.0006, .1096, .0172,
             .0228, .0303).finished();
  const auto tip = [&](int corner, int finger) -> Eigen::Vector3d {
    return path[corner].segment<3>(3 * finger);
  };
  // Simultaneous out legs: the tips stay apart but the stalks overlap.
  double tips_apart = 1, stalks_apart = 1;
  for (double s = 0; s <= 1; s += .01) {
    for (double t = 0; t <= 1; t += .01) {
      const Eigen::Vector3d a = tip(0, 0) + s * (tip(1, 0) - tip(0, 0));
      const Eigen::Vector3d b = tip(0, 1) + t * (tip(1, 1) - tip(0, 1));
      tips_apart = std::min(tips_apart, (a - b).norm() - .02);
      stalks_apart = std::min(stalks_apart, StalkClearance(0, a, 1, b));
    }
  }
  EXPECT_GT(tips_apart, 0);
  EXPECT_LT(stalks_apart, 0);

  const auto schedule = ScheduleReposition(path);
  const std::vector<std::array<int, 3>> expected{
      {1, 0, 1}, {2, 1, 2}, {3, 2, 3}, {3, 3, 3}};
  EXPECT_EQ(schedule, expected);
  // Every batch keeps every pair of stalks clear at independent progress.
  std::array<int, 3> from{};
  for (const auto& to : schedule) {
    for (int i = 0; i < 3; ++i) {
      for (int j = 0; j < i; ++j) {
        const double step_i = from[i] == to[i] ? 1 : .02;
        const double step_j = from[j] == to[j] ? 1 : .02;
        for (double s = 0; s <= 1 + 1e-9; s += step_i) {
          for (double t = 0; t <= 1 + 1e-9; t += step_j) {
            const Eigen::Vector3d a = tip(from[i], i) + s * (tip(to[i], i) - tip(from[i], i));
            const Eigen::Vector3d b = tip(from[j], j) + t * (tip(to[j], j) - tip(from[j], j));
            EXPECT_GE(StalkClearance(i, a, j, b), 0) << i << j << s << t;
            EXPECT_GE((a - b).norm(), .02);
          }
        }
      }
    }
    from = to;
  }
}

TEST(Trifinger, RepositionCornersStayWithinElbowOutReach) {
  Settings settings("", "jack");
  std::mt19937 rng(5);
  std::uniform_real_distribution<double> unit(0, 1);
  int shortened = 0;
  for (int trial = 0; trial < 500; ++trial) {
    VectorXd x = settings.final;
    VectorXd sample = settings.initial_tips;
    for (int finger = 0; finger < 3; ++finger) {
      // Reachable start and sample points in each finger's box.
      for (auto* point : {&x, &sample}) {
        Eigen::Vector3d p;
        do {
          for (int a = 0; a < 3; ++a)
            p[a] = settings.lower[3 * finger + a] +
                   unit(rng) * (settings.upper[3 * finger + a] - settings.lower[3 * finger + a]);
        } while ((p - FingerShoulder(finger)).norm() > ElbowOutReach());
        point->segment<3>(3 * finger) = p;
      }
    }
    x.segment<2>(13) = Eigen::Vector2d(unit(rng) - .5, unit(rng) - .5) * .06;
    const auto path = MakeRepositionPath(settings, x, sample);
    for (int corner = 1; corner < 3; ++corner)
      for (int finger = 0; finger < 3; ++finger) {
        const double d =
            (path[corner].segment<3>(3 * finger) - FingerShoulder(finger)).norm();
        EXPECT_LE(d, ElbowOutReach() + 1e-9);
        // The offset is shortened only when the full offset would exceed reach.
        const double offset =
            (path[1].segment<2>(3 * finger) - x.segment<2>(3 * finger)).norm();
        if (offset < settings.reposition.outward_distance - 1e-9) {
          ++shortened;
          EXPECT_NEAR(std::max((path[1].segment<3>(3 * finger) - FingerShoulder(finger)).norm(),
                               (path[2].segment<3>(3 * finger) - FingerShoulder(finger)).norm()),
                      ElbowOutReach(), 1e-9);
        }
      }
  }
  EXPECT_GT(shortened, 0);
}
TEST(Trifinger, OscNeverStraightensTheKneeTowardAnUnreachableTarget) {
  Settings settings("", "jack");
  Control control(settings);
  drake::systems::DiagramBuilder<double> builder;
  auto [plant, scene] =
      drake::multibody::AddMultibodyPlantSceneGraph(&builder, settings.sim.dt);
  const auto robot = AddRobot(&plant, &scene);
  plant.Finalize();
  auto diagram = builder.Build();
  drake::systems::Simulator<double> simulator(*diagram);
  auto& context = plant.GetMyMutableContextFromRoot(&simulator.get_mutable_context());
  plant.SetPositions(&context, robot, settings.sim.q_init_franka);
  plant.get_actuation_input_port(robot).FixValue(&context, VectorXd::Zero(9));
  simulator.Initialize();
  // Finger 0's target is 0.45 m from its shoulder, straight out and down.
  VectorXd target = settings.initial_tips;
  target.segment<3>(0) = FingerShoulder(0) + .45 * Eigen::Vector3d(0, .6, -.8);
  double max_knee = -10;
  for (int step = 0; step < 2000; ++step) {
    const double t = step * 1e-3;
    if (step % 20 == 0)
      ASSERT_TRUE(control.SetReference(MakeReference(target, VectorXd::Zero(9), t)));
    const VectorXd q = plant.GetPositions(context, robot);
    plant.get_actuation_input_port(robot).FixValue(
        &context, control.Compute(q, plant.GetVelocities(context, robot), t));
    simulator.AdvanceTo(t + 1e-3);
    const double knee = plant.GetPositions(context, robot)[plant.GetJointByName(
        "finger_middle_to_lower_joint_0").position_start()];
    max_knee = std::max(max_knee, knee);
  }
  // The jump to an unreachable target swings the knee at ~10 rad/s, so the
  // bound (enforced over workspace_horizon) is overshot by ~0.05 rad, but the
  // knee stays bent outward and settles on the bound.
  EXPECT_LT(max_knee, -.1);
  const double final_knee = plant.GetPositions(context, robot)[plant.GetJointByName(
      "finger_middle_to_lower_joint_0").position_start()];
  EXPECT_NEAR(final_knee, kElbowOutKneeLimit, .01);
}
TEST(Trifinger, StaggersCrossingRepositionPaths) {
  Settings settings("", "jack");
  TrifingerLlmController controller(settings, true);
  controller.RequireStart();
  VectorXd state = settings.final;
  // The across legs cross, but finger 1's lower link stays clear of finger
  // 0's at both ends of the reset.
  state.head(9) << -.12, .02, .06, -.02, -.04, .06, -.25, -.28, .06;
  state.segment<2>(13) << -.15, -.15;
  const VectorXd samples =
      (VectorXd(9) << .12, .02, .06, -.02, .08, .06, -.25, -.26, .06).finished();
  ASSERT_TRUE(controller.SetSample(samples));
  bool first_moved_across = false, second_moved_across = false;
  constexpr double dt = .01;
  for (int step = 0; step < 800; ++step) {
    controller.Update(state, step * dt);
    if ((state.head(9) - samples).norm() < settings.reposition.tolerance)
      break;
    const LcmTrajectory reference(controller.tracking().saved_traj);
    const VectorXd velocity = reference.GetTrajectory("end_effector_velocity_target")
                                  .datapoints.col(0);
    // The two across legs intersect. At least one must run while the other
    // finger waits or traverses a different leg.
    // Ignore small lateral corrections from settling short of a corner.
    const bool first_across = std::abs(velocity[0]) > .01 &&
                              std::abs(velocity[0]) > std::abs(velocity[1]);
    const bool second_across = std::abs(velocity[4]) > .01 &&
                               std::abs(velocity[4]) > std::abs(velocity[3]);
    EXPECT_FALSE(first_across && second_across);
    first_moved_across |= first_across;
    second_moved_across |= second_across;
    const auto& positions =
        reference.GetTrajectory("end_effector_position_target").datapoints;
    state.head(9) = positions.col(0) + dt * velocity;
    EXPECT_GE((state.segment<3>(0) - state.segment<3>(3)).norm(), .02);
  }
  EXPECT_TRUE(first_moved_across);
  EXPECT_TRUE(second_moved_across);
  EXPECT_LT((state.head(9) - samples).norm(), settings.reposition.tolerance);
}

TEST(Trifinger, RepositionAllFingersBeforePdPlayback) {
  Settings s;
  TrifingerLlmController planner(s, true);
  VectorXd x = s.final;
  x.segment<4>(9) = Eigen::Vector4d(1, 0, 0, 0);
  x.segment<2>(13) = Eigen::Vector2d(.02, -.015);
  EXPECT_TRUE(planner.SetSample(s.initial_tips));
  LcmTrajectory saved({}, {}, "", "", false);
  for (const auto& name : {"end_effector_position", "end_effector_velocity"}) {
    LcmTrajectory::Trajectory block;
    block.traj_name = name;
    block.datatypes = std::vector<std::string>(9, "double");
    block.time_vector = Eigen::Vector2d(0, 5);
    block.datapoints = MatrixXd::Zero(9, 2);
    if (std::string(name) == "end_effector_position") {
      block.datapoints.col(0) = s.initial_tips;
      block.datapoints.col(1) = s.initial_tips;
    }
    saved.AddTrajectory(name, block);
  }
  EXPECT_TRUE(planner.SetTrajectory(saved.GenerateLcmObject()));
  planner.Update(x, .01);
  EXPECT_FALSE(planner.active());
  EXPECT_TRUE(planner.withdrawing());
  for (int i = 0; i < 3; ++i) {
    Eigen::Vector3d expected = x.segment<3>(3 * i);
    expected.head<2>() += s.reposition.outward_distance *
                          (x.segment<2>(3 * i) - x.segment<2>(13)).normalized();
    expected = expected.cwiseMax(s.lower.segment<3>(3 * i)).cwiseMin(s.upper.segment<3>(3 * i));
    EXPECT_TRUE(planner.knot(0).segment<3>(3 * i).isApprox(expected, 1e-12));
    EXPECT_TRUE(planner.knot(1).segment<3>(3 * i).isApprox(expected, 1e-12));
  }
  x.head(9) = planner.waypoint();
  // One lagging finger prevents the global transition to the next leg.
  x.segment<3>(6) = s.initial_tips.segment<3>(6);
  planner.Update(x, .1);
  EXPECT_EQ(planner.leg(), TrifingerLlmController::kOut);
  EXPECT_FALSE(planner.active());
  x.head(9) = planner.waypoint();
  planner.Update(x, .15);
  EXPECT_EQ(planner.leg(), TrifingerLlmController::kAcross);
  EXPECT_TRUE(planner.withdrawing());
  x.head(9) = planner.waypoint();
  planner.Update(x, .2);
  EXPECT_FALSE(planner.withdrawing());
  EXPECT_FALSE(planner.active());
  x.head(9) = s.initial_tips;
  planner.Update(x, .3);
  EXPECT_TRUE(planner.ready());
  EXPECT_TRUE(planner.active());
  const LcmTrajectory output(planner.tracking().saved_traj);
  EXPECT_EQ(
      output.GetTrajectory("end_effector_position_target").datapoints.rows(),
      9);
  planner.Update(x, 5.4);
  EXPECT_FALSE(planner.active());
  planner.Update(x, 5.5);
  EXPECT_FALSE(planner.active());  // no replay
}
TEST(Trifinger, C3SolvesThreeActorModel) {
  Settings s;
  TrifingerLlmController planner(s);
  VectorXd x = s.final;
  x.segment<4>(9) = Eigen::Vector4d(1, 0, 0, 0);
  VectorXd subgoal = s.final;
  subgoal.segment<4>(9) = Eigen::Vector4d(std::cos(.3), 0, 0, std::sin(.3));
  ASSERT_TRUE(planner.SetSubgoal(subgoal));
  ASSERT_TRUE(planner.SetSample(s.initial_tips));
  EXPECT_NO_THROW(planner.Update(x, .01));
  EXPECT_FALSE(planner.active());
  const LcmTrajectory output(planner.tracking().saved_traj);
  EXPECT_EQ(
      output.GetTrajectory("end_effector_position_target").datapoints.rows(),
      9);
}
TEST(Trifinger, SharedC3RequiresEveryMeasuredFingertipAtTheCurrentSample) {
  Settings s;
  ReducedModel model;
  systems::LLMC3Controller controller(
      *model.plant, model.context, *model.autodiff, model.ad_context.get(),
      model.pairs, s.controller, 3);
  auto context = controller.CreateDefaultContext();
  VectorXd measured = s.final;
  measured.segment<4>(9) = Eigen::Vector4d(1, 0, 0, 0);
  VectorXd sample = s.initial_tips;
  for (int finger = 0; finger < 3; ++finger)
    sample.segment<2>(3 * finger) += .012 * sample.segment<2>(3 * finger).normalized();
  double time = 0;
  const auto advance = [&](bool external_ready) {
    time += .05;
    context->SetTime(time);
    systems::TimestampedVector<double> state(measured);
    state.set_timestamp(time);
    controller.get_input_port_lcs_state().FixValue(context.get(), state);
    controller.get_input_port_sample().FixValue(context.get(), sample);
    controller.get_input_port_target().FixValue(context.get(), s.final);
    controller.get_input_port_final_target().FixValue(context.get(), s.final);
    controller.get_input_port_radio().FixValue(context.get(), lcmt_radio_out{});
    controller.get_input_port_reposition_ready().FixValue(
        context.get(), VectorXd::Constant(1, external_ready));
    auto discrete = controller.AllocateDiscreteVariables();
    controller.CalcForcedDiscreteVariableUpdate(*context, discrete.get());
    context->get_mutable_discrete_state().SetFrom(*discrete);
    return controller.get_output_port_debug()
        .Eval<lcmt_sampling_c3_debug>(*context).is_c3_mode;
  };
  EXPECT_FALSE(advance(false));
  const LcmTrajectory reference(
      controller.get_output_port_repos_traj_execute_actor()
          .Eval<lcmt_timestamped_saved_traj>(*context).saved_traj);
  const auto& positions = reference.GetTrajectory("end_effector_position_target").datapoints;
  ASSERT_EQ(positions.rows(), 9);
  for (int finger = 0; finger < 3; ++finger) {
    // All three XYZ blocks move in the same first trajectory interval.
    EXPECT_GT((positions.block<3, 1>(3 * finger, 1) -
               positions.block<3, 1>(3 * finger, 0)).norm(), 1e-4);
  }
  measured.head(9) = sample;
  EXPECT_FALSE(advance(false));  // The external withdrawal gate still applies.
  for (int lagging = 0; lagging < 3; ++lagging) {
    measured.head(9) = sample;
    measured[3 * lagging] -= .012;
    EXPECT_FALSE(advance(true));  // A cached completion flag cannot override this.
  }
  // Change a target after a completed projected trajectory; its new target
  // must also be reached before entry, on the current measured update.
  measured.head(9) = sample;
  sample[6] -= .012;
  EXPECT_FALSE(advance(true));
  measured.head(9) = sample;
  EXPECT_TRUE(advance(true));
}
TEST(Trifinger, C3WithdrawsAndApproachesAllFingersBeforeEntry) {
  Settings s;
  TrifingerLlmController controller(s);
  VectorXd measured = s.final;
  measured.segment<4>(9) = Eigen::Vector4d(1, 0, 0, 0);
  ASSERT_TRUE(controller.SetSample(s.initial_tips));
  bool published = false;
  controller.Update(measured, .01, [&](const lcmt_timestamped_saved_traj& message) {
    published = true;
    const LcmTrajectory saved(message.saved_traj);
    const auto& velocity = saved.GetTrajectory("end_effector_velocity_target").datapoints;
    for (int finger = 0; finger < 3; ++finger)
      EXPECT_GT((velocity.block<3, 1>(3 * finger, 0).norm()), .01);
  });
  EXPECT_TRUE(published);
  EXPECT_FALSE(controller.active());
  for (int knot = 0; knot < 2; ++knot) {
    for (int lagging = 0; lagging < 3; ++lagging) {
      measured.head(9) = controller.knot(knot);
      measured.segment<3>(3 * lagging) = s.initial_tips.segment<3>(3 * lagging);
      controller.Update(measured, .1 + .1 * lagging + .02 * knot);
      EXPECT_EQ(controller.leg(), knot);
      EXPECT_FALSE(controller.active());
    }
    measured.head(9) = controller.knot(knot);
    controller.Update(measured, .35 + .025 * knot);
    EXPECT_EQ(controller.leg(), knot + 1);
  }
  EXPECT_FALSE(controller.withdrawing());
  EXPECT_FALSE(controller.active());
  for (int lagging = 0; lagging < 3; ++lagging) {
    measured.head(9) = s.initial_tips;
    measured.segment<3>(3 * lagging) = controller.waypoint().segment<3>(3 * lagging);
    controller.Update(measured, .5 + .1 * lagging);
    EXPECT_FALSE(controller.ready());
    EXPECT_FALSE(controller.active());
  }
  measured.head(9) = s.initial_tips;
  measured[24] = .03;  // Last finger is on target but has not settled.
  controller.Update(measured, .8);
  EXPECT_FALSE(controller.active());
  measured[24] = 0;
  controller.Update(measured, .9);
  EXPECT_TRUE(controller.ready());
  EXPECT_TRUE(controller.active());
}
TEST(Trifinger, OscTracksAllFingersAndAcceptsOutsideRepositionReference) {
  Settings s;
  Control control(s);
  const VectorXd torque =
      control.Compute(s.sim.q_init_franka, VectorXd::Zero(9), .01);
  EXPECT_TRUE(torque.allFinite());
  EXPECT_EQ(torque.size(), 9);
  EXPECT_TRUE(control.success());
  EXPECT_LE(torque.cwiseAbs().maxCoeff(),
            control.model.plant.GetEffortUpperLimits().maxCoeff());
  EXPECT_TRUE(control.SetReference(
      MakeReference(s.initial_tips, VectorXd::Zero(9), .1)));
  auto malformed = MakeReference(s.initial_tips, VectorXd::Zero(9), .15);
  malformed.saved_traj.trajectories[0].datapoints.pop_back();
  EXPECT_FALSE(control.SetReference(malformed));
  VectorXd bad = s.initial_tips;
  bad[6] += .07;
  ASSERT_TRUE(control.SetReference(MakeReference(bad, VectorXd::Zero(9), .2)));
  control.Compute(s.sim.q_init_franka, VectorXd::Zero(9), .2);
  ASSERT_EQ(control.debug().tracking_data.size(), 3);
  const auto& third = control.debug().tracking_data[2];
  EXPECT_NEAR(third.y_des[0], bad[6], 1e-12);
}
TEST(Trifinger, C3ReentryClampsPlansButPreservesRepositionReferences) {
  Settings s;
  // A fixed measured cube pose ends each C3 attempt deterministically.
  s.controller.progress_params.progress_enforced_over_n_loops = 2;
  TrifingerLlmController planner(s);
  Control control(s);
  VectorXd measured = s.final;
  measured.segment<4>(9) = Eigen::Vector4d(1, 0, 0, 0);
  VectorXd sample = s.initial_tips;
  sample[1] = s.upper[1] + .001;
  measured.head(9) = sample;
  double t = .01;
  for (int attempt = 0; attempt < 2; ++attempt) {
    ASSERT_TRUE(planner.SetSample(sample));
    planner.Update(measured, t);
    ASSERT_TRUE(planner.withdrawing());
    // Reposition references preserve the measured path outside the box.
    EXPECT_FALSE(InWorkspace(s, planner.waypoint(), 1e-12));
    const auto reference = LcmTrajectory(planner.tracking().saved_traj)
                               .GetTrajectory("end_effector_position_target").datapoints;
    EXPECT_TRUE(reference.col(0).isApprox(measured.head(9), 1e-12));
    EXPECT_FALSE(InWorkspace(s, reference.col(1), 1e-12));
    for (int knot = 0; knot < 2; ++knot) {
      measured.head(9) = planner.knot(knot);
      planner.Update(measured, t += .05);
    }
    EXPECT_FALSE(planner.withdrawing());
    ASSERT_TRUE(control.SetReference(planner.tracking()));
    const LcmTrajectory reposition(planner.tracking().saved_traj);
    EXPECT_GT(reposition.GetTrajectory("end_effector_position_target")
                      .datapoints(1, 1), s.upper[1]);
    measured.head(9) = sample;
    planner.Update(measured, t += .05);
    ASSERT_TRUE(planner.active());
    const LcmTrajectory c3(planner.tracking().saved_traj);
    const auto& positions = c3.GetTrajectory("end_effector_position_target");
    for (int k = 0; k < positions.datapoints.cols(); ++k)
      EXPECT_TRUE(InWorkspace(s, positions.datapoints.col(k)));
    ASSERT_TRUE(control.SetReference(planner.tracking()));
    for (int k = 0; k < 4 && planner.active(); ++k)
      planner.Update(measured, t += .05);
    ASSERT_FALSE(planner.active());
    t += .05;
  }
}
TEST(Trifinger, C3KeepsSolvingAfterContactNearWorkspaceBounds) {
  Settings s;
  ReducedModel model;
  systems::LLMC3Controller controller(
      *model.plant, model.context, *model.autodiff, model.ad_context.get(),
      model.pairs, s.controller, 3);
  auto context = controller.CreateDefaultContext();
  // Captured after a yaw push: all fingertips are inside the planning bounds,
  // but the old OSQP settings exhausted their iteration budget and returned
  // constant-position, zero-input fallback plans at this contact geometry.
  VectorXd x(31);
  x << .0599331483, .0384480394, .0594717972,
      .0150387473, -.0763261095, .0528906509,
      -.0661523044, -.0011030028, .0412062556,
      .9961367249, .0000015906, -.0000009477, -.0878708735,
      -.0059914021, -.0085557243, .0519974381,
      .0000401789, -.0000638341, .0000244255,
      -.0008848306, .0006725197, .0039278916,
      .0005233102, .0027651661, .0007399231,
      -.0000023060, .0000014060, -.0000781576,
      -.0000081185, -.0000125514, -.0000000083;
  VectorXd target = s.final;
  target.head(9) << .04, .081, .05, .09, -.07, .05, -.09, -.07, .05;
  target.segment<4>(9) = Eigen::Vector4d(.9553, 0, 0, -.2955).normalized();
  target.segment<3>(13) = Vector3d(0, -.01, .052);
  lcmt_radio_out radio{};
  radio.channel[12] = 1;
  controller.get_input_port_radio().FixValue(context.get(), radio);
  controller.get_input_port_sample().FixValue(context.get(), target.head(9).eval());
  controller.get_input_port_target().FixValue(context.get(), target);
  controller.get_input_port_final_target().FixValue(context.get(), s.final);
  controller.get_input_port_reposition_ready().FixValue(context.get(), VectorXd::Ones(1));
  context->SetTime(1.);
  systems::TimestampedVector<double> measured(x);
  measured.set_timestamp(1.);
  controller.get_input_port_lcs_state().FixValue(context.get(), measured);
  auto discrete = controller.AllocateDiscreteVariables();
  controller.CalcForcedDiscreteVariableUpdate(*context, discrete.get());
  context->get_mutable_discrete_state().SetFrom(*discrete);
  const auto& plan = controller.get_output_port_c3_solution_curr_plan()
                         .Eval<c3::systems::C3Output::C3Solution>(*context);
  EXPECT_GT(plan.u_sol_.cwiseAbs().maxCoeff(), .05);
  EXPECT_GT((plan.x_sol_.topRows(9).col(4) - plan.x_sol_.topRows(9).col(0)).norm(), 1e-4);
  // C3 plans within its expanded limits; the iC3 QP settings terminate on
  // scaled residuals, leaving sub-millimeter violations. Executed position
  // knots are clamped into the narrower workspace.
  for (int k = 1; k < plan.x_sol_.cols(); ++k) {
    const VectorXd p = plan.x_sol_.col(k).head(9).cast<double>();
    EXPECT_TRUE((p.array() >= s.c3_lower.array() - 5e-4).all() &&
                (p.array() <= s.c3_upper.array() + 5e-4).all());
  }
}
// C3 inspector: with inspection on, the controller reports every ADMM QP,
// the C3 solution before the final rollout and, with do_final_rollout, the
// rollout and mode-fixed QP (whose solution is the executed plan). Off, no
// layers; without the rollout, no rollout layers.
TEST(Trifinger, C3InspectionReportsAdmmIteratesRolloutAndModeFixedQP) {
  VectorXd x(31);
  x << .0599331483, .0384480394, .0594717972,
      .0150387473, -.0763261095, .0528906509,
      -.0661523044, -.0011030028, .0412062556,
      .9961367249, .0000015906, -.0000009477, -.0878708735,
      -.0059914021, -.0085557243, .0519974381,
      .0000401789, -.0000638341, .0000244255,
      -.0008848306, .0006725197, .0039278916,
      .0005233102, .0027651661, .0007399231,
      -.0000023060, .0000014060, -.0000781576,
      -.0000081185, -.0000125514, -.0000000083;
  const auto solve = [&](bool inspect, bool rollout) {
    Settings s;
    for (auto* options : {&s.controller.sampling_c3_options.c3_options_pose,
                          &s.controller.sampling_c3_options.c3_options_position}) {
      options->do_final_rollout = rollout;
      options->rollout_lambda_slack_costs = std::vector<double>{1e3};
      options->rollout_eta_slack_costs = std::vector<double>{1e3};
      // Unscaled, so C3's LCS D multiplies the published lambda directly.
      options->scale_lcs = false;
    }
    auto model = std::make_shared<ReducedModel>();
    auto controller = std::make_shared<systems::LLMC3Controller>(
        *model->plant, model->context, *model->autodiff,
        model->ad_context.get(), model->pairs, s.controller, 3);
    controller->set_c3_inspection(inspect);
    auto context = controller->CreateDefaultContext();
    VectorXd target = s.final;
    target.head(9) << .04, .081, .05, .09, -.07, .05, -.09, -.07, .05;
    target.segment<4>(9) = Eigen::Vector4d(.9553, 0, 0, -.2955).normalized();
    target.segment<3>(13) = Vector3d(0, -.01, .052);
    lcmt_radio_out radio{};
    radio.channel[12] = 1;
    controller->get_input_port_radio().FixValue(context.get(), radio);
    controller->get_input_port_sample().FixValue(context.get(), target.head(9).eval());
    controller->get_input_port_target().FixValue(context.get(), target);
    controller->get_input_port_final_target().FixValue(context.get(), s.final);
    controller->get_input_port_reposition_ready().FixValue(context.get(), VectorXd::Ones(1));
    context->SetTime(1.);
    systems::TimestampedVector<double> measured(x);
    measured.set_timestamp(1.);
    controller->get_input_port_lcs_state().FixValue(context.get(), measured);
    auto discrete = controller->AllocateDiscreteVariables();
    controller->CalcForcedDiscreteVariableUpdate(*context, discrete.get());
    context->get_mutable_discrete_state().SetFrom(*discrete);
    const auto inspection = controller->get_output_port_c3_inspection()
                                .Eval<lcmt_c3_inspection>(*context);
    const auto plan = controller->current_plan()->GetFullSolution();
    // Where the model context was left (the rollout and the inspection port
    // move it and must put it back).
    const VectorXd q = model->plant->GetPositions(*model->context);
    // The drawn forces are the ones C3's LCS applies (the anitescu basis in
    // the LCS's own tangent frame): at step 0 of the C3 solution, the drawn
    // forces at their anchors give the object's free body the generalized
    // force M D_v lambda / dt of C3's LCS.
    double force_error = 0, force_norm = 0;
    if (inspect && !rollout) {
      const auto& lcs = controller->current_plan()->GetLCS();
      const auto& layer = inspection.layers.back();
      auto& plant = *model->plant;
      auto pc = plant.CreateDefaultContext();
      const int nv = plant.num_velocities();
      VectorXd lambda(layer.n_lambda);
      for (int j = 0; j < layer.n_lambda; ++j)
        lambda[j] = layer.lambda_sol[0][j];
      // C3 linearized at the measured state (C3 mode).
      plant.SetPositionsAndVelocities(pc.get(), x);
      Eigen::MatrixXd M(nv, nv);
      plant.CalcMassMatrix(*pc, &M);
      const VectorXd tau_lcs = M * lcs.D()[0].bottomRows(nv) * lambda / lcs.dt();
      const auto& body =
          plant.get_body(*plant.GetFloatingBaseBodies().begin());
      const auto X_WB = body.EvalPoseInWorld(*pc);
      VectorXd tau_drawn = VectorXd::Zero(nv);
      for (int c = 0; c < layer.num_contacts; ++c) {
        const Vector3d p(layer.contact_point[0][c][0],
                         layer.contact_point[0][c][1],
                         layer.contact_point[0][c][2]);
        const Vector3d f(layer.contact_force[0][c][0],
                         layer.contact_force[0][c][1],
                         layer.contact_force[0][c][2]);
        Eigen::MatrixXd J(3, nv);
        plant.CalcJacobianTranslationalVelocity(
            *pc, drake::multibody::JacobianWrtVariable::kV, body.body_frame(),
            X_WB.inverse() * p, plant.world_frame(), plant.world_frame(), &J);
        tau_drawn += J.transpose() * f;
      }
      const int v0 = body.floating_velocities_start_in_v();
      force_error = (tau_drawn - tau_lcs).segment<6>(v0).norm();
      force_norm = tau_lcs.segment<6>(v0).norm();
    }
    EXPECT_LE(force_error, 1e-4 * std::max(force_norm, 1e-3))
        << "drawn " << force_error << " vs LCS " << force_norm;
    if (inspect && !rollout) EXPECT_GT(force_norm, 0);
    return std::make_tuple(inspection, plan, s.controller.sampling_c3_options,
                           q);
  };

  const auto [off, plan_off, options, q_off] = solve(false, true);
  EXPECT_EQ(off.num_layers, 0);
  EXPECT_TRUE(off.layers.empty());

  const int admm = options.admm_iter;
  const int N = options.N;
  const auto [plain, plain_plan, _1, q_plain] = solve(true, false);
  EXPECT_FALSE(plain.final_rollout);
  ASSERT_EQ(plain.num_layers, admm + 2);  // ADMM QPs + final QP + C3 solution
  for (int i = 0; i <= admm; ++i) {
    EXPECT_EQ(plain.layers[i].kind, 0);
    EXPECT_EQ(plain.layers[i].admm_iteration, i);
  }
  EXPECT_EQ(plain.layers.back().kind, 1);
  // Without the rollout, the C3 solution layer is the executed plan.
  for (int k = 0; k < N; ++k)
    for (int j = 0; j < 31; ++j)
      EXPECT_NEAR(plain.layers.back().x[k][j], plain_plan[k][j], 1e-5);

  const auto [full, full_plan, _2, q_full] = solve(true, true);
  // Same context with or without the rollout and the inspection.
  EXPECT_TRUE(q_off.isApprox(q_plain, 1e-12));
  EXPECT_TRUE(q_full.isApprox(q_plain, 1e-12));
  EXPECT_TRUE(full.final_rollout);
  ASSERT_EQ(full.num_layers, admm + 4);
  EXPECT_EQ(full.layers[admm + 2].kind, 2);
  EXPECT_EQ(full.layers[admm + 3].kind, 3);
  const auto& mode_fixed = full.layers[admm + 3];
  // The executed plan is the mode-fixed QP's (or the rollout if it failed).
  for (int k = 0; k < N; ++k)
    for (int j = 0; j < 31; ++j)
      EXPECT_NEAR(mode_fixed.x[k][j], full_plan[k][j], 1e-5);
  // The rollout starts at the measured state; every layer is complete and
  // finite, with one anchor and force per resolved contact and step.
  for (int j = 0; j < 31; ++j)
    EXPECT_NEAR(full.layers[admm + 2].x[0][j], x[j], 1e-5);
  double total_force = 0;
  for (const auto& layer : full.layers) {
    ASSERT_EQ(layer.num_states, N + 1);
    ASSERT_EQ(layer.num_steps, N);
    ASSERT_GT(layer.num_contacts, 0);
    for (int k = 0; k < N; ++k)
      for (int c = 0; c < layer.num_contacts; ++c)
        for (int a = 0; a < 3; ++a) {
          ASSERT_TRUE(std::isfinite(layer.contact_point[k][c][a]));
          ASSERT_TRUE(std::isfinite(layer.contact_force[k][c][a]));
          EXPECT_LT(std::abs(layer.contact_point[k][c][a]), .5);
          total_force += std::abs(layer.contact_force[k][c][a]);
        }
  }
  EXPECT_GT(total_force, 0);  // the fingers push the cube
  // Contacts are named and typed (the contact-pair groups), and every
  // contact variable belongs to a contact (or is a slack variable).
  ASSERT_EQ(full.num_contacts, full.layers[0].num_contacts);
  ASSERT_EQ(static_cast<int>(full.contact_names.size()), full.num_contacts);
  ASSERT_EQ(static_cast<int>(full.contact_type.size()), full.num_contacts);
  ASSERT_GE(full.num_contact_types, 1);
  for (int t : full.contact_type) {
    EXPECT_GE(t, 0);
    EXPECT_LT(t, full.num_contact_types);
  }
  ASSERT_EQ(static_cast<int>(full.lambda_contact.size()), full.n_lambda);
  std::set<int> owners(full.lambda_contact.begin(), full.lambda_contact.end());
  for (int c = 0; c < full.num_contacts; ++c) EXPECT_TRUE(owners.count(c)) << c;
  // The printout groups each contact's lambda by type.
  const std::string text = systems::C3Inspector::FormatContacts(
      full, full.layers[admm + 3], 0);
  EXPECT_NE(text.find(full.contact_type_names[0]), std::string::npos) << text;
  EXPECT_NE(text.find("lambda ["), std::string::npos) << text;
}

TEST(Trifinger, OscOptionalThreeFingerForceTasks) {
  Settings s;
  s.execution.force_tracking = true;
  Control control(s);
  EXPECT_TRUE(control.SetReference(
      MakeReference(s.initial_tips, VectorXd::Zero(9), .01)));
  EXPECT_TRUE(
      control.Compute(s.sim.q_init_franka, VectorXd::Zero(9), .01).allFinite());
  EXPECT_TRUE(control.success());
}
TEST(Trifinger, SharedOscMatricesDriveEveryFingertipTask) {
  Settings s;
  ASSERT_EQ(s.osc.W_acceleration.rows(), 9);
  ASSERT_EQ(s.osc.W_input_regularization.rows(), 9);
  ASSERT_EQ(s.osc.neutral_position.size(), 9);
  EXPECT_TRUE(s.osc.neutral_position.isApprox(s.initial_tips, 1e-8));
  EXPECT_TRUE(
      s.osc.K_p_end_effector.isApprox(300 * Eigen::Matrix3d::Identity()));
  // An anisotropic matrix with coupling distinguishes matrix tracking from
  // the old single scalar gain, and must apply to each of the three tasks.
  s.osc.K_p_end_effector = Vector3d(100, 200, 300).asDiagonal();
  s.osc.K_p_end_effector(0, 1) = 7;
  Control control(s);
  VectorXd target = s.initial_tips + VectorXd::Constant(9, .0005);
  ASSERT_TRUE(
      control.SetReference(MakeReference(target, VectorXd::Zero(9), .01)));
  control.Compute(s.sim.q_init_franka, VectorXd::Zero(9), .01);
  ASSERT_TRUE(control.success());
  ASSERT_EQ(control.debug().tracking_data.size(), 3);
  const Vector3d expected = s.osc.K_p_end_effector * Vector3d::Constant(.0005);
  for (const auto& task : control.debug().tracking_data) {
    ASSERT_EQ(task.yddot_command.size(), 3);
    EXPECT_TRUE(Eigen::Map<const Vector3d>(task.yddot_command.data())
                    .isApprox(expected, 1e-7));
  }
}
TEST(Trifinger, RepositionTimeoutAbortsC3AndPdAndAllowsFreshProposal) {
  for (const std::string task : {"yaw_180", "anything"}) {
    for (bool pd : {false, true}) {
      SCOPED_TRACE(task);
      SCOPED_TRACE(pd);
      Settings settings("", task);
      TrifingerLlmController planner(settings, pd);
      LcmTrajectory saved({}, {}, "", "", false);
      for (const auto& name : {"end_effector_position", "end_effector_velocity"}) {
        LcmTrajectory::Trajectory block;
        block.traj_name = name;
        block.datatypes = std::vector<std::string>(9, "double");
        block.time_vector = Eigen::Vector2d(0, 5);
        block.datapoints = MatrixXd::Zero(9, 2);
        if (std::string(name) == "end_effector_position")
          block.datapoints = settings.initial_tips.replicate(1, 2);
        saved.AddTrajectory(name, block);
      }
      auto trajectory = saved.GenerateLcmObject();
      trajectory.metadata.datetime = "before timeout";
      if (pd) ASSERT_TRUE(planner.SetTrajectory(trajectory));
      VectorXd x = settings.final;
      x.segment<7>(9) = settings.sim.q_init_objects.at(0);
      x.head(9) = settings.initial_tips;
      x.tail(15).setZero();
      ASSERT_TRUE(planner.SetSample(settings.initial_tips));
      planner.Update(x, 1);
      ASSERT_TRUE(planner.withdrawing());
      ASSERT_TRUE(planner.SetSample(settings.initial_tips));  // Retransmission.
      planner.Update(x, 9);
      EXPECT_NE(planner.debug().mode_switch_reason, 6);
      planner.Update(x, 9.01);
      EXPECT_FALSE(planner.active());
      EXPECT_FALSE(planner.ready());
      EXPECT_FALSE(planner.debug().llm_sample_is_valid);
      EXPECT_EQ(planner.debug().mode_switch_reason, 6);
      const VectorXd held = x.head(9);
      x[0] += .001;
      planner.Update(x, 9.1);
      EXPECT_EQ(planner.debug().mode_switch_reason, 6);
      const auto path = LcmTrajectory(planner.tracking().saved_traj);
      EXPECT_TRUE(path.GetTrajectory("end_effector_position_target").datapoints.col(0).isApprox(held));
      EXPECT_TRUE(path.GetTrajectory("end_effector_velocity_target").datapoints.isZero());
      EXPECT_FALSE(planner.SetSample(settings.initial_tips));
      ASSERT_TRUE(planner.SetSample(VectorXd::Zero(9)));  // Query clears stale command.
      ASSERT_TRUE(planner.SetSample(settings.initial_tips));
      trajectory.metadata.datetime = "new proposal";
      if (pd) ASSERT_TRUE(planner.SetTrajectory(trajectory));
      planner.Update(x, 10);
      EXPECT_NE(planner.debug().mode_switch_reason, 6);
      EXPECT_TRUE(planner.withdrawing());
      planner.Update(x, 18.01);
      EXPECT_EQ(planner.debug().mode_switch_reason, 6);
      // Fresh commands can arrive before a no-sample update runs.
      ASSERT_TRUE(planner.SetSample(VectorXd::Zero(9)));
      ASSERT_TRUE(planner.SetSample(settings.initial_tips));
      trajectory.metadata.datetime = "immediate retry";
      if (pd) ASSERT_TRUE(planner.SetTrajectory(trajectory));
      planner.Update(x, 18.02);
      EXPECT_NE(planner.debug().mode_switch_reason, 6);
    }
  }
}
}  // namespace dairlib::trifinger_llm
