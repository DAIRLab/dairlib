#include <set>
#include <gtest/gtest.h>

#include "dairlib/lcmt_radio_out.hpp"
#include "examples/trifinger_LLM/trifinger_utils.h"

namespace dairlib::trifinger_llm {
TEST(Trifinger, PivotUsesTopCornerContactsAndExpandedWorkspace) {
  Settings s("", "pivot");
  EXPECT_TRUE(s.final.segment<4>(9).isApprox(Eigen::Vector4d(0, 1, 0, 0)));
  EXPECT_NEAR(s.initial_tips[4], -.03, 1e-8);
  EXPECT_NEAR(s.upper[0] - s.initial_tips[0], .08, 1e-10);
  EXPECT_NEAR(s.upper[2] - s.initial_tips[2], .05, 1e-10);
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
  measured.head(9) = planner.waypoint();
  planner.Update(measured, .06);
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
    EXPECT_GT(goal.angularDistance(initial), .5);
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
  measured.head(9) = planner.waypoint();
  planner.Update(measured, .06);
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
  planner.RequireStart();
  VectorXd measured = VectorXd::Zero(31);
  measured.head(9) = s.initial_tips;
  measured.segment<7>(9) = start;
  ASSERT_TRUE(planner.SetSample(s.initial_tips));
  planner.Update(measured, .01);
  measured.head(9) = planner.waypoint();
  planner.Update(measured, .06);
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
  outside[3] += .061;
  EXPECT_FALSE(InWorkspace(s, outside));
  EXPECT_NEAR(s.upper[3] - s.initial_tips[3], .06, 1e-12);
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
  const VectorXd waypoint = planner.waypoint();
  for (int i = 0; i < 3; ++i) {
    const Eigen::Vector3d start = x.segment<3>(3 * i);
    const Eigen::Vector3d goal = sample.segment<3>(3 * i);
    const Eigen::Vector3d middle = .5 * (start + goal);
    const Eigen::Vector2d segment = (goal - start).head<2>();
    Eigen::Vector2d direction = Eigen::Vector2d(-segment.y(), segment.x()).normalized();
    if (direction.dot(x.segment<2>(13) - middle.head<2>()) > 0) direction = -direction;
    Eigen::Vector3d expected = middle;
    expected.head<2>() += .075 * direction;
    // Waypoints, like every OSC reference, are clamped into the workspace.
    expected = expected.cwiseMax(s.lower.segment<3>(3 * i)).cwiseMin(s.upper.segment<3>(3 * i));
    EXPECT_TRUE(waypoint.segment<3>(3 * i).isApprox(expected, 1e-12));
  }
  // Moving cube feedback must not continually move an in-progress waypoint.
  x.segment<2>(13) = Eigen::Vector2d(-.02, .015);
  planner.Update(x, .02);
  EXPECT_TRUE(planner.waypoint().isApprox(waypoint, 1e-12));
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
    EXPECT_TRUE(planner.waypoint().segment<3>(3 * i).isApprox(expected, 1e-12));
  }
  x.head(9) = planner.waypoint();
  // One lagging finger prevents the global transition to approach/playback.
  x.segment<3>(6) = s.initial_tips.segment<3>(6);
  planner.Update(x, .1);
  EXPECT_TRUE(planner.withdrawing());
  EXPECT_FALSE(planner.active());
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
  for (int lagging = 0; lagging < 3; ++lagging) {
    measured.head(9) = controller.waypoint();
    measured.segment<3>(3 * lagging) = s.initial_tips.segment<3>(3 * lagging);
    controller.Update(measured, .1 + .1 * lagging);
    EXPECT_TRUE(controller.withdrawing());
    EXPECT_FALSE(controller.active());
  }
  measured.head(9) = controller.waypoint();
  controller.Update(measured, .4);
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
TEST(Trifinger, C3ReentryClampsPlansAndRepositionReferences) {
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
    // As in the iC3 trifinger example, every OSC reference, including
    // withdrawal waypoints, is clamped into the workspace.
    EXPECT_TRUE(InWorkspace(s, planner.waypoint(), 1e-12));
    EXPECT_TRUE(InWorkspace(s, LcmTrajectory(planner.tracking().saved_traj)
                                   .GetTrajectory("end_effector_position_target")
                                   .datapoints.col(1), 1e-12));
    measured.head(9) = planner.waypoint();
    planner.Update(measured, t += .05);
    EXPECT_FALSE(planner.withdrawing());
    ASSERT_TRUE(control.SetReference(planner.tracking()));
    const LcmTrajectory reposition(planner.tracking().saved_traj);
    EXPECT_LE(reposition.GetTrajectory("end_effector_position_target")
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
}  // namespace dairlib::trifinger_llm
