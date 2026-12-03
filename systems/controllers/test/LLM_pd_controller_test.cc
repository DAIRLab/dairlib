#include "systems/controllers/LLM_pd_controller.h"

#include <gtest/gtest.h>

#include "systems/controllers/osc/trans_space_tracking_data.h"
#include "systems/trajectory_optimization/lcm_trajectory_systems.h"

namespace dairlib {
namespace systems {
namespace {

using drake::multibody::MultibodyPlant;
using drake::systems::Context;
using Eigen::MatrixXd;
using Eigen::Vector3d;
using Eigen::VectorXd;

lcmt_saved_traj MakeTrajectory(const std::string& id = "first") {
  LcmTrajectory::Trajectory position;
  position.traj_name = "end_effector_position";
  position.datatypes = std::vector<std::string>(3, "double");
  position.time_vector = VectorXd::LinSpaced(2, 0, 1);
  position.datapoints.resize(3, 2);
  position.datapoints << 0.4, 0.5, 0.1, 0.2, 0.05, 0.06;
  auto velocity = position;
  velocity.traj_name = "end_effector_velocity";
  // Deliberately differs from the derivative of the position trajectory.
  velocity.datapoints << 0.02, 0.04, 0, 0.01, 0, 0;
  auto message =
      LcmTrajectory({position, velocity},
                    {position.traj_name, velocity.traj_name}, "", "", false)
          .GenerateLcmObject();
  message.metadata.datetime = id;
  return message;
}

class LLMPDControllerTest : public ::testing::Test {
 protected:
  void SetUp() override {
    plant_.AddRigidBody(
        "body", drake::multibody::SpatialInertia<double>::MakeUnitary());
    plant_.Finalize();
    plant_context_ = plant_.CreateDefaultContext();
    plant_ad_ = drake::systems::System<double>::ToAutoDiffXd(plant_);
    plant_context_ad_ = plant_ad_->CreateDefaultContext();
    SamplingC3ControllerParams params{};
    params.include_end_effector_orientation = false;
    params.sampling_c3_options.N = 3;
    params.sampling_c3_options.planning_dt_position = 0.1;
    params.reposition_params.traj_type = kSpline;
    params.reposition_params.speed = 0.1;
    params.reposition_params.use_straight_line_traj_under_spline = 1;
    controller_ = std::make_unique<LLMPDController>(
        plant_, plant_context_.get(), *plant_ad_, plant_context_ad_.get(),
        std::vector<
            std::vector<drake::SortedPair<drake::geometry::GeometryId>>>{},
        params);
    context_ = controller_->CreateDefaultContext();
    SetPosition(Vector3d(0.3, 0.1, 0.05));
    controller_->get_input_port_sample().FixValue(context_.get(),
                                                  Vector3d(0.4, 0.1, 0.05));
    controller_->get_input_port_ee_trajectory().FixValue(context_.get(),
                                                         lcmt_saved_traj{});
  }

  void SetPosition(const Vector3d& position) {
    VectorXd x =
        VectorXd::Zero(plant_.num_positions() + plant_.num_velocities());
    x.head(3) = position;
    TimestampedVector<double> state(x);
    controller_->get_input_port_lcs_state().FixValue(context_.get(), state);
  }

  void Step(double time) {
    context_->SetTime(time);
    auto values = controller_->AllocateDiscreteVariables();
    controller_->CalcForcedDiscreteVariableUpdate(*context_, values.get());
    context_->get_mutable_discrete_state().SetFrom(*values);
  }

  const lcmt_sampling_c3_debug& Debug() {
    return controller_->get_output_port_debug().Eval<lcmt_sampling_c3_debug>(
        *context_);
  }

  lcmt_timestamped_saved_traj Output() {
    return controller_->get_output_port_traj_execute_actor()
        .Eval<lcmt_timestamped_saved_traj>(*context_);
  }

  MultibodyPlant<double> plant_{0.0};
  std::unique_ptr<Context<double>> plant_context_;
  std::unique_ptr<MultibodyPlant<drake::AutoDiffXd>> plant_ad_;
  std::unique_ptr<Context<drake::AutoDiffXd>> plant_context_ad_;
  std::unique_ptr<LLMPDController> controller_;
  std::unique_ptr<Context<double>> context_;
};

TEST_F(LLMPDControllerTest, IdleRepositionPlaybackFinishAndRearm) {
  EXPECT_FALSE(controller_->llm_sample_is_valid());
  Step(10);
  EXPECT_FALSE(Debug().is_c3_mode);
  auto idle = LcmTrajectory(Output().saved_traj);
  EXPECT_TRUE(idle.GetTrajectory("end_effector_position_target")
                  .datapoints.col(0)
                  .isApprox(Vector3d(0.3, 0.1, 0.05)));
  EXPECT_TRUE(
      idle.GetTrajectory("end_effector_velocity_target").datapoints.isZero());

  controller_->get_input_port_ee_trajectory().FixValue(context_.get(),
                                                       MakeTrajectory());
  Step(11);
  EXPECT_TRUE(controller_->llm_sample_is_valid());
  EXPECT_FALSE(Debug().is_c3_mode);

  SetPosition(Vector3d(0.4, 0.1, 0.05));
  Step(15);  // Repositioning time must not consume the playback duration.
  EXPECT_TRUE(Debug().is_c3_mode);
  EXPECT_TRUE(Debug().llm_sample_is_valid);
  auto playback = LcmTrajectory(Output().saved_traj);
  EXPECT_DOUBLE_EQ(
      playback.GetTrajectory("end_effector_position_target").time_vector[0],
      15);
  EXPECT_DOUBLE_EQ(
      playback.GetTrajectory("end_effector_position_target").time_vector[1],
      16);
  EXPECT_TRUE(playback.GetTrajectory("end_effector_velocity_target")
                  .datapoints.col(0)
                  .isApprox(Vector3d(0.02, 0, 0)));
  Step(15.5);
  EXPECT_TRUE(Debug().llm_sample_is_valid);
  EXPECT_DOUBLE_EQ(LcmTrajectory(Output().saved_traj)
                       .GetTrajectory("end_effector_position_target")
                       .time_vector[0],
                   15);
  Step(16);
  EXPECT_FALSE(Debug().is_c3_mode);
  EXPECT_FALSE(controller_->llm_sample_is_valid());
  Step(17);  // Cached message or identical retransmission must stay consumed.
  EXPECT_FALSE(controller_->llm_sample_is_valid());

  controller_->get_input_port_ee_trajectory().FixValue(
      context_.get(), MakeTrajectory("second"));
  Step(18);
  EXPECT_TRUE(Debug().is_c3_mode);
  EXPECT_TRUE(controller_->llm_sample_is_valid());
}

TEST_F(LLMPDControllerTest, NewPlanDoesNotInterruptPlayback) {
  SetPosition(Vector3d(0.4, 0.1, 0.05));
  controller_->get_input_port_ee_trajectory().FixValue(context_.get(),
                                                       MakeTrajectory());
  Step(10);
  controller_->get_input_port_ee_trajectory().FixValue(context_.get(),
                                                       MakeTrajectory("next"));
  Step(10.5);
  EXPECT_DOUBLE_EQ(LcmTrajectory(Output().saved_traj)
                       .GetTrajectory("end_effector_position_target")
                       .time_vector[0],
                   10);
  Step(11);
  EXPECT_FALSE(controller_->llm_sample_is_valid());
  Step(12);
  EXPECT_TRUE(controller_->llm_sample_is_valid());
  EXPECT_DOUBLE_EQ(LcmTrajectory(Output().saved_traj)
                       .GetTrajectory("end_effector_position_target")
                       .time_vector[0],
                   12);
}

TEST_F(LLMPDControllerTest, PlanarPlaybackFixesHeightAndVerticalVelocity) {
  SamplingC3ControllerParams params{};
  params.include_end_effector_orientation = false;
  params.sampling_c3_options.N = 3;
  params.sampling_c3_options.planning_dt_position = 0.1;
  params.sampling_c3_options.planar_demo = true;
  params.sampling_params.z_height = 0.002;
  controller_ = std::make_unique<LLMPDController>(
      plant_, plant_context_.get(), *plant_ad_, plant_context_ad_.get(),
      std::vector<std::vector<drake::SortedPair<drake::geometry::GeometryId>>>{},
      params);
  context_ = controller_->CreateDefaultContext();
  const Vector3d sample(0.4, 0.1, 0.002);
  SetPosition(sample);
  controller_->get_input_port_sample().FixValue(context_.get(), sample);
  auto message = MakeTrajectory();
  message.trajectories[1].datapoints[2] = {0.1, 0.2};
  controller_->get_input_port_ee_trajectory().FixValue(context_.get(), message);
  Step(10);
  ASSERT_TRUE(Debug().is_c3_mode);
  const LcmTrajectory playback(Output().saved_traj);
  const auto& position = playback.GetTrajectory("end_effector_position_target");
  const auto& velocity = playback.GetTrajectory("end_effector_velocity_target");
  EXPECT_TRUE(position.datapoints.row(2).isApprox(
      Eigen::RowVector2d::Constant(0.002)));
  EXPECT_TRUE(velocity.datapoints.row(2).isZero());
  EXPECT_DOUBLE_EQ(position.datapoints(0, 1), 0.5);
  EXPECT_DOUBLE_EQ(velocity.datapoints(0, 1), 0.04);
}

TEST_F(LLMPDControllerTest, MalformedTrajectoryRejected) {
  auto bad = MakeTrajectory();
  bad.trajectories[0].num_datatypes = 2;
  controller_->get_input_port_ee_trajectory().FixValue(context_.get(), bad);
  EXPECT_THROW(Step(10), std::invalid_argument);
  EXPECT_FALSE(controller_->llm_sample_is_valid());
  bad = MakeTrajectory();
  bad.trajectories[0].time_vec[1] = 0;
  controller_->get_input_port_ee_trajectory().FixValue(context_.get(), bad);
  EXPECT_THROW(Step(10), std::invalid_argument);
}

TEST_F(LLMPDControllerTest, OscReceivesIndependentVelocityWithLegacyFallback) {
  SetPosition(Vector3d(0.4, 0.1, 0.05));
  controller_->get_input_port_ee_trajectory().FixValue(context_.get(),
                                                       MakeTrajectory());
  Step(10);
  LcmTrajectoryReceiver receiver("end_effector_position_target");
  auto receiver_context = receiver.CreateDefaultContext();
  receiver.get_input_port_trajectory().FixValue(receiver_context.get(),
                                                Output());
  const auto& trajectory =
      receiver.get_output_port_trajectory()
          .Eval<drake::trajectories::Trajectory<double>>(*receiver_context);
  ASSERT_EQ(trajectory.rows(), 6);
  EXPECT_TRUE(
      trajectory.value(10.5).topRows(3).isApprox(Vector3d(0.45, 0.15, 0.055)));

  controllers::TransTaskSpaceTrackingData tracking(
      "ee", MatrixXd::Identity(3, 3), MatrixXd::Identity(3, 3),
      MatrixXd::Identity(3, 3), plant_, plant_);
  tracking.AddPointToTrack("body");
  const VectorXd actual = plant_.GetPositionsAndVelocities(*plant_context_);
  tracking.Update(actual, *plant_context_, actual, *plant_context_, trajectory,
                  10.5, 0, -1, VectorXd::Zero(plant_.num_velocities()));
  EXPECT_TRUE(tracking.GetYdotDes().isApprox(Vector3d(0.03, 0.005, 0)));
  EXPECT_TRUE(tracking.GetYddotDes().isApprox(Vector3d(0.02, 0.01, 0)));

  LcmTrajectory legacy(Output().saved_traj);
  const auto position = legacy.GetTrajectory("end_effector_position_target");
  lcmt_timestamped_saved_traj message{};
  message.utime = 10000000;
  message.saved_traj =
      LcmTrajectory({position}, {position.traj_name}, "", "", false)
          .GenerateLcmObject();
  receiver.get_input_port_trajectory().FixValue(receiver_context.get(),
                                                message);
  const auto& legacy_trajectory =
      receiver.get_output_port_trajectory()
          .Eval<drake::trajectories::Trajectory<double>>(*receiver_context);
  ASSERT_EQ(legacy_trajectory.rows(), 3);
  tracking.Update(actual, *plant_context_, actual, *plant_context_,
                  legacy_trajectory, 10.5, 0, -1,
                  VectorXd::Zero(plant_.num_velocities()));
  EXPECT_TRUE(tracking.GetYdotDes().isApprox(Vector3d(0.1, 0.1, 0.01)));
}

TEST_F(LLMPDControllerTest, CubicSplinePlaybackResamplesHermiteKnots) {
  controller_->UseCubicSpline(0.1);
  SetPosition(Vector3d(0.4, 0.1, 0.05));
  controller_->get_input_port_ee_trajectory().FixValue(context_.get(),
                                                       MakeTrajectory());
  Step(10);
  ASSERT_TRUE(Debug().is_c3_mode);
  const auto playback = LcmTrajectory(Output().saved_traj);
  const auto& p = playback.GetTrajectory("end_effector_position_target");
  const auto& v = playback.GetTrajectory("end_effector_velocity_target");
  ASSERT_EQ(p.time_vector.size(), 11);
  EXPECT_DOUBLE_EQ(p.time_vector[0], 10);
  EXPECT_DOUBLE_EQ(p.time_vector[10], 11);
  // Knots and their slopes are reproduced at the ends.
  EXPECT_TRUE(p.datapoints.col(0).isApprox(Vector3d(0.4, 0.1, 0.05)));
  EXPECT_TRUE(p.datapoints.col(10).isApprox(Vector3d(0.5, 0.2, 0.06)));
  EXPECT_TRUE(v.datapoints.col(0).isApprox(Vector3d(0.02, 0, 0)));
  EXPECT_TRUE(v.datapoints.col(10).isApprox(Vector3d(0.04, 0.01, 0)));
  // Hermite midpoint: (p0 + p1) / 2 + h (m0 - m1) / 8, h = 1.
  const Vector3d midpoint = Vector3d(0.45, 0.15, 0.055) +
                            (Vector3d(0.02, 0, 0) - Vector3d(0.04, 0.01, 0)) / 8;
  EXPECT_TRUE(p.datapoints.col(5).isApprox(midpoint, 1e-12));
  // Velocity: 1.5 (p1 - p0) / h - (m0 + m1) / 4.
  const Vector3d mid_velocity =
      1.5 * Vector3d(0.1, 0.1, 0.01) -
      (Vector3d(0.02, 0, 0) + Vector3d(0.04, 0.01, 0)) / 4;
  EXPECT_TRUE(v.datapoints.col(5).isApprox(mid_velocity, 1e-12));
  Step(11);
  EXPECT_FALSE(Debug().is_c3_mode);
}


TEST(RepositionTimerTest, RetransmissionsPhaseChangesAndClockResets) {
  RepositionTimer timer;
  VectorXd target = Vector3d(.4, .1, .05);
  EXPECT_FALSE(timer.Expired(true, target, 10, 6));
  EXPECT_FALSE(timer.Expired(true, target, 16, 6));
  EXPECT_TRUE(timer.Expired(true, target, 16.001, 6));
  EXPECT_FALSE(timer.Expired(false, target, 17, 6));
  EXPECT_FALSE(timer.Expired(true, target, 18, 6));
  target[0] += .01;
  EXPECT_FALSE(timer.Expired(true, target, 24.1, 6));
  EXPECT_FALSE(timer.Expired(true, target, 1, 6));
  EXPECT_FALSE(timer.Expired(true, target, 7, 6));
  EXPECT_TRUE(timer.Expired(true, target, 7.01, 6));
}

TEST_F(LLMPDControllerTest, DownwardRepositionTimesOutAndRejectsOldPlan) {
  SamplingC3ControllerParams params{};
  params.include_end_effector_orientation = false;
  params.sampling_c3_options.N = 3;
  params.sampling_c3_options.planning_dt_position = .1;
  params.reposition_params.traj_type = kPiecewiseLinear;
  params.reposition_params.speed = .1;
  params.reposition_params.pwl_waypoint_height = .2;
  params.sampling_c3_options.workspace_margins = 0;
  params.sampling_c3_options.workspace_limits = {
      (VectorXd(5) << 1, 0, 0, -1, 1).finished(),
      (VectorXd(5) << 0, 1, 0, -1, 1).finished(),
      (VectorXd(5) << 0, 0, 1, 0, 1).finished()};
  params.reposition_params.use_straight_line_traj_under_piecewise_linear = .008;
  controller_ = std::make_unique<LLMPDController>(7, 6, params);
  context_ = controller_->CreateDefaultContext();
  // Horizontal travel and upward movement are outside the timed phase.
  controller_->get_input_port_sample().FixValue(context_.get(), Vector3d(.4, .1, .05));
  controller_->get_input_port_ee_trajectory().FixValue(context_.get(), MakeTrajectory());
  EXPECT_FALSE(IsRepositionDescent(Vector3d(.2, .1, .15), Vector3d(.4, .1, .05), params.reposition_params));
  EXPECT_FALSE(IsRepositionDescent(Vector3d(.4, .1, .02), Vector3d(.4, .1, .05), params.reposition_params));
  SetPosition(Vector3d(.2, .1, .15));
  Step(0);
  Step(20);
  EXPECT_TRUE(Debug().llm_sample_is_valid);  // More than six seconds horizontally.
  SetPosition(Vector3d(.4, .1, .15));
  Step(21);
  Step(27);
  EXPECT_TRUE(Debug().llm_sample_is_valid);
  Step(27.01);
  EXPECT_FALSE(Debug().llm_sample_is_valid);
  EXPECT_FALSE(Debug().is_c3_mode);
  EXPECT_EQ(Debug().mode_switch_reason, 6);
  // A stale retransmission cannot restart, and the hold does not follow drift.
  SetPosition(Vector3d(.401, .1, .149));
  Step(28);
  EXPECT_FALSE(Debug().llm_sample_is_valid);
  const auto held = LcmTrajectory(Output().saved_traj)
                        .GetTrajectory("end_effector_position_target").datapoints;
  EXPECT_TRUE(held.col(0).isApprox(Vector3d(.4, .1, .15)));
  controller_->get_input_port_ee_trajectory().FixValue(context_.get(), MakeTrajectory("second"));
  Step(29);
  EXPECT_TRUE(Debug().llm_sample_is_valid);
  EXPECT_EQ(Debug().mode_switch_reason, 0);
}

}  // namespace
}  // namespace systems
}  // namespace dairlib
