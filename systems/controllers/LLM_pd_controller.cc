#include "systems/controllers/LLM_pd_controller.h"

#include <cmath>
#include <iostream>
#include <utility>

#include "dairlib/lcmt_radio_out.hpp"
#include "examples/sampling_c3/reposition.h"

#include "drake/common/trajectories/piecewise_polynomial.h"

namespace dairlib {
namespace systems {

using drake::systems::Context;
using drake::systems::DiscreteValues;
using drake::trajectories::PiecewisePolynomial;
using Eigen::MatrixXd;
using Eigen::Vector3d;
using Eigen::VectorXd;

LLMPDController::LLMPDController(
    drake::multibody::MultibodyPlant<double>& plant, Context<double>*,
    drake::multibody::MultibodyPlant<drake::AutoDiffXd>&,
    Context<drake::AutoDiffXd>*,
    const std::vector<
        std::vector<drake::SortedPair<drake::geometry::GeometryId>>>&,
    SamplingC3ControllerParams controller_params, bool verbose)
    : controller_params_(std::move(controller_params)),
      n_q_(plant.num_positions()),
      n_x_(n_q_ + plant.num_velocities()),
      N_(controller_params_.sampling_c3_options.N),
      dt_(controller_params_.sampling_c3_options.planning_dt_position),
      verbose_(verbose) {
  set_name("LLM_pd_controller");
  DRAKE_DEMAND(N_ >= 2 && dt_ > 0);
  target_input_port_ = DeclareVectorInputPort("x_lcs_des", n_x_).get_index();
  final_target_input_port_ =
      DeclareVectorInputPort("x_lcs_final_des", n_x_).get_index();
  radio_port_ =
      DeclareAbstractInputPort("lcmt_radio_out", drake::Value<lcmt_radio_out>{})
          .get_index();
  lcs_state_input_port_ =
      DeclareVectorInputPort("x_lcs", TimestampedVector<double>(n_x_))
          .get_index();
  sample_input_port_ = DeclareVectorInputPort("sample_point", 3).get_index();
  ee_trajectory_input_port_ =
      DeclareAbstractInputPort("ee_trajectory", drake::Value<lcmt_saved_traj>{})
          .get_index();

  c3_traj_execute_actor_port_ =
      DeclareAbstractOutputPort("c3_traj_execute_actor",
                                lcmt_timestamped_saved_traj(),
                                &LLMPDController::OutputC3TrajExecuteActor)
          .get_index();
  repos_traj_execute_actor_port_ =
      DeclareAbstractOutputPort("repos_traj_execute_actor",
                                lcmt_timestamped_saved_traj(),
                                &LLMPDController::OutputReposTrajExecuteActor)
          .get_index();
  traj_execute_actor_port_ =
      DeclareAbstractOutputPort("traj_execute_actor",
                                lcmt_timestamped_saved_traj(),
                                &LLMPDController::OutputTrajExecuteActor)
          .get_index();
  is_c3_mode_port_ =
      DeclareAbstractOutputPort("is_c3_mode", lcmt_timestamped_saved_traj(),
                                &LLMPDController::OutputIsC3Mode)
          .get_index();
  debug_lcmt_port_ =
      DeclareAbstractOutputPort("sampling_c3_debug", lcmt_sampling_c3_debug(),
                                &LLMPDController::OutputDebug)
          .get_index();
  plan_time_index_ = DeclareDiscreteState(1);
  DeclareForcedDiscreteUpdateEvent(&LLMPDController::ComputePlan);
}

bool LLMPDController::AcceptTrajectory(const lcmt_saved_traj& message) const {
  if (message.num_trajectories == 0)
    return false;  // Subscriber's initial value.
  // Validate the wire representation before LcmTrajectory maps its arrays.
  if (message.num_trajectories != 2 || message.trajectories.size() != 2 ||
      message.trajectory_names.size() != 2) {
    throw std::invalid_argument(
        "LLM trajectory must contain position and velocity");
  }
  for (const auto& block : message.trajectories) {
    if (block.num_points < 2 || block.num_datatypes != 3 ||
        block.time_vec.size() != static_cast<size_t>(block.num_points) ||
        block.datapoints.size() != 3 || block.datatypes.size() != 3) {
      throw std::invalid_argument(
          "LLM trajectory must have at least two 3D knots");
    }
    for (const auto& row : block.datapoints) {
      if (row.size() != static_cast<size_t>(block.num_points)) {
        throw std::invalid_argument(
            "LLM trajectory knot dimensions do not match");
      }
    }
  }
  std::vector<uint8_t> encoded(message.getEncodedSize());
  message.encode(encoded.data(), 0, encoded.size());
  if (encoded == last_message_) return false;
  LcmTrajectory trajectory(message);
  if (!trajectory.HasTrajectory("end_effector_position") ||
      !trajectory.HasTrajectory("end_effector_velocity")) {
    throw std::invalid_argument(
        "Missing end_effector_position/end_effector_velocity");
  }
  const auto& position = trajectory.GetTrajectory("end_effector_position");
  const auto& velocity = trajectory.GetTrajectory("end_effector_velocity");
  if (!position.datapoints.allFinite() || !velocity.datapoints.allFinite() ||
      !position.time_vector.allFinite() || !velocity.time_vector.allFinite() ||
      position.time_vector.size() != velocity.time_vector.size() ||
      !position.time_vector.isApprox(velocity.time_vector, 1e-12)) {
    throw std::invalid_argument(
        "Position and velocity require finite, matching times");
  }
  for (int i = 1; i < position.time_vector.size(); ++i) {
    if (position.time_vector[i] <= position.time_vector[i - 1]) {
      throw std::invalid_argument(
          "LLM trajectory times must strictly increase");
    }
  }
  // Validate that Drake can reconstruct both first-order holds.
  PiecewisePolynomial<double>::FirstOrderHold(position.time_vector,
                                              position.datapoints);
  PiecewisePolynomial<double>::FirstOrderHold(velocity.time_vector,
                                              velocity.datapoints);
  input_trajectory_ = std::move(trajectory);
  last_message_ = std::move(encoded);
  llm_sample_is_valid_ = true;
  if (verbose_) std::cout << "LLMPDController: accepted new trajectory\n";
  return true;
}

drake::systems::EventStatus LLMPDController::ComputePlan(
    const Context<double>& context,
    DiscreteValues<double>* discrete_state) const {
  const auto& state =
      get_input_port_lcs_state().Eval<TimestampedVector<double>>(context);
  const VectorXd x = state.get_data();
  ee_position_curr_ = x.head(3);
  const double time = context.get_time();
  discrete_state->get_mutable_value(plan_time_index_)[0] = time;

  // Accept plans while idle. A plan received during playback waits until the
  // current trajectory has finished; retransmissions cannot restart playback.
  if (!llm_sample_is_valid_ &&
      get_input_port_ee_trajectory().HasValue(context)) {
    if (AcceptTrajectory(
            get_input_port_ee_trajectory().Eval<lcmt_saved_traj>(context))) {
      reposition_target_ = get_input_port_sample().Eval(context).head(3);
      DRAKE_THROW_UNLESS(reposition_target_.allFinite());
    }
  }

  if (is_doing_c3_ && time >= playback_end_time_) {
    is_doing_c3_ = false;
    llm_sample_is_valid_ = false;
    if (verbose_) std::cout << "LLMPDController: trajectory finished\n";
  }
  if (llm_sample_is_valid_ && !is_doing_c3_ &&
      (ee_position_curr_ - reposition_target_).norm() <= 0.005) {
    StartPlayback(time);
  }
  UpdateRepositioningExecutionTrajectory(x, time);
  if (!is_doing_c3_) {
    // Keep every published port valid before the first plan and after playback.
    c3_execution_lcm_traj_ = repos_execution_lcm_traj_;
  }
  return drake::systems::EventStatus::Succeeded();
}

void LLMPDController::StartPlayback(double time) const {
  c3_execution_lcm_traj_.ClearTrajectories();
  const auto& position =
      input_trajectory_.GetTrajectory("end_effector_position");
  const double offset = time - position.time_vector[0];
  for (const auto& name : {"end_effector_position", "end_effector_velocity"}) {
    auto block = input_trajectory_.GetTrajectory(name);
    if (controller_params_.sampling_c3_options.planar_demo) {
      if (std::string(name) == "end_effector_position") {
        block.datapoints.row(2).setConstant(controller_params_.sampling_params.z_height);
      } else {
        block.datapoints.row(2).setZero();
      }
    }
    block.traj_name = std::string(name) + "_target";
    block.time_vector.array() += offset;
    c3_execution_lcm_traj_.AddTrajectory(block.traj_name, block);
  }
  const VectorXd times = position.time_vector.array() + offset;
  IncludeEEOrientationTargetIfEnabled(&c3_execution_lcm_traj_,
                                      ee_position_curr_, times);
  LcmTrajectory::Trajectory force;
  force.traj_name = "end_effector_force_target";
  force.time_vector = times;
  force.datapoints = MatrixXd::Zero(3, times.size());
  force.datatypes = std::vector<std::string>(3, "double");
  c3_execution_lcm_traj_.AddTrajectory(force.traj_name, force);
  playback_end_time_ = times[times.size() - 1];
  is_doing_c3_ = true;
  // Validity persists throughout both repositioning and playback.
  if (verbose_) std::cout << "LLMPDController: entering C3 mode for playback\n";
}

void LLMPDController::UpdateRepositioningExecutionTrajectory(
    const VectorXd& x, double time) const {
  MatrixXd knots(n_x_, N_);
  if (llm_sample_is_valid_ && !is_doing_c3_) {
    bool finished = false;
    knots = Reposition(n_q_, n_x_, N_, x, reposition_target_, dt_, false,
                       finished, controller_params_.reposition_params,
                       controller_params_.sampling_c3_options);
  } else {
    for (int i = 0; i < N_; ++i) knots.col(i) = x;
  }
  const VectorXd times = VectorXd::LinSpaced(N_, time, time + (N_ - 1) * dt_);
  repos_execution_lcm_traj_.ClearTrajectories();
  LcmTrajectory::Trajectory position;
  position.traj_name = "end_effector_position_target";
  position.time_vector = times;
  position.datapoints = knots.topRows(3);
  position.datatypes = std::vector<std::string>(3, "double");
  repos_execution_lcm_traj_.AddTrajectory(position.traj_name, position);
  // Preserve the original repositioner's position derivative. Explicit velocity
  // is used only for playback and for the idle zero-velocity hold.
  if (!llm_sample_is_valid_ || is_doing_c3_) {
    auto velocity = position;
    velocity.traj_name = "end_effector_velocity_target";
    velocity.datapoints.setZero();
    repos_execution_lcm_traj_.AddTrajectory(velocity.traj_name, velocity);
  }
  auto force = position;
  force.traj_name = "end_effector_force_target";
  force.datapoints.setZero();
  repos_execution_lcm_traj_.AddTrajectory(force.traj_name, force);
  IncludeEEOrientationTargetIfEnabled(&repos_execution_lcm_traj_,
                                      ee_position_curr_, times);
}

void LLMPDController::IncludeEEOrientationTargetIfEnabled(
    LcmTrajectory* trajectory, const Vector3d& position,
    const VectorXd& times) const {
  if (!controller_params_.include_end_effector_orientation) return;
  Vector3d axis(position.y(), -position.x(), 0);
  const double angle = axis.norm() / 0.5 *
                       controller_params_.reposition_params.max_tilt_angle *
                       M_PI / 180.0;
  Eigen::Quaterniond orientation = Eigen::Quaterniond::Identity();
  if (axis.norm() > 1e-12) {
    orientation =
        Eigen::Quaterniond(Eigen::AngleAxisd(angle, axis.normalized()));
  }
  LcmTrajectory::Trajectory block;
  block.traj_name = "end_effector_orientation_target";
  block.time_vector = times;
  const Eigen::Vector4d q(orientation.w(), orientation.x(), orientation.y(),
                          orientation.z());
  block.datapoints = q.replicate(1, times.size());
  block.datatypes = std::vector<std::string>(4, "double");
  trajectory->AddTrajectory(block.traj_name, block);
}

void LLMPDController::OutputC3TrajExecuteActor(
    const Context<double>& context, lcmt_timestamped_saved_traj* output) const {
  output->saved_traj = c3_execution_lcm_traj_.GenerateLcmObject();
  output->utime = context.get_time() * 1e6;
}

void LLMPDController::OutputReposTrajExecuteActor(
    const Context<double>& context, lcmt_timestamped_saved_traj* output) const {
  output->saved_traj = repos_execution_lcm_traj_.GenerateLcmObject();
  output->utime = context.get_time() * 1e6;
}

void LLMPDController::OutputTrajExecuteActor(
    const Context<double>& context, lcmt_timestamped_saved_traj* output) const {
  if (is_doing_c3_)
    OutputC3TrajExecuteActor(context, output);
  else
    OutputReposTrajExecuteActor(context, output);
}

void LLMPDController::OutputIsC3Mode(
    const Context<double>& context, lcmt_timestamped_saved_traj* output) const {
  LcmTrajectory::Trajectory mode;
  mode.traj_name = "is_c3_mode";
  mode.time_vector = VectorXd::Zero(1);
  mode.datapoints = MatrixXd::Constant(1, 1, is_doing_c3_);
  mode.datatypes = {"bool"};
  output->saved_traj = LcmTrajectory({mode}, {mode.traj_name}, "", "", false)
                           .GenerateLcmObject();
  output->utime = context.get_time() * 1e6;
}

void LLMPDController::OutputDebug(const Context<double>& context,
                                  lcmt_sampling_c3_debug* output) const {
  *output = lcmt_sampling_c3_debug{};
  output->utime = context.get_time() * 1e6;
  output->is_c3_mode = is_doing_c3_;
  output->llm_sample_is_valid = llm_sample_is_valid_;
  if (get_input_port_radio().HasValue(context)) {
    const auto& radio = get_input_port_radio().Eval<lcmt_radio_out>(context);
    output->is_teleop = radio.channel[14];
    output->is_force_tracking = !radio.channel[11];
  }
}

}  // namespace systems
}  // namespace dairlib
