#include "systems/controllers/LLM_pd_controller.h"

#include <algorithm>
#include <cmath>
#include <iostream>
#include <utility>

#include "dairlib/lcmt_radio_out.hpp"
#include "examples/sampling_c3/reposition.h"

#include "drake/common/trajectories/piecewise_polynomial.h"
#include "systems/controllers/end_effector_tilt.h"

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
    : LLMPDController(plant.num_positions(), plant.num_velocities(),
                      std::move(controller_params), 1, verbose) {}

LLMPDController::LLMPDController(int num_positions, int num_velocities,
                                 SamplingC3ControllerParams controller_params,
                                 int num_end_effectors, bool verbose)
    : LLMPDController(num_positions, num_velocities,
                      std::move(controller_params), num_end_effectors,
                      3 * num_end_effectors, false, verbose) {}

LLMPDController::LLMPDController(int num_positions, int num_velocities,
                                 SamplingC3ControllerParams controller_params,
                                 JointSpaceActor actor, bool verbose)
    : LLMPDController(num_positions, num_velocities,
                      std::move(controller_params), actor.num_end_effectors,
                      actor.num_joints, true, verbose) {}

LLMPDController::LLMPDController(int num_positions, int num_velocities,
                                 SamplingC3ControllerParams controller_params,
                                 int num_end_effectors, int actor_coordinates,
                                 bool joint_space, bool verbose)
    : controller_params_(std::move(controller_params)),
      n_q_(num_positions),
      n_x_(n_q_ + num_velocities),
      num_end_effectors_(num_end_effectors),
      n_ee_(actor_coordinates),
      joint_space_(joint_space),
      N_(controller_params_.sampling_c3_options.N),
      dt_(controller_params_.sampling_c3_options.planning_dt_position),
      verbose_(verbose),
      reposition_target_(VectorXd::Zero(n_ee_)),
      ee_position_curr_(VectorXd::Zero(n_ee_)) {
  set_name("LLM_pd_controller");
  DRAKE_THROW_UNLESS(!joint_space_ ||
                     (!controller_params_.sampling_c3_options.planar_demo &&
                      !controller_params_.include_end_effector_orientation));
  DRAKE_DEMAND(N_ >= 2 && dt_ > 0 && num_end_effectors_ >= 1);
  DRAKE_DEMAND(n_q_ >= n_ee_ && num_velocities >= n_ee_);
  DRAKE_THROW_UNLESS(num_end_effectors_ == 1 ||
                     !controller_params_.include_end_effector_orientation);
  target_input_port_ = DeclareVectorInputPort("x_lcs_des", n_x_).get_index();
  final_target_input_port_ =
      DeclareVectorInputPort("x_lcs_final_des", n_x_).get_index();
  radio_port_ =
      DeclareAbstractInputPort("lcmt_radio_out", drake::Value<lcmt_radio_out>{})
          .get_index();
  lcs_state_input_port_ =
      DeclareVectorInputPort("x_lcs", TimestampedVector<double>(n_x_))
          .get_index();
  sample_input_port_ =
      DeclareVectorInputPort("sample_point", n_ee_).get_index();
  ee_trajectory_input_port_ =
      DeclareAbstractInputPort("ee_trajectory", drake::Value<lcmt_saved_traj>{})
          .get_index();

  reposition_ready_input_port_ =
      DeclareVectorInputPort("reposition_ready", 1).get_index();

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
    if (block.num_points < 2 || block.num_datatypes != n_ee_ ||
        block.time_vec.size() != static_cast<size_t>(block.num_points) ||
        block.datapoints.size() != static_cast<size_t>(n_ee_) ||
        block.datatypes.size() != static_cast<size_t>(n_ee_)) {
      throw std::invalid_argument(
          "LLM trajectory must have at least two knots for every actor "
          "coordinate");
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
  if (!trajectory.HasTrajectory(PositionName()) ||
      !trajectory.HasTrajectory(VelocityName())) {
    throw std::invalid_argument(std::string("Missing ") + PositionName() + "/" +
                                VelocityName());
  }
  const auto& position = trajectory.GetTrajectory(PositionName());
  const auto& velocity = trajectory.GetTrajectory(VelocityName());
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
  input_trajectory_ = uses_cubic_spline() ? ResampleCubicSpline(trajectory)
                                          : std::move(trajectory);
  last_message_ = std::move(encoded);
  llm_sample_is_valid_ = true;
  reposition_timed_out_ = false;
  descent_timer_.Reset();
  if (verbose_) std::cout << "LLMPDController: accepted new trajectory\n";
  return true;
}

LcmTrajectory LLMPDController::ResampleCubicSpline(
    const LcmTrajectory& knots) const {
  const auto& position = knots.GetTrajectory(PositionName());
  const auto& velocity = knots.GetTrajectory(VelocityName());
  const auto spline = PiecewisePolynomial<double>::CubicHermite(
      position.time_vector, position.datapoints, velocity.datapoints);
  const double start = spline.start_time(), end = spline.end_time();
  // Uniform samples no farther apart than spline_sample_dt_, including both
  // ends, so playback still starts at the sample and ends at the last knot.
  const int count =
      std::max(2, static_cast<int>(std::ceil(
                      (end - start) / spline_sample_dt_ - 1e-9)) + 1);
  LcmTrajectory dense({}, {}, "", "", false);
  LcmTrajectory::Trajectory p, v;
  p.traj_name = PositionName();
  v.traj_name = VelocityName();
  p.time_vector = v.time_vector = VectorXd::LinSpaced(count, start, end);
  p.datapoints.resize(n_ee_, count);
  v.datapoints.resize(n_ee_, count);
  for (int k = 0; k < count; ++k) {
    p.datapoints.col(k) = spline.value(p.time_vector[k]);
    v.datapoints.col(k) = spline.EvalDerivative(p.time_vector[k], 1);
  }
  p.datatypes = v.datatypes = std::vector<std::string>(n_ee_, "double");
  dense.AddTrajectory(p.traj_name, p);
  dense.AddTrajectory(v.traj_name, v);
  return dense;
}

drake::systems::EventStatus LLMPDController::ComputePlan(
    const Context<double>& context,
    DiscreteValues<double>* discrete_state) const {
  const auto& state =
      get_input_port_lcs_state().Eval<TimestampedVector<double>>(context);
  const VectorXd x = state.get_data();
  ee_position_curr_ = x.head(n_ee_);
  if (x.size() >= n_ee_ + 7) object_position_curr_ = x.segment<3>(n_ee_ + 4);
  const double time = context.get_time();
  discrete_state->get_mutable_value(plan_time_index_)[0] = time;

  // Accept plans while idle. A plan received during playback waits until the
  // current trajectory has finished; retransmissions cannot restart playback.
  if (!llm_sample_is_valid_ &&
      get_input_port_ee_trajectory().HasValue(context)) {
    if (AcceptTrajectory(
            get_input_port_ee_trajectory().Eval<lcmt_saved_traj>(context))) {
      reposition_target_ = get_input_port_sample().Eval(context);
      DRAKE_THROW_UNLESS(reposition_target_.allFinite());
      if (!controller_params_.sampling_c3_options.planar_demo)
        DRAKE_THROW_UNLESS(
            (input_trajectory_.GetTrajectory(PositionName()).datapoints.col(0) -
             reposition_target_)
                .cwiseAbs()
                .maxCoeff() <= .005);
    }
  }

  const bool descending = !joint_space_ && num_end_effectors_ == 1 &&
      !is_doing_c3_ && llm_sample_is_valid_ &&
      IsRepositionDescent(ee_position_curr_.head<3>(), reposition_target_.head<3>(),
                          controller_params_.reposition_params);
  if (descent_timer_.Expired(descending, reposition_target_, time, 6.0)) {
    AbortReposition();
    std::cout << "Reposition aborted: downward phase exceeded 6 seconds\n";
  }
  if (is_doing_c3_ && time >= playback_end_time_) {
    is_doing_c3_ = false;
    llm_sample_is_valid_ = false;
    if (verbose_) std::cout << "LLMPDController: trajectory finished\n";
  }
  bool reached =
      (reposition_ready_decides_ &&
       get_input_port_reposition_ready().HasValue(context)) ||
      (joint_space_
           ? (ee_position_curr_ - reposition_target_).cwiseAbs().maxCoeff() <=
                 .005
           : true);
  for (int ee = 0; !joint_space_ && ee < num_end_effectors_; ++ee)
    reached =
        reached &&
        (ee_position_curr_ - reposition_target_).segment<3>(3 * ee).norm() <=
            .005;
  const bool ready = !get_input_port_reposition_ready().HasValue(context) ||
                     get_input_port_reposition_ready().Eval(context)[0] > .5;
  if (llm_sample_is_valid_ && !is_doing_c3_ && reached && ready) {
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
  const auto& position = input_trajectory_.GetTrajectory(PositionName());
  const double offset = time - position.time_vector[0];
  for (const auto& name : {PositionName(), VelocityName()}) {
    auto block = input_trajectory_.GetTrajectory(name);
    if (controller_params_.sampling_c3_options.planar_demo) {
      if (std::string(name) == PositionName()) {
        for (int ee = 0; ee < num_end_effectors_; ++ee)
          block.datapoints.row(3 * ee + 2)
              .setConstant(controller_params_.sampling_params.z_height);
      } else {
        for (int ee = 0; ee < num_end_effectors_; ++ee)
          block.datapoints.row(3 * ee + 2).setZero();
      }
    }
    block.traj_name = std::string(name) + "_target";
    block.time_vector.array() += offset;
    c3_execution_lcm_traj_.AddTrajectory(block.traj_name, block);
  }
  const VectorXd times = position.time_vector.array() + offset;
  IncludeEEOrientationTargetIfEnabled(&c3_execution_lcm_traj_,
                                      ee_position_curr_.head<3>(), times);
  LcmTrajectory::Trajectory force;
  force.traj_name = InputTargetName();
  force.time_vector = times;
  force.datapoints = MatrixXd::Zero(n_ee_, times.size());
  force.datatypes = std::vector<std::string>(n_ee_, "double");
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
    knots = x.replicate(1, N_);
    if (joint_space_) {
      const VectorXd delta = reposition_target_ - x.head(n_ee_);
      const double duration = delta.cwiseAbs().maxCoeff() /
                              controller_params_.reposition_params.speed;
      for (int i = 0; i < N_; ++i) {
        const double fraction =
            duration > 1e-9 ? std::min(1., i * dt_ / duration) : 1.;
        knots.col(i).head(n_ee_) += fraction * delta;
      }
    } else {
      const int single_nq = n_q_ - n_ee_ + 3;
      const int single_nx = n_x_ - 2 * n_ee_ + 6;
      for (int ee = 0; ee < num_end_effectors_; ++ee) {
        VectorXd single(single_nx);
        single << x.segment<3>(3 * ee), x.segment(n_ee_, n_q_ - n_ee_),
            x.segment<3>(n_q_ + 3 * ee), x.tail(n_x_ - n_q_ - n_ee_);
        const MatrixXd path =
            Reposition(single_nq, single_nx, N_, single,
                       reposition_target_.segment<3>(3 * ee), dt_, false,
                       finished, controller_params_.reposition_params,
                       controller_params_.sampling_c3_options);
        knots.middleRows(3 * ee, 3) = path.topRows(3);
      }
    }
  } else {
    for (int i = 0; i < N_; ++i) {
      knots.col(i) = x;
      if (reposition_timed_out_) knots.col(i).head(n_ee_) = timeout_hold_;
    }
  }
  const VectorXd times = VectorXd::LinSpaced(N_, time, time + (N_ - 1) * dt_);
  repos_execution_lcm_traj_.ClearTrajectories();
  LcmTrajectory::Trajectory position;
  position.traj_name = PositionTargetName();
  position.time_vector = times;
  position.datapoints = knots.topRows(n_ee_);
  position.datatypes = std::vector<std::string>(n_ee_, "double");
  repos_execution_lcm_traj_.AddTrajectory(position.traj_name, position);
  // Preserve the original repositioner's position derivative. Explicit velocity
  // is used only for playback and for the idle zero-velocity hold.
  if (!llm_sample_is_valid_ || is_doing_c3_) {
    auto velocity = position;
    velocity.traj_name = VelocityTargetName();
    velocity.datapoints.setZero();
    repos_execution_lcm_traj_.AddTrajectory(velocity.traj_name, velocity);
  }
  auto force = position;
  force.traj_name = InputTargetName();
  force.datapoints.setZero();
  repos_execution_lcm_traj_.AddTrajectory(force.traj_name, force);
  IncludeEEOrientationTargetIfEnabled(&repos_execution_lcm_traj_,
                                      ee_position_curr_.head<3>(), times);
}

void LLMPDController::IncludeEEOrientationTargetIfEnabled(
    LcmTrajectory* trajectory, const Vector3d& position,
    const VectorXd& times) const {
  if (!controller_params_.include_end_effector_orientation &&
      !controller_params_.tilt_ee_away_from_object.value_or(false))
    return;
  Eigen::Quaterniond orientation = Eigen::Quaterniond::Identity();
  if (controller_params_.tilt_ee_away_from_object.value_or(false)) {
    // Fixed tilt with the flange pointing away from the (first) object, so
    // only the ball can touch it.
    orientation = TiltEndEffectorToward(
        TiltLeanAway(position, object_position_curr_, tilt_footprint_),
        controller_params_.reposition_params.max_tilt_angle * M_PI / 180.0);
    if (!TiltAllowedAtRadius(position,
                             controller_params_.tilt_ee_radius_limits)) {
      orientation = Eigen::Quaterniond::Identity();  // Near reach limits.
    }
  } else {
    Vector3d axis(position.y(), -position.x(), 0);
    const double angle = axis.norm() / 0.5 *
                         controller_params_.reposition_params.max_tilt_angle *
                         M_PI / 180.0;
    if (axis.norm() > 1e-12) {
      orientation =
          Eigen::Quaterniond(Eigen::AngleAxisd(angle, axis.normalized()));
    }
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
  output->mode_switch_reason = reposition_timed_out_ && !is_doing_c3_ ? 6 : 0;
  if (get_input_port_radio().HasValue(context)) {
    const auto& radio = get_input_port_radio().Eval<lcmt_radio_out>(context);
    output->is_teleop = radio.channel[14];
    output->is_force_tracking = !radio.channel[11];
  }
}

}  // namespace systems
}  // namespace dairlib
