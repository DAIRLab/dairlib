#include <gflags/gflags.h>

#include "examples/trifinger_LLM/trifinger_utils.h"
#include "lcm/lcm_trajectory.h"
#include "solvers/solver_options_io.h"
#include "systems/controllers/osc/external_force_tracking_data.h"
#include "systems/controllers/osc/trans_space_tracking_data.h"
#include "systems/framework/output_vector.h"
#include "systems/robot_lcm_systems.h"

#include "drake/common/trajectories/piecewise_polynomial.h"
#include "drake/lcm/drake_lcm.h"

namespace dairlib::trifinger_llm {
namespace {
void Fix(const drake::systems::InputPort<double>& port, Context* context,
         const VectorXd& p, const VectorXd& v, double t) {
  MatrixXd points(p.size(), 2), rates(p.size(), 2);
  points << p, p + .02 * v;
  rates << v, v;
  const auto curve =
      drake::trajectories::PiecewisePolynomial<double>::CubicHermite(
          Eigen::Vector2d(t, t + .02), points, rates);
  port.FixValue(context,
                drake::Value<drake::trajectories::Trajectory<double>>(curve));
}
VectorXd Interpolate(const VectorXd& times, const MatrixXd& values, double t) {
  if (t <= times[0]) return values.col(0);
  for (int k = 1; k < times.size(); ++k)
    if (t < times[k]) {
      const double fraction = (t - times[k - 1]) / (times[k] - times[k - 1]);
      return (1 - fraction) * values.col(k - 1) + fraction * values.col(k);
    }
  return values.col(values.cols() - 1);
}
}  // namespace
Control::Control(const Settings& settings)
    : settings_(settings), hold_(settings.osc.neutral_position) {
  const auto& g = settings.osc;
  osc_ = std::make_unique<systems::controllers::OperationalSpaceControl>(
      model.plant, model.context.get(), false);
  for (int i = 0; i < 3; ++i) {
    auto task =
        std::make_unique<systems::controllers::TransTaskSpaceTrackingData>(
            kTips[i], g.K_p_end_effector, g.K_d_end_effector, g.W_end_effector,
            model.plant, model.plant);
    task->AddPointToTrack(kTips[i]);
    task->DisableFeedforwardAccel({0, 1, 2});
    task->SetCmdAccelerationBounds(
        Vector3d::Constant(-g.end_effector_acceleration),
        Vector3d::Constant(g.end_effector_acceleration));
    osc_->AddTrackingData(std::move(task));
  }
  if (settings.execution.force_tracking) {
    for (const auto& tip : kTips) {
      auto force =
          std::make_unique<systems::controllers::ExternalForceTrackingData>(
              tip + "_force", g.W_ee_lambda, model.plant, model.plant, tip,
              Vector3d::Zero());
      osc_->AddForceTrackingData(std::move(force));
    }
  }
  osc_->SetAccelerationCostWeights(g.W_acceleration);
  osc_->SetInputCostWeights(g.W_input_regularization);
  osc_->SetInputSmoothingCostWeights(g.W_input_smoothing_regularization);
  osc_->SetContactSoftConstraintWeight(g.w_soft_constraint);
  osc_->SetContactFriction(g.mu);
  if (g.enforce_acceleration_constraints)
    osc_->EnableAccelerationConstraints();
  else
    osc_->DisableAccelerationConstraints();
  osc_->SetOsqpSolverOptions(
      Load<solvers::SolverOptionsFromYaml>(
          settings.controller.osc_qp_settings_file)
          .GetAsSolverOptions(drake::solvers::OsqpSolver::id()));
  osc_->Build();
  auto& qp = osc_->get_mutable_inverse_dynamics_qp();
  acceleration_ =
      qp.get_mutable_prog()
          .AddBoundingBoxConstraint(VectorXd::Constant(9, -100),
                                    VectorXd::Constant(9, 100), qp.dv())
          .evaluator();
  context_ = osc_->CreateDefaultContext();
}
bool Control::SetReference(const lcmt_timestamped_saved_traj& message) {
  if (!ValidTrajectoryMessage(message.saved_traj, 9)) return false;
  if (message.utime * 1e-6 < stamp_) return false;
  try {
    const LcmTrajectory saved(message.saved_traj);
    if (!saved.HasTrajectory("end_effector_position_target")) return false;
    const auto& p = saved.GetTrajectory("end_effector_position_target");
    if (p.time_vector.size() < 2 || p.datapoints.rows() != 9 ||
        p.datapoints.cols() != p.time_vector.size() ||
        !p.time_vector.allFinite() || !p.datapoints.allFinite())
      return false;
    for (int k = 0; k < p.time_vector.size(); ++k)
      if (k && p.time_vector[k] <= p.time_vector[k - 1])
        return false;
    MatrixXd v = MatrixXd::Zero(9, p.time_vector.size()), f = v;
    if (!saved.HasTrajectory("end_effector_velocity_target"))
      for (int k = 0; k + 1 < p.time_vector.size(); ++k)
        v.col(k) = (p.datapoints.col(k + 1) - p.datapoints.col(k)) /
                   (p.time_vector[k + 1] - p.time_vector[k]);
    for (const auto& [name, data] :
         std::vector<std::pair<std::string, MatrixXd*>>{
             {"end_effector_velocity_target", &v},
             {"end_effector_force_target", &f}}) {
      if (!saved.HasTrajectory(name)) continue;
      const auto& block = saved.GetTrajectory(name);
      if (block.datapoints.rows() != 9 || block.datapoints.cols() != v.cols() ||
          !block.time_vector.isApprox(p.time_vector) ||
          !block.datapoints.allFinite())
        return false;
      *data = block.datapoints;
    }
    times_ = p.time_vector;
    positions_ = p.datapoints;
    velocities_ = v;
    forces_ = f;
    stamp_ = message.utime * 1e-6;
    return true;
  } catch (const std::exception&) {
    return false;
  }
}
VectorXd Control::Compute(const VectorXd& q, const VectorXd& v, double time) {
  const auto& g = settings_.execution;
  model.plant.SetPositions(model.context.get(), q);
  model.plant.SetVelocities(model.context.get(), v);
  const bool fresh = times_.size() > 1 && time - stamp_ < g.max_plan_age &&
                     time >= times_[0] - g.max_plan_age &&
                     time <= times_[times_.size() - 1] + .02;
  VectorXd desired = hold_, velocity = VectorXd::Zero(9), force = velocity;
  if (fresh) {
    desired = Interpolate(times_, positions_, time);
    velocity =
        Interpolate(times_, velocities_, time).cwiseMax(-.12).cwiseMin(.12);
    force = Interpolate(times_, forces_, time);
    hold_ = desired;
  }
  context_->SetTime(time);
  systems::OutputVector<double> state(q, v, VectorXd::Zero(9));
  state.SetIMUAccelerations(Vector3d::Zero());
  state.set_timestamp(time);
  osc_->get_input_port_robot_output().FixValue(context_.get(), state);
  for (int i = 0; i < 3; ++i) {
    Fix(osc_->get_input_port_tracking_data(kTips[i]), context_.get(),
        desired.segment<3>(3 * i), velocity.segment<3>(3 * i), time);
  }
  // C3's input is the force each fingertip applies to the object. The OSC's
  // external forces act on the robot (M dv = B u + J^T lambda_e - bias), so
  // track the reaction. The iC3 trifinger OSC instead tracks +u with the
  // opposite dynamics sign; the two are identical.
  if (g.force_tracking)
    for (int i = 0; i < 3; ++i)
      Fix(osc_->get_input_port_tracking_data(kTips[i] + "_force"),
          context_.get(), -force.segment<3>(3 * i), Vector3d::Zero(), time);
  const double h = g.workspace_horizon;
  // Keep articulated joint stops and velocities in the OSC's feasible set.
  // The knee (middle-to-lower joint, closest to the tip) also stays at or
  // below kElbowOutKneeLimit, so a fingertip target beyond reach cannot
  // straighten the finger and flip its elbow toward the workspace center.
  VectorXd upper = model.plant.GetPositionUpperLimits();
  for (const auto* suffix : {"0", "120", "240"}) {
    const int knee =
        model.plant.GetJointByName(std::string("finger_middle_to_lower_joint_") + suffix)
            .position_start();
    upper[knee] = std::min(upper[knee], kElbowOutKneeLimit);
  }
  VectorXd lb = VectorXd::Constant(9, -100), ub = -lb;
  for (int j = 0; j < 9; ++j) {
    lb[j] = std::max(
        lb[j], 2 * (model.plant.GetPositionLowerLimits()[j] - q[j] - h * v[j]) /
                   (h * h));
    ub[j] = std::min(ub[j], 2 * (upper[j] - q[j] - h * v[j]) / (h * h));
    if (lb[j] > ub[j]) lb[j] = ub[j] = std::clamp(-10 * v[j], -100., 100.);
  }
  acceleration_->UpdateLowerBound(lb);
  acceleration_->UpdateUpperBound(ub);
  VectorXd torque = osc_->get_output_port_osc_command()
                        .Eval<systems::TimestampedVector<double>>(*context_)
                        .get_data();
  debug_ = osc_->get_output_port_osc_debug().Eval<lcmt_osc_output>(*context_);
  if (!osc_->last_solution_success() || !torque.allFinite()) {
    // Joint damping must be scaled by inertia: direct -Kd*v torques on these
    // very light links can destabilize the discrete contact simulation.
    MatrixXd mass(9, 9);
    VectorXd bias_force(9);
    model.plant.CalcMassMatrix(*model.context, &mass);
    model.plant.CalcBiasTerm(*model.context, &bias_force);
    const VectorXd brake = (-20 * v).cwiseMax(-100).cwiseMin(100);
    torque = mass * brake + bias_force -
             model.plant.CalcGravityGeneralizedForces(*model.context);
  }
  const VectorXd limits = model.plant.GetEffortUpperLimits();
  return torque.cwiseMax(-limits).cwiseMin(limits);
}
}  // namespace dairlib::trifinger_llm

#ifndef DAIRLIB_TRIFINGER_NO_MAIN

DEFINE_string(task, "yaw_180", "Trifinger task: yaw_180, pivot, jack or anything");
DEFINE_string(lcm_url, "udpm://239.255.76.67:7667?ttl=0", "LCM URL");
DEFINE_string(
    controller_parameters,
    "",
    "Controller parameter file");
DEFINE_bool(force_tracking, true,
            "Track planned contact forces (requires execution_params "
            "force_tracking); false for LLM PD playback");
namespace dairlib::trifinger_llm {
int Main(int argc, char** argv) {
  gflags::ParseCommandLineFlags(&argc, &argv, true);
  Settings settings(FLAGS_controller_parameters, FLAGS_task);
  settings.execution.force_tracking =
      settings.execution.force_tracking && FLAGS_force_tracking;
  Control control(settings);
  systems::RobotOutputReceiver receiver(control.model.plant);
  systems::RobotCommandSender sender(control.model.plant);
  auto rc = receiver.CreateDefaultContext(), sc = sender.CreateDefaultContext();
  drake::lcm::DrakeLcm bus(FLAGS_lcm_url);
  drake::lcm::Subscriber<lcmt_robot_output> joints(
      &bus, settings.channels.franka_state_channel);
  drake::lcm::Subscriber<lcmt_timestamped_saved_traj> plan(
      &bus, settings.channels.tracking_trajectory_actor_channel);
  int64_t count = 0, plan_count = 0;
  double last_control = -1;
  while (true) {
    bus.HandleSubscriptions(20);
    if (plan.count() != plan_count) {
      control.SetReference(plan.message());
      plan_count = plan.count();
    }
    if (joints.count() == count) continue;
    count = joints.count();
    receiver.get_input_port().FixValue(rc.get(), joints.message());
    const auto& measured =
        receiver.get_output_port().Eval<systems::OutputVector<double>>(*rc);
    const double t = joints.message().utime * 1e-6;
    if (t >= last_control &&
        t - last_control < 1 / settings.osc.controller_frequency - 1e-9)
      continue;
    last_control = t;
    systems::TimestampedVector<double> torque(
        control.Compute(measured.GetPositions(), measured.GetVelocities(), t));
    torque.set_timestamp(t);
    sender.get_input_port().FixValue(sc.get(), torque);
    // Like sampling_c3's OSC, publish the command on the input and OSC channels.
    const auto& command = sender.get_output_port().Eval<lcmt_robot_input>(*sc);
    drake::lcm::Publish(&bus, settings.channels.franka_input_channel, command);
    if (settings.channels.osc_channel != settings.channels.franka_input_channel)
      drake::lcm::Publish(&bus, settings.channels.osc_channel, command);
    // Publish debug at 100 Hz, rather than flooding the bus at 1 kHz.
    if (settings.osc.publish_debug_info && count % 10 == 0)
      drake::lcm::Publish(&bus, settings.channels.osc_debug_channel,
                          control.debug());
  }
}
}  // namespace dairlib::trifinger_llm
int main(int argc, char** argv) {
  return dairlib::trifinger_llm::Main(argc, argv);
}
#endif
