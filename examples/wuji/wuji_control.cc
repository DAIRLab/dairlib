#include "examples/wuji/wuji_control.h"

#include "lcm/lcm_trajectory.h"
#include "solvers/solver_options_io.h"
#include "systems/controllers/osc/external_force_tracking_data.h"
#include "systems/controllers/osc/trans_space_tracking_data.h"

#include "drake/common/trajectories/piecewise_polynomial.h"

namespace dairlib::wuji {
using drake::trajectories::PiecewisePolynomial;
using Trajectory = drake::trajectories::Trajectory<double>;
using systems::controllers::ExternalForceTrackingData;
using systems::controllers::JointSpaceTrackingData;
using systems::controllers::TransTaskSpaceTrackingData;
namespace {
std::string Task(int i) { return kFingerNames[i] + "_position"; }
std::string Force(int i) { return kFingerNames[i] + "_force"; }
void FixTrajectory(const drake::systems::InputPort<double>& port,
                   Context* context, const VectorXd& position,
                   const VectorXd& velocity, double t) {
  MatrixXd values(position.size(), 2), rates(position.size(), 2);
  values.col(0) = position;
  values.col(1) = position + .02 * velocity;
  rates.col(0) = velocity;
  rates.col(1) = velocity;
  Eigen::Vector2d times(t, t + .02);
  const auto curve =
      PiecewisePolynomial<double>::CubicHermite(times, values, rates);
  port.FixValue(context, drake::Value<Trajectory>(curve));
}
}  // namespace
WujiControl::WujiControl(const Settings& s, bool force_tracking)
    : model(s),
      settings_(s),
      force_tracking_(force_tracking),
      q_ref_(s.initial_q),
      v_ref_(VectorXd::Zero(20)),
      q_goal_(s.initial_q),
      last_torque_(VectorXd::Zero(20)) {
  AddHand(&osc_plant_, nullptr, s.hand);
  osc_plant_.Finalize();
  plant_context_ = osc_plant_.CreateDefaultContext();
  osc_ = std::make_unique<systems::controllers::OperationalSpaceControl>(
      osc_plant_, plant_context_.get(), false);
  const auto& g = s.osc;
  for (int i = 0; i < 5; ++i) {
    const auto& frame = osc_plant_.GetFrameByName(s.hand.substr(0, 1) + "_" +
                                                  kFingerNames[i] + "_tip");
    auto data = std::make_unique<TransTaskSpaceTrackingData>(
        Task(i), g.K_p_end_effector, g.K_d_end_effector, g.W_end_effector,
        osc_plant_, osc_plant_);
    data->AddPointToTrack(frame.body().name(),
                          frame.GetFixedPoseInBodyFrame().translation());
    if (g.enforce_acceleration_constraints)
      data->SetCmdAccelerationBounds(
          Vector3d::Constant(-g.end_effector_acceleration),
          Vector3d::Constant(g.end_effector_acceleration));
    data->DisableFeedforwardAccel({0, 1, 2});
    osc_->AddTrackingData(std::move(data));
    if (force_tracking_) {
      auto force = std::make_unique<ExternalForceTrackingData>(
          Force(i), g.W_ee_lambda, osc_plant_, osc_plant_, frame.body().name(),
          frame.GetFixedPoseInBodyFrame().translation());
      osc_->AddForceTrackingData(std::move(force));
    }
  }
  auto posture = std::make_unique<JointSpaceTrackingData>(
      "joint_posture", g.JointSpaceKp.asDiagonal(), g.JointSpaceKd.asDiagonal(),
      g.W_reposition.asDiagonal(), osc_plant_, osc_plant_);
  std::vector<std::string> q_names(20), v_names(20);
  for (auto j : osc_plant_.GetJointIndices(
           osc_plant_.GetModelInstanceByName("wujihand2_1-" + s.hand))) {
    const auto& joint = osc_plant_.get_joint(j);
    if (joint.num_positions()) {
      q_names[joint.position_start()] = joint.name();
      v_names[joint.velocity_start()] = joint.name() + "dot";
    }
  }
  posture->AddJointsToTrack(q_names, v_names);
  posture->DisableFeedforwardAccel(
      {0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16, 17, 18, 19});
  posture->SetCmdAccelerationBounds(
      VectorXd::Constant(20, -g.joint_acceleration),
      VectorXd::Constant(20, g.joint_acceleration));
  posture_ = posture.get();
  osc_->AddTrackingData(std::move(posture));
  osc_->SetAccelerationCostWeights(g.W_acceleration);
  osc_->SetInputCostWeights(g.W_input_regularization);
  osc_->SetInputSmoothingCostWeights(g.W_input_smoothing_regularization);
  osc_->SetOsqpSolverOptions(
      Load<solvers::SolverOptionsFromYaml>(s.controller.osc_qp_settings_file)
          .GetAsSolverOptions(drake::solvers::OsqpSolver::id()));
  osc_->Build();
  auto& qp = osc_->get_mutable_inverse_dynamics_qp();
  accel_bounds_ = qp.get_mutable_prog()
                      .AddBoundingBoxConstraint(
                          VectorXd::Constant(20, -g.joint_acceleration),
                          VectorXd::Constant(20, g.joint_acceleration), qp.dv())
                      .evaluator();
  const auto barriers =
      model.CollisionBarriers(s.initial_q, VectorXd::Zero(20));
  const int n_barriers = barriers.first.rows();
  const auto slack = qp.get_mutable_prog().NewContinuousVariables(
      n_barriers, "collision_recovery_slack");
  qp.get_mutable_prog().AddBoundingBoxConstraint(
      VectorXd::Zero(n_barriers), VectorXd::Constant(n_barriers, 1e6), slack);
  qp.AddQuadraticCost("collision_recovery_cost",
                       2*g.collision_slack_weight*MatrixXd::Identity(n_barriers, n_barriers),
                       VectorXd::Zero(n_barriers), slack);
  MatrixXd barrier_A = MatrixXd::Ones(n_barriers, 20+n_barriers);
  barrier_A.rightCols(n_barriers).setIdentity();
  drake::solvers::VectorXDecisionVariable barrier_vars(20+n_barriers);
  barrier_vars << qp.dv(), slack;
  collision_bounds_ =
      qp.get_mutable_prog()
          .AddLinearConstraint(barrier_A,
                               VectorXd::Constant(n_barriers, -1e6),
                               VectorXd::Constant(n_barriers, 1e6), barrier_vars)
          .evaluator();
  if (force_tracking_) {
    force_bounds_ =
        qp.get_mutable_prog()
            .AddBoundingBoxConstraint(VectorXd::Zero(15), VectorXd::Zero(15),
                                      qp.lambda_e())
            .evaluator();
    // These variables report measured reactions and their tracking cost.
    // Force commands act through bounded admittance, not fictitious support
    // forces in inverse dynamics. Contact remains a measured disturbance.
  }
  osc_context_ = osc_->CreateDefaultContext();
}
void WujiControl::SetMode(bool c3) {
  if (c3 == mode_c3_) return;
  mode_c3_ = c3;
  mode_changed_ = true;
  ready_ = false;
  if (!c3) {
    phase_ = Phase::kFlatten;
    have_sample_ = false;
    path_.clear();
    awaiting_clear_ = true;
  }
}
bool WujiControl::SetSample(const VectorXd& value) {
  if (value.size() != 15 || !value.allFinite()) return false;
  if (value.norm() < 1e-8) {
    awaiting_clear_ = false;
    have_sample_ = false;
    return true;
  }
  if (mode_c3_ || awaiting_clear_) return false;
  MatrixXd points(5, 3);
  for (int i = 0; i < 5; ++i)
    points.row(i) = value.segment(3 * i, 3).transpose();
  if (have_sample_ && (sample_ - points).norm() < 1e-5) return true;
  sample_ = points;
  have_sample_ = true;
  path_.clear();
  ready_ = false;
  if (phase_ != Phase::kFlatten) phase_ = Phase::kPlanApproach;
  return true;
}
bool WujiControl::SetTrajectory(const lcmt_timestamped_saved_traj& msg) {
  LcmTrajectory traj(msg.saved_traj);
  if (!traj.HasTrajectory("end_effector_position_target")) return false;
  const auto& p = traj.GetTrajectory("end_effector_position_target");
  if (p.datapoints.rows() != 15 || p.time_vector.size() < 2 ||
      p.datapoints.cols() != p.time_vector.size() ||
      !p.datapoints.allFinite() || !p.time_vector.allFinite())
    return false;
  for (int i = 1; i < p.time_vector.size(); ++i)
    if (p.time_vector[i] <= p.time_vector[i - 1]) return false;
  if (plan_times_.size() && p.time_vector[0] < plan_times_[0]) return false;
  plan_positions_ = p.datapoints;
  plan_times_ = p.time_vector;
  plan_forces_ = MatrixXd::Zero(15, plan_times_.size());
  if (traj.HasTrajectory("end_effector_force_target")) {
    const auto& f = traj.GetTrajectory("end_effector_force_target");
    if (f.datapoints.rows() == 15 &&
        f.datapoints.cols() == plan_times_.size() && f.datapoints.allFinite())
      plan_forces_ = f.datapoints;
  }
  return true;
}
void WujiControl::SetMeasuredForces(const VectorXd& force, double t) {
  if (force.size() == 15 && force.allFinite() && t >= measured_force_time_) {
    measured_forces_ = force;
    measured_force_time_ = t;
  }
}
VectorXd WujiControl::Interpolate(const MatrixXd& values, double t) const {
  if (t <= plan_times_[0]) return values.col(0);
  for (int i = 1; i < plan_times_.size(); ++i)
    if (t < plan_times_[i]) {
      const double a =
          (t - plan_times_[i - 1]) / (plan_times_[i] - plan_times_[i - 1]);
      return (1 - a) * values.col(i - 1) + a * values.col(i);
    }
  return values.col(values.cols() - 1);
}
void WujiControl::AdvanceReference(const VectorXd& target, double dt,
                                   double joint_speed, double tip_speed) {
  const auto& g = settings_.osc;
  VectorXd delta = target - q_ref_;
  const MatrixXd J = model.Jacobian(q_ref_);
  if (model.TipCubeClearance(q_ref_) < .004)
    tip_speed = std::min(tip_speed, g.contact_approach_speed);
  double scale = std::min(
      1.0, joint_speed * dt / std::max(delta.cwiseAbs().maxCoeff(), 1e-12));
  for (int i = 0; i < 5; ++i)
    scale = std::min(
        scale, tip_speed * dt /
                   std::max((J.middleRows(3 * i, 3) * delta).norm(), 1e-12));
  VectorXd desired = scale * delta / dt;
  for (int i = 0; i < 20; ++i) {
    const double stopping =
        std::sqrt(2 * g.joint_acceleration * std::abs(delta[i]));
    desired[i] = std::clamp(desired[i], -stopping, stopping);
    v_ref_[i] += std::clamp(desired[i] - v_ref_[i], -g.joint_acceleration * dt,
                            g.joint_acceleration * dt);
  }
  VectorXd next =
      (q_ref_ + dt * v_ref_).cwiseMax(model.lower).cwiseMin(model.upper);
  if (model.Safe(next, g.non_tip_clearance) &&
      model.Safe((next + q_ref_) / 2, g.non_tip_clearance))
    q_ref_ = next;
  else
    v_ref_.setZero();
}
VectorXd WujiControl::Compute(const VectorXd& q, const VectorXd& v,
                              const VectorXd& cube, double t) {
  DRAKE_THROW_UNLESS(q.size() == 20 && v.size() == 20 && cube.size() == 13 &&
                     q.allFinite() && v.allFinite() && cube.allFinite());
  if (initialized_ && t <= last_time_) return last_torque_;
  const auto& g = settings_.osc;
  const double elapsed =
      initialized_ ? t - last_time_ : 1 / g.controller_frequency;
  const double dt = std::clamp(elapsed, 1e-6, 2 / g.controller_frequency);
  model.SetCube(cube);
  if (!initialized_ || mode_changed_) {
    q_ref_ = q;
    q_goal_ = q;
    v_ref_.setZero();
    transition_time_ = t;
    last_ik_time_ = -1;
    mode_changed_ = false;
    initialized_ = true;
    force_offset_.setZero();
  }
  VectorXd commanded_force = VectorXd::Zero(15);
  if (mode_c3_) {
    phase_ = Phase::kTrack;
    const bool fresh = plan_times_.size() > 1 &&
                       t - plan_times_[0] < g.max_plan_age &&
                       t - plan_times_[plan_times_.size() - 1] < .02 &&
                       plan_times_[0] - t < g.max_plan_age;
    const bool have_force =
        force_tracking_ &&
        std::abs(t - measured_force_time_) <= 2 / g.controller_frequency;
    if (have_force && fresh) {
      const double ramp =
          std::clamp((t - transition_time_) / g.transition_duration, 0.0, 1.0);
      commanded_force = -ramp * Interpolate(plan_forces_, t);
      for (int i = 0; i < 5; ++i)
        commanded_force[3 * i + 2] += ramp * .03 * 9.81;
      const auto X = model.plant->EvalBodyPoseInWorld(
          *model.pc, model.plant->GetBodyByName("cube", model.cube_index));
      const MatrixXd actual = model.Positions(q);
      for (int i = 0; i < 5; ++i) {
        const Vector3d local = X.inverse() * actual.row(i).transpose();
        const Vector3d outward =
            local - local.cwiseMax(-kCubeSize / 2).cwiseMin(kCubeSize / 2);
        if (outward.norm() <= kTipRadius + g.force_contact_distance &&
            outward.norm() > 1e-9) {
          const Vector3d normal = X.rotation() * outward.normalized();
          const Vector3d a = normal.unitOrthogonal(), b = normal.cross(a);
          const Vector3d request = commanded_force.segment(3 * i, 3);
          const double fn = std::clamp(normal.dot(request), 0.0, g.force_limit);
          const double ft = g.mu / std::sqrt(2) * fn;
          commanded_force.segment(3 * i, 3) =
              fn * normal + std::clamp(a.dot(request), -ft, ft) * a +
              std::clamp(b.dot(request), -ft, ft) * b;
          // Slow force admittance in world XYZ; motion and penetration are
          // still certified by the same full-hand IK and reference limits.
          force_offset_.segment(3 * i, 3) +=
              dt * g.force_admittance * g.W_ee_lambda *
              (measured_forces_ - commanded_force).segment(3 * i, 3);
          const double norm = force_offset_.segment(3 * i, 3).norm();
          if (norm > g.max_force_offset)
            force_offset_.segment(3 * i, 3) *= g.max_force_offset / norm;
        } else {
          commanded_force.segment(3 * i, 3).setZero();
          force_offset_.segment(3 * i, 3).setZero();
        }
      }
    } else
      force_offset_.setZero();
    if (fresh && t - last_ik_time_ >= g.reference_update_period) {
      last_ik_time_ = t;
      const VectorXd desired = Interpolate(plan_positions_, t) + force_offset_;
      MatrixXd target(5, 3);
      for (int i = 0; i < 5; ++i)
        target.row(i) = desired.segment(3 * i, 3).transpose();
      if (!model.SolveIk(target, q_ref_, &q_goal_, g.non_tip_clearance)) {
        q_goal_ = q_ref_;
        ++rejected_plans_;
      }
    } else if (!fresh)
      q_goal_ = q_ref_;
    AdvanceReference(q_goal_, dt, g.joint_velocity,
                     std::min(std::abs(settings_.controller.sampling_c3_options
                                           .ee_velocity_limits[0]),
                              std::abs(settings_.controller.sampling_c3_options
                                           .ee_velocity_limits[1])));
  } else {
    if (phase_ == Phase::kFlatten) {
      AdvanceReference(settings_.geometry.flat_q, dt, g.reposition_joint_speed,
                       g.reposition_tip_speed);
      if ((q_ref_ - settings_.geometry.flat_q).cwiseAbs().maxCoeff() < 1e-4 &&
          (q - settings_.geometry.flat_q).cwiseAbs().maxCoeff() <
              g.flatten_tolerance &&
          v.cwiseAbs().maxCoeff() < g.settled_joint_velocity)
        phase_ = Phase::kPlanApproach;
    }
    if (phase_ == Phase::kPlanApproach && have_sample_) {
      const MatrixXd start = model.Positions(q_ref_);
      VectorXd seed = q_ref_;
      path_.clear();
      for (int k = 0; k <= 30; ++k) {
        VectorXd next;
        if (!model.SolveIk(start + (k / 30.0) * (sample_ - start), seed, &next,
                           g.non_tip_clearance + .0001)) {
          path_.clear();
          break;
        }
        path_.push_back(next);
        seed = next;
      }
      if (!path_.empty()) {
        phase_ = Phase::kApproach;
        path_index_ = 0;
      } else {
        have_sample_ = false;
        ++rejected_plans_;
      }
    }
    if (phase_ == Phase::kApproach) {
      // Settling/contact can move the cube after the path was certified.
      // Preserve each Cartesian waypoint while updating its redundant joints
      // against the measured collision geometry before commanding it.
      if (t - last_ik_time_ >= g.reference_update_period) {
        last_ik_time_ = t;
        const MatrixXd waypoint = model.Positions(path_[path_index_]);
        VectorXd updated;
        if (model.SolveIk(waypoint, q_ref_, &updated,
                          g.non_tip_clearance + .0001))
          path_[path_index_] = updated;
      }
      AdvanceReference(path_[path_index_], dt, g.reposition_joint_speed,
                       g.reposition_tip_speed);
      if ((q - path_[path_index_]).cwiseAbs().maxCoeff() <
              g.approach_joint_tolerance &&
          (q_ref_ - path_[path_index_]).cwiseAbs().maxCoeff() < 1e-3)
        path_index_ =
            std::min(path_index_ + 1, static_cast<int>(path_.size()) - 1);
      ready_ = path_index_ == static_cast<int>(path_.size()) - 1 &&
               (q_ref_ - path_.back()).cwiseAbs().maxCoeff() < 1e-4 &&
               (model.Positions(q) - sample_).rowwise().norm().maxCoeff() <
                   g.target_tolerance &&
               v.cwiseAbs().maxCoeff() < g.settled_joint_velocity;
    }
  }
  const MatrixXd xyz = model.Positions(q_ref_), J = model.Jacobian(q_ref_);
  const VectorXd tip_speed = J * v_ref_;
  systems::OutputVector<double> output(q, v, VectorXd::Zero(20));
  output.SetIMUAccelerations(Vector3d::Zero());
  output.set_timestamp(t);
  osc_context_->SetTime(t);
  osc_->get_input_port_robot_output().FixValue(osc_context_.get(), output);
  FixTrajectory(osc_->get_input_port_tracking_data("joint_posture"),
                osc_context_.get(), q_ref_, v_ref_, t);
  // Keep posture support active through the C3 handoff. All Cartesian goals
  // come from this same feasible joint reference, so the tasks agree.
  posture_->SetWeightMatrix(
      (mode_c3_ ? g.W_posture : g.W_reposition).asDiagonal());
  for (int i = 0; i < 5; ++i)
    FixTrajectory(osc_->get_input_port_tracking_data(Task(i)),
                  osc_context_.get(), xyz.row(i).transpose(),
                  tip_speed.segment(3 * i, 3), t);
  VectorXd lb = VectorXd::Constant(20, -g.joint_acceleration), ub = -lb;
  const double h = g.joint_limit_horizon;
  for (int i = 0; i < 20; ++i) {
    const double vmax = std::min(model.velocity_limits[i], g.joint_velocity);
    lb[i] = std::max({lb[i], 2 * (model.lower[i] - q[i] - h * v[i]) / (h * h),
                      (-vmax - v[i]) / h});
    ub[i] = std::min({ub[i], 2 * (model.upper[i] - q[i] - h * v[i]) / (h * h),
                      (vmax - v[i]) / h});
    if (lb[i] > ub[i])
      lb[i] = ub[i] = std::clamp(-g.JointSpaceKd[i] * v[i],
                                 -g.joint_acceleration, g.joint_acceleration);
  }
  accel_bounds_->UpdateLowerBound(lb);
  accel_bounds_->UpdateUpperBound(ub);
  const auto barriers = model.CollisionBarriers(q, v);
  MatrixXd barrier_A(barriers.first.rows(), 20+barriers.first.rows());
  barrier_A.leftCols(20) = barriers.first;
  barrier_A.rightCols(barriers.first.rows()).setIdentity();
  collision_bounds_->UpdateCoefficients(
      barrier_A, barriers.second,
      VectorXd::Constant(barriers.second.size(), 1e6));
  if (force_tracking_) {
    const VectorXd measured =
        std::abs(t - measured_force_time_) <= 2 / g.controller_frequency
            ? measured_forces_
            : VectorXd::Zero(15);
    force_bounds_->UpdateLowerBound(measured);
    force_bounds_->UpdateUpperBound(measured);
    for (int i = 0; i < 5; ++i)
      FixTrajectory(osc_->get_input_port_tracking_data(Force(i)),
                    osc_context_.get(), commanded_force.segment(3 * i, 3),
                    Vector3d::Zero(), t);
  }
  last_torque_ = osc_->get_output_port_osc_command()
                     .Eval<systems::TimestampedVector<double>>(*osc_context_)
                     .get_data();
  debug_ =
      osc_->get_output_port_osc_debug().Eval<lcmt_osc_output>(*osc_context_);
  debug_.fsm_state = mode_c3_ ? 1 : 0;
  if (!osc_->last_solution_success() || !last_torque_.allFinite()) {
    ++failures_;
    osc_plant_.SetPositions(plant_context_.get(), q);
    osc_plant_.SetVelocities(plant_context_.get(), v);
    MatrixXd M(20, 20);
    osc_plant_.CalcMassMatrix(*plant_context_, &M);
    VectorXd accel = (g.JointSpaceKp.array() * (q_ref_ - q).array() -
                      g.JointSpaceKd.array() * v.array())
                         .matrix();
    accel =
        accel.cwiseMax(-g.joint_acceleration).cwiseMin(g.joint_acceleration);
    VectorXd bias(20);
    osc_plant_.CalcBiasTerm(*plant_context_, &bias);
    last_torque_ = M * accel + bias -
                   osc_plant_.CalcGravityGeneralizedForces(*plant_context_);
  }
  last_torque_ =
      last_torque_.cwiseMax(-model.effort_limits).cwiseMin(model.effort_limits);
  last_time_ = t;
  return last_torque_;
}
}  // namespace dairlib::wuji
