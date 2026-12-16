#include <gflags/gflags.h>
#include <Eigen/Cholesky>
#include <Eigen/SVD>
#include <sstream>

#include "examples/wuji/wuji_task.h"
#include "examples/wuji/wuji_utils.h"
#include "examples/wuji/wuji_reduced_model.h"
#include "lcm/lcm_trajectory.h"
#include "solvers/solver_options_io.h"
#include "systems/controllers/osc/external_force_tracking_data.h"
#include "systems/framework/lcm_driven_loop.h"
#include "systems/robot_lcm_systems.h"

#include "drake/common/trajectories/piecewise_polynomial.h"
#include "drake/lcm/drake_lcm.h"
#include "drake/multibody/parsing/parser.h"
#include "drake/systems/framework/diagram_builder.h"
#include "drake/systems/lcm/lcm_publisher_system.h"
#include "drake/systems/lcm/lcm_subscriber_system.h"

namespace dairlib::wuji {
namespace {
std::string Task(int i) { return kFingerNames[i] + "_joints"; }
std::string ForceTask(int i) { return kFingerNames[i] + "_force"; }
VectorXd RepositionContactCompensation(const MatrixXd& mass,
                                      const VectorXd& measured,
                                      double fraction) {
  // Retain contact compliance in the loaded joints. Without the coupling
  // correction, the uncompensated load on a proximal joint can accelerate
  // a light distal joint even when contact applies no torque to that joint.
  constexpr double kMinContactTorque = 1e-6;  // N m
  constexpr double kRelativeContactTorque = .02;
  MatrixXd loaded_mass = mass;
  VectorXd residual = (1 - fraction) * measured;
  for (int finger = 0; finger < kFingers; ++finger) {
    // Ignore small contact torques relative to that finger's main load.
    const int first = 4 * finger;
    const double cutoff = std::max(kMinContactTorque,
        kRelativeContactTorque * measured.segment<4>(first).cwiseAbs().maxCoeff());
    for (int i = first; i < first + 4; ++i) {
      if (std::abs(measured[i]) <= cutoff) {
        loaded_mass.row(i).setZero();
        loaded_mass.col(i).setZero();
        loaded_mass(i, i) = 1;
        residual[i] = 0;
      }
    }
  }
  return measured - mass * loaded_mass.llt().solve(residual);
}

void FixTrajectory(const drake::systems::InputPort<double>& port,
                   Context* context, const VectorXd& q, const VectorXd& v,
                   double time) {
  MatrixXd positions(q.size(), 2), velocities(q.size(), 2);
  positions << q, q + .02 * v;
  velocities << v, v;
  const auto curve =
      drake::trajectories::PiecewisePolynomial<double>::CubicHermite(
          Eigen::Vector2d(time, time + .02), positions, velocities);
  port.FixValue(context,
                drake::Value<drake::trajectories::Trajectory<double>>(curve));
}
}  // namespace
VectorXd JointTorquesToCartesianForces(const MatrixXd& jacobian,
                                        const VectorXd& reaction_torques) {
  DRAKE_THROW_UNLESS(jacobian.rows() == 15 && jacobian.cols() == 20 &&
                     reaction_torques.size() == 20 && jacobian.allFinite() &&
                     reaction_torques.allFinite());
  VectorXd forces = VectorXd::Zero(15);
  for (int i = 0; i < kFingers; ++i) {
    const MatrixXd transpose = jacobian.block<3, 4>(3 * i, 4 * i).transpose();
    const Eigen::JacobiSVD<MatrixXd> svd(
        transpose, Eigen::ComputeThinU | Eigen::ComputeThinV);
    forces.segment<3>(3 * i) = svd.solve(reaction_torques.segment<4>(4 * i));
  }
  return forces;
}
WujiControl::WujiControl(const Settings& settings, bool force_tracking)
    : model(settings),
      settings_(settings),
      q_ref_(settings.initial_q),
      v_ref_(VectorXd::Zero(20)),
      last_torque_(VectorXd::Zero(20)),
      force_tracking_(force_tracking) {
  // The glove's cover pieces add mass to the finger links (HandModelPath).
  AddHand(&osc_plant_, nullptr, settings.hand, HandModelPath(settings.hand));
  osc_plant_.Finalize();
  plant_context_ = osc_plant_.CreateDefaultContext();
  osc_ = std::make_unique<systems::controllers::OperationalSpaceControl>(
      osc_plant_, plant_context_.get(), false);
  const auto& gains = settings.osc;
  std::vector<std::string> names(20), velocities(20);
  for (const auto& index : osc_plant_.GetJointIndices(
           osc_plant_.GetModelInstanceByName("wujihand2_1-" + settings.hand))) {
    const auto& joint = osc_plant_.get_joint(index);
    if (!joint.num_positions()) continue;
    names[joint.position_start()] = joint.name();
    velocities[joint.velocity_start()] = joint.name() + "dot";
  }
  for (int finger = 0; finger < 5; ++finger) {
    auto task = std::make_unique<systems::controllers::JointSpaceTrackingData>(
        Task(finger), gains.JointSpaceKp.segment<4>(4 * finger).asDiagonal(),
        gains.JointSpaceKd.segment<4>(4 * finger).asDiagonal(),
        gains.W_posture.segment<4>(4 * finger).asDiagonal(), osc_plant_,
        osc_plant_);
    task->AddJointsToTrack(
        {names.begin() + 4 * finger, names.begin() + 4 * finger + 4},
        {velocities.begin() + 4 * finger, velocities.begin() + 4 * finger + 4});
    task->DisableFeedforwardAccel({0, 1, 2, 3});
    task->SetCmdAccelerationBounds(
        VectorXd::Constant(4, -gains.joint_acceleration),
        VectorXd::Constant(4, gains.joint_acceleration));
    tasks_[finger] = task.get();
    osc_->AddTrackingData(std::move(task));
  }
  if (force_tracking_) {
    for (int finger = 0; finger < kFingers; ++finger) {
      const auto& tip = *model.tips[finger];
      osc_->AddForceTrackingData(
          std::make_unique<systems::controllers::ExternalForceTrackingData>(
              ForceTask(finger), gains.W_ee_lambda, osc_plant_, osc_plant_,
              tip.body().name(), tip.GetFixedPoseInBodyFrame().translation()));
    }
  }
  osc_->SetAccelerationCostWeights(gains.W_acceleration);
  osc_->SetInputCostWeights(gains.W_input_regularization);
  osc_->SetInputSmoothingCostWeights(gains.W_input_smoothing_regularization);
  osc_->SetOsqpSolverOptions(
      Load<solvers::SolverOptionsFromYaml>(
          settings.controller.osc_qp_settings_file)
          .GetAsSolverOptions(drake::solvers::OsqpSolver::id()));
  osc_->Build();
  auto& qp = osc_->get_mutable_inverse_dynamics_qp();
  accel_bounds_ =
      qp.get_mutable_prog()
          .AddBoundingBoxConstraint(
              VectorXd::Constant(20, -gains.joint_acceleration),
              VectorXd::Constant(20, gains.joint_acceleration), qp.dv())
          .evaluator();
  osc_context_ = osc_->CreateDefaultContext();
}
void WujiControl::SetMode(bool c3) {
  if (mode_c3_ == c3) return;
  mode_c3_ = c3;
  changed_ = true;
  ready_ = false;
  if (!c3) {
    flatten_ = true;
    have_sample_ = false;
  }
}
VectorXd WujiControl::GraspHoldTorque(const VectorXd& q, const VectorXd& cube) {
  VectorXd torque = VectorXd::Zero(20);
  const auto& gains = settings_.osc;
  if (!gains.hold_grasp_force || *gains.hold_grasp_force < 0) return torque;
  const double reach = gains.hold_grasp_distance.value_or(.002);
  model.SetState(q);
  model.SetCube(cube);
  const auto& plant = *model.plant;
  const auto& query = model.scene_graph->get_query_output_port()
                          .Eval<drake::geometry::QueryObject<double>>(
                              model.scene_graph->GetMyContextFromRoot(*model.context));
  const auto& object = plant.GetBodyByName("cube", model.cube_index);
  const auto object_ids = plant.GetCollisionGeometriesForBody(object);
  static const char* const kFingers[5] = {"thumb", "index_finger", "middle_finger",
                                          "ring_finger", "pinky"};
  struct Touch {
    const drake::multibody::RigidBody<double>* body;
    Vector3d p_W, n_W;  // contact point on the finger, object outward normal
  };
  std::vector<Touch> touches;
  for (const char* finger : kFingers) {
    const auto& body = plant.GetBodyByName(
        settings_.hand.substr(0, 1) + "_" + finger + "_distal", model.hand_index);
    std::optional<drake::geometry::SignedDistancePair<double>> best;
    drake::geometry::GeometryId best_id;
    for (const auto id : plant.GetCollisionGeometriesForBody(body))
      for (const auto other : object_ids) {
        const auto pair = query.ComputeSignedDistancePairClosestPoints(id, other);
        if (!best || pair.distance < best->distance) {
          best = pair;
          best_id = id;
        }
      }
    if (!best || best->distance > reach) continue;
    // A = the finger geometry, B = the object: nhat_BA_W points out of the
    // object toward the finger.
    touches.push_back({&body, query.GetPoseInWorld(best_id) * best->p_ACa, best->nhat_BA_W});
  }
  if (touches.empty()) return torque;
  // Squeeze weights w (one per touch, about 1) whose normal forces cancel,
  // sum_i w_i n_i ~ 0 (e.g. a thumb against two fingers pushes twice as
  // hard): (N^T N + l I) w = l 1, then at least 0.2.
  const int k = touches.size();
  MatrixXd normals(3, k);
  for (int i = 0; i < k; ++i) normals.col(i) = touches[i].n_W;
  const double regularization = .05;
  VectorXd weights = (normals.transpose() * normals +
                      regularization * MatrixXd::Identity(k, k))
                         .ldlt()
                         .solve(regularization * VectorXd::Ones(k));
  weights *= k / std::max(weights.sum(), 1e-9);
  weights = weights.cwiseMax(.2);
  // The weight rests on the touches under the object (outward normal more
  // than 0.5 down): each pushes along its inward normal, by normal force, enough
  // to carry an equal share vertically. Side touches only squeeze.
  int supports = 0;
  for (const auto& touch : touches) supports += touch.n_W.z() < -.5;
  const double share = supports ? object.default_mass() * 9.81 / supports : 0.;
  const int v0 = plant.get_joint(plant.GetJointIndices(model.hand_index).front()).velocity_start();
  for (int i = 0; i < k; ++i) {
    const auto& touch = touches[i];
    // The force the finger applies to the object: in along the normal.
    double push = *gains.hold_grasp_force * weights[i];
    if (touch.n_W.z() < -.5) push += share / -touch.n_W.z();
    const Vector3d force = -push * touch.n_W;
    const Vector3d p_B = touch.body->EvalPoseInWorld(*model.pc).inverse() * touch.p_W;
    MatrixXd jacobian(3, plant.num_velocities());
    plant.CalcJacobianTranslationalVelocity(
        *model.pc, drake::multibody::JacobianWrtVariable::kV, touch.body->body_frame(), p_B,
        plant.world_frame(), plant.world_frame(), &jacobian);
    torque += jacobian.middleCols(v0, 20).transpose() * force;
  }
  return torque;
}
bool WujiControl::SetSample(const VectorXd& sample) {
  if (sample.size() != 20 || !sample.allFinite()) return false;
  if (sample.isZero(1e-8)) {
    have_sample_ = false;
    return true;
  }
  if (mode_c3_) return false;
  if ((sample.array() < model.lower.array()).any() ||
      (sample.array() > model.upper.array()).any() ||
      !model.JointSelfSafe(sample))
    return false;
  if (!have_sample_ || !sample_.isApprox(sample, 1e-8)) ready_ = false;
  sample_ = sample;
  have_sample_ = true;
  return true;
}
bool WujiControl::SetTrajectory(const lcmt_timestamped_saved_traj& message) {
  const LcmTrajectory saved(message.saved_traj);
  if (!saved.HasTrajectory("joint_position_target")) return false;
  const auto& q = saved.GetTrajectory("joint_position_target");
  MatrixXd v = MatrixXd::Zero(20, q.time_vector.size()), torque, acceleration;
  for (const auto& [name, data] :
       std::vector<std::pair<std::string, MatrixXd*>>{
           {"joint_velocity_target", &v}, {"joint_torque_target", &torque},
           {"joint_acceleration_target", &acceleration}}) {
    if (!saved.HasTrajectory(name)) continue;
    const auto& block = saved.GetTrajectory(name);
    if (block.time_vector.size() != q.time_vector.size() ||
        !block.time_vector.isApprox(q.time_vector, 1e-12))
      return false;
    *data = block.datapoints;
  }
  VectorXd stiffness;
  if (saved.HasTrajectory("joint_stiffness")) {
    const auto& block = saved.GetTrajectory("joint_stiffness");
    if (block.datapoints.rows() != 20 ||
        block.datapoints.cols() != q.time_vector.size() ||
        !block.time_vector.isApprox(q.time_vector) ||
        !block.datapoints.allFinite() ||
        (block.datapoints.array() <= 0).any() ||
        (block.datapoints.array() > 100).any())
      return false;
    stiffness = block.datapoints.col(0);
    if (!block.datapoints.isApprox(
            stiffness.replicate(1, block.datapoints.cols())))
      return false;
  }
  if (!SetReference(q.time_vector, q.datapoints, torque, v,
                    message.utime * 1e-6, acceleration))
    return false;
  command_stiffness_ = stiffness;
  return true;
}
bool WujiControl::SetReference(const VectorXd& times, const MatrixXd& q,
                               const MatrixXd& torque, const MatrixXd& velocity,
                               double reference_time, const MatrixXd& accelerations) {
  if (times.size() < 2 || q.rows() != 20 || q.cols() != times.size() ||
      (torque.size() && (torque.rows() != 20 || torque.cols() != times.size())) ||
      !times.allFinite() || !q.allFinite() || !torque.allFinite() ||
      (velocity.size() &&
       (velocity.rows() != 20 || velocity.cols() != times.size() ||
        !velocity.allFinite())) ||
      (accelerations.size() &&
       (accelerations.rows() != 20 || accelerations.cols() != times.size() ||
        !accelerations.allFinite())))
    return false;
  for (int i = 1; i < times.size(); ++i)
    if (times[i] <= times[i - 1]) return false;
  const double stamp = reference_time >= 0 ? reference_time : times[0];
  // Updated solve-time estimates can move the first scheduled knot backward.
  // Order packets by their measurement/publication timestamp instead.
  if (times_.size() && stamp < reference_time_) return false;
  // Plans are hard-thresholded to the joint limits (joint-space C3 need not
  // constrain them), never rejected for leaving them.
  times_ = times;
  positions_ = q;
  for (int column = 0; column < q.cols(); ++column)
    positions_.col(column) =
        q.col(column).cwiseMax(model.lower).cwiseMin(model.upper);
  velocities_ = velocity.size() ? velocity : MatrixXd::Zero(20, times.size());
  torques_ = torque;
  have_torque_plan_ = torque.size() != 0;
  cartesian_forces_ = MatrixXd::Zero(15, times.size());
  reactions_ = MatrixXd::Zero(20, times.size());
  if ((force_tracking_ || torque_feedforward_) && have_torque_plan_) {
    for (int k = 0; k < times.size(); ++k) {
      osc_plant_.SetPositions(plant_context_.get(), positions_.col(k));
      osc_plant_.SetVelocities(plant_context_.get(), velocities_.col(k));
      const int interval = std::min<int>(k, times.size() - 2);
      const VectorXd acceleration = accelerations.size()
          ? VectorXd(accelerations.col(k))
          : VectorXd((velocities_.col(interval + 1) - velocities_.col(interval)) /
                     (times[interval + 1] - times[interval]));
      MatrixXd mass(20, 20);
      VectorXd bias(20);
      osc_plant_.CalcMassMatrix(*plant_context_, &mass);
      osc_plant_.CalcBiasTerm(*plant_context_, &bias);
      // u is actuator torque. The force variable in OSC is the world-frame
      // reaction ON the hand: J^T f = M*vdot + C - gravity - u_plan.
      const VectorXd reaction = mass * acceleration + bias -
          osc_plant_.CalcGravityGeneralizedForces(*plant_context_) - torques_.col(k);
      reactions_.col(k) = reaction;
      if (!force_tracking_) continue;
      cartesian_forces_.col(k) = JointTorquesToCartesianForces(
          model.Jacobian(positions_.col(k)), reaction);
      // Tuning diagnostic only: planned reaction torque vs the torque the
      // fingertip force reproduces (J^T F), first knot.
      if (std::getenv("OSC_DEBUG_FORCES") && k == 0) {
        const MatrixXd jacobian = model.Jacobian(positions_.col(k));
        VectorXd reproduced(20);
        for (int i = 0; i < kFingers; ++i)
          reproduced.segment<4>(4 * i) =
              jacobian.block<3, 4>(3 * i, 4 * i).transpose() *
              cartesian_forces_.col(k).segment<3>(3 * i);
        std::cout << "OSCTAU reaction " << reaction.transpose()
                  << " | reproduced " << reproduced.transpose() << std::endl;
      }
    }
  }
  reference_time_ = stamp;
  command_stiffness_.resize(0);
  return true;
}
void WujiControl::SetMeasuredTorques(const VectorXd& torque, double time) {
  if (torque.size() == 20 && torque.allFinite() &&
      time >= measured_torque_time_) {
    measured_torque_ = torque;
    measured_torque_time_ = time;
  }
}
VectorXd WujiControl::Interpolate(const MatrixXd& data, double time) const {
  if (time <= times_[0]) return data.col(0);
  for (int i = 1; i < times_.size(); ++i)
    if (time < times_[i]) {
      const double alpha = (time - times_[i - 1]) / (times_[i] - times_[i - 1]);
      return (1 - alpha) * data.col(i - 1) + alpha * data.col(i);
    }
  return data.col(data.cols() - 1);
}
void WujiControl::AdvanceReference(const VectorXd& goal, double dt,
                                   double speed) {
  const auto& gains = settings_.osc;
  const VectorXd before = q_ref_;
  const VectorXd delta = goal - before;
  // Synchronized: every joint moves along the straight joint-space line to
  // the goal (the path the LLM query checks), at the pace of the most limited
  // joint. Per-joint caps would bend the path and can drive neighboring
  // fingers into each other.
  double rate = 1 / dt;  // Fraction of the remaining move per second.
  for (int i = 0; i < 20; ++i) {
    if (std::abs(delta[i]) < 1e-12) continue;
    const double cap = std::min(
        {speed, model.velocity_limits[i],
         std::sqrt(2 * gains.joint_acceleration * std::abs(delta[i]))});
    rate = std::min(rate, cap / std::abs(delta[i]));
  }
  const VectorXd change = rate * delta - v_ref_;
  const double largest = change.cwiseAbs().maxCoeff();
  v_ref_ += largest > gains.joint_acceleration * dt
                ? VectorXd(change * (gains.joint_acceleration * dt / largest))
                : change;
  VectorXd next =
      (before + dt * v_ref_).cwiseMax(model.lower).cwiseMin(model.upper);
  for (int i = 0; i < 20; ++i)
    if ((goal[i] - next[i]) * delta[i] < 0) next[i] = goal[i];
  // Cube contact is modeled by joint-space C3 and may involve any segment.
  // Reject self collision, rather than forbidding finger-segment/cube contact.
  if (model.JointSelfSafe(next) && model.JointSelfSafe((before + next) / 2)) {
    q_ref_ = next;
  } else {
    for (int finger = 0; finger < 5; ++finger) {
      VectorXd partial = q_ref_;
      partial.segment<4>(4 * finger) = next.segment<4>(4 * finger);
      if (model.JointSelfSafe(partial) &&
          model.JointSelfSafe((before + partial) / 2))
        q_ref_ = partial;
    }
    ++rejected_plans_;
  }
  v_ref_ = (q_ref_ - before) / dt;
}
VectorXd WujiControl::Compute(const VectorXd& q, const VectorXd& v,
                              const VectorXd& cube, double time,
                              bool repositioning) {
  DRAKE_THROW_UNLESS(q.size() == 20 && v.size() == 20 && cube.size() == 13 &&
                     q.allFinite() && v.allFinite() && cube.allFinite());
  if (initialized_ && time <= last_time_) return last_torque_;
  const auto& gains = settings_.osc;
  const double dt = initialized_ ? std::clamp(time - last_time_, 1e-6,
                                              2 / gains.controller_frequency)
                                 : 1 / gains.controller_frequency;
  model.SetCube(cube);
  if (!initialized_ || changed_) {
    q_ref_ = q.cwiseMax(model.lower).cwiseMin(model.upper);
    v_ref_.setZero();
    pd_reference_ = q;
    initialized_ = true;
    changed_ = false;
  }
  const bool fresh =
      times_.size() > 1 &&
      time - std::max(reference_time_, times_[0]) < gains.max_plan_age &&
      time - times_[times_.size() - 1] < .02 &&
      times_[0] - time < gains.max_plan_age;
  force_target_.setZero();
  if (mode_c3_ && command_stiffness_.size()) {
    // The quasidynamic input is the spring's rest angle, not the predicted
    // contact-deflected joint angle. Use the same finite stiffness as C3.
    if (fresh) q_ref_ = Interpolate(positions_, time);
    last_torque_ = ImplicitJointServo(osc_plant_, plant_context_.get(), q, v,
                                      q_ref_, command_stiffness_, dt);
    last_time_ = time;
    debug_.utime = std::llround(time * 1e6);
    debug_.fsm_state = 1;
    return last_torque_;
  }
  VectorXd desired_velocity;
  // As in sampling_c3, the latest C3 plan is tracked directly as a first-order
  // hold of its joint-position knots. Past the final knot, the trajectory
  // clamps to that knot rather than being discarded as stale.
  const bool track_plan = mode_c3_ && times_.size() > 1;
  if (track_plan) {
    ready_ = false;
    q_ref_ = Interpolate(positions_, time);
    v_ref_ = Interpolate(velocities_, time);
  } else if (mode_c3_) {
    ready_ = false;
    AdvanceReference(q_ref_, dt, gains.joint_velocity);
  } else {
    if (flatten_) {
      AdvanceReference(settings_.geometry.flat_q, dt,
                       gains.reposition_joint_speed);
      if ((q_ref_ - settings_.geometry.flat_q).cwiseAbs().maxCoeff() < 1e-4 &&
          (q - settings_.geometry.flat_q).cwiseAbs().maxCoeff() <
              gains.flatten_tolerance &&
          v.cwiseAbs().maxCoeff() < gains.settled_joint_velocity)
        flatten_ = false;
    } else if (have_sample_) {
      AdvanceReference(sample_, dt, gains.reposition_joint_speed);
      ready_ = (q_ref_ - sample_).cwiseAbs().maxCoeff() < 1e-4 &&
               (q - sample_).cwiseAbs().maxCoeff() < .005 &&
               v.cwiseAbs().maxCoeff() < gains.settled_joint_velocity;
    }
  }
  if (!track_plan && gains.hold_joint_stiffness) {
    // In-hand tasks: a stiff servo of the hold/reposition reference, so the
    // posture keeps squeezing the held object (the acceleration OSC and the
    // joint PD are too soft at the distal joints to carry it).
    DRAKE_THROW_UNLESS(gains.hold_joint_stiffness->size() == 20);
    last_torque_ = ImplicitJointServo(osc_plant_, plant_context_.get(), q, v,
                                      q_ref_, *gains.hold_joint_stiffness, dt,
                                      .8, gains.hold_damping_ratio.value_or(1.)) +
                   GraspHoldTorque(q, cube);
    for (int j = 0; j < 20; ++j)
      last_torque_[j] = std::clamp(last_torque_[j], -model.effort_limits[j],
                                   model.effort_limits[j]);
    last_time_ = time;
    debug_.utime = std::llround(time * 1e6);
    debug_.fsm_state = mode_c3_ ? 1 : 0;
    return last_torque_;
  }
  if (!desired_velocity.size()) desired_velocity = v_ref_;
  const VectorXd velocity_cap =
      model.velocity_limits.cwiseMin(gains.joint_velocity);
  desired_velocity =
      desired_velocity.cwiseMax(-velocity_cap).cwiseMin(velocity_cap);
  if (pd_kp_.size()) {
    // Joint PD: no OSC QP. The plan's FOH (or the hold/reposition reference)
    // is tracked directly; a load on one link loads only the joints it
    // acts on.
    const bool feedforward = torque_feedforward_ && track_plan && have_torque_plan_;
    VectorXd base;
    if (feedforward) {
      base = Interpolate(torques_, time);
      if (feedforward_limit_ > 0)
        base = base.cwiseMax(-feedforward_limit_).cwiseMin(feedforward_limit_);
    } else {
      osc_plant_.SetPositions(plant_context_.get(), q);
      base = -osc_plant_.CalcGravityGeneralizedForces(*plant_context_);
    }
    // Slew-limited reference (restarted at the measured posture), clamped
    // position error.
    if (pd_reference_.size() != 20) pd_reference_ = q;
    VectorXd reference_velocity = desired_velocity;
    if (pd_plan_filter_ > 0 && track_plan && have_torque_plan_) {
      reference_velocity =
          desired_velocity + (q_ref_ - pd_reference_) / std::max(pd_plan_filter_, dt);
      const double cap = pd_reference_speed_ > 0 ? pd_reference_speed_ : 1e9;
      reference_velocity = reference_velocity.cwiseMax(-cap).cwiseMin(cap);
      pd_reference_ += dt * reference_velocity;
    } else if (pd_reference_speed_ > 0) {
      const double step = pd_reference_speed_ * dt;
      const VectorXd move = (q_ref_ - pd_reference_).cwiseMax(-step).cwiseMin(step);
      pd_reference_ += move;
      // While slewing, the reference moves at the slew rate, not the plan's.
      for (int i = 0; i < 20; ++i)
        if (std::abs(move[i]) >= step - 1e-12)
          reference_velocity[i] = move[i] / dt;
    } else {
      pd_reference_ = q_ref_;
    }
    VectorXd error = pd_reference_ - q;
    if (pd_max_error_ > 0)
      error = error.cwiseMax(-pd_max_error_).cwiseMin(pd_max_error_);
    VectorXd kd = pd_kd_;
    if (pd_damping_limit_ > 0) {
      osc_plant_.SetPositions(plant_context_.get(), q);
      MatrixXd mass(20, 20);
      osc_plant_.CalcMassMatrix(*plant_context_, &mass);
      for (int f = 0; f < 5; ++f) {
        const Eigen::Matrix4d K = kd.segment<4>(4 * f).asDiagonal();
        const Eigen::Matrix4d M = mass.block<4, 4>(4 * f, 4 * f);
        const double rate =
            Eigen::GeneralizedSelfAdjointEigenSolver<Eigen::Matrix4d>(
                K, M, Eigen::EigenvaluesOnly)
                .eigenvalues()
                .maxCoeff();
        if (rate > pd_damping_limit_)
          kd.segment<4>(4 * f) *= pd_damping_limit_ / rate;
      }
    }
    last_torque_ = (pd_kp_.array() * error.array() +
                    kd.array() * (reference_velocity - v).array())
                       .matrix() +
                   base;
    last_torque_ =
        last_torque_.cwiseMax(-model.effort_limits).cwiseMin(model.effort_limits);
    debug_ = lcmt_osc_output{};
    debug_.utime = std::llround(time * 1e6);
    debug_.fsm_state = mode_c3_ ? 1 : 0;
    last_time_ = time;
    return last_torque_;
  }
  systems::OutputVector<double> output(q, v, VectorXd::Zero(20));
  output.SetIMUAccelerations(Vector3d::Zero());
  output.set_timestamp(time);
  osc_context_->SetTime(time);
  osc_->get_input_port_robot_output().FixValue(osc_context_.get(), output);
  // Knots [window_start, window_start + window_size) of the plan: the segment
  // containing time and its neighbors (the first or last segment past an end).
  int window_start = 0, window_size = 0;
  if (track_plan) {
    const int n = times_.size();
    int segment = 0;  // times_[segment] <= time < times_[segment + 1]
    while (segment + 2 < n && times_[segment + 1] <= time) ++segment;
    window_start = std::max(0, segment - 1);
    window_size = std::min(n, segment + 3) - window_start;
  }
  for (int finger = 0; finger < 5; ++finger) {
    tasks_[finger]->SetWeightMatrix(
        (mode_c3_ ? gains.W_posture : gains.W_reposition)
            .segment<4>(4 * finger)
            .asDiagonal());
    if (track_plan) {
      // The plan's first-order hold, built only from the knots around the
      // current time: the same value and slope as the whole plan's (clamped
      // past either end). Building it over every knot of every finger each
      // step made a long reposition path (310 knots) cost ~10 ms per step.
      osc_->get_input_port_tracking_data(Task(finger))
          .FixValue(osc_context_.get(),
                    drake::Value<drake::trajectories::Trajectory<double>>(
                        drake::trajectories::PiecewisePolynomial<double>::
                            FirstOrderHold(times_.segment(window_start, window_size),
                                           MatrixXd(positions_.block(
                                               4 * finger, window_start, 4,
                                               window_size)))));
    } else {
      FixTrajectory(osc_->get_input_port_tracking_data(Task(finger)),
                    osc_context_.get(), q_ref_.segment<4>(4 * finger),
                    desired_velocity.segment<4>(4 * finger), time);
    }
  }
  VectorXd lower = VectorXd::Constant(20, -gains.joint_acceleration),
           upper = -lower;
  const double horizon = gains.joint_limit_horizon;
  for (int i = 0; i < 20; ++i) {
    lower[i] = std::max(
        {lower[i],
         2 * (model.lower[i] - q[i] - horizon * v[i]) / (horizon * horizon),
         (-velocity_cap[i] - v[i]) / horizon});
    upper[i] = std::min(
        {upper[i],
         2 * (model.upper[i] - q[i] - horizon * v[i]) / (horizon * horizon),
         (velocity_cap[i] - v[i]) / horizon});
    if (v[i] > velocity_cap[i])
      lower[i] = std::min(lower[i], (-velocity_cap[i] - v[i]) / horizon);
    if (v[i] < -velocity_cap[i])
      upper[i] = std::max(upper[i], (velocity_cap[i] - v[i]) / horizon);
    if (lower[i] > upper[i])
      lower[i] = upper[i] = -gains.JointSpaceKd[i] * v[i];
  }
  accel_bounds_->UpdateLowerBound(lower);
  accel_bounds_->UpdateUpperBound(upper);
  auto& qp = osc_->get_mutable_inverse_dynamics_qp();
  const VectorXd measured =
      std::abs(time - measured_torque_time_) <= 4 / gains.controller_frequency
          ? measured_torque_
          : VectorXd::Zero(20);
  const bool track_forces = force_tracking_ && track_plan && have_torque_plan_;
  // Full cancellation of sampled contact reactions integrates force against
  // an obstructed position target: each update adds the requested acceleration
  // torque to the previous contact load. Retain finite contact impedance.
  force_target_ = track_forces ? Interpolate(cartesian_forces_, time) : VectorXd::Zero(15);
  // Tuning diagnostic only: per-finger force target norms (N).
  if (std::getenv("OSC_DEBUG_FORCES") && track_forces) {
    std::cout << "OSCDBG t=" << time;
    for (int finger = 0; finger < kFingers; ++finger)
      std::cout << " " << force_target_.segment<3>(3 * finger).norm();
    std::cout << std::endl;
  }
  // Cartesian force variables already account for the contact reaction in
  // dynamics. Do not also inject the same measured reaction as a disturbance.
  const bool feedforward = torque_feedforward_ && track_plan && have_torque_plan_;
  VectorXd compensated =
      track_forces ? VectorXd::Zero(20)
      : feedforward
          ? (feedforward_limit_ > 0
                 ? VectorXd(Interpolate(reactions_, time)
                                .cwiseMax(-feedforward_limit_)
                                .cwiseMin(feedforward_limit_))
                 : Interpolate(reactions_, time))
                    : VectorXd(gains.contact_torque_compensation * measured);
  if (repositioning && !track_forces && !feedforward &&
      gains.contact_torque_compensation > 0 && !measured.isZero(1e-6)) {
    osc_plant_.SetPositions(plant_context_.get(), q);
    MatrixXd mass(20, 20);
    osc_plant_.CalcMassMatrix(*plant_context_, &mass);
    compensated = RepositionContactCompensation(
        mass, measured, gains.contact_torque_compensation);
  }
  qp.SetExternalGeneralizedForces(compensated);
  osc_->SetForceTrackingEnabled(track_forces);
  if (force_tracking_) {
    for (int finger = 0; finger < kFingers; ++finger)
      FixTrajectory(osc_->get_input_port_tracking_data(ForceTask(finger)),
                    osc_context_.get(), force_target_.segment<3>(3 * finger),
                    Vector3d::Zero(), time);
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
    MatrixXd mass(20, 20);
    osc_plant_.CalcMassMatrix(*plant_context_, &mass);
    VectorXd bias(20);
    osc_plant_.CalcBiasTerm(*plant_context_, &bias);
    const VectorXd acceleration =
        (gains.JointSpaceKp.array() * (q_ref_ - q).array() -
         gains.JointSpaceKd.array() * v.array())
            .matrix()
            .cwiseMax(-gains.joint_acceleration)
            .cwiseMin(gains.joint_acceleration);
    last_torque_ = mass * acceleration + bias -
                   osc_plant_.CalcGravityGeneralizedForces(*plant_context_) -
                   compensated;
  }
  last_torque_ =
      last_torque_.cwiseMax(-model.effort_limits).cwiseMin(model.effort_limits);
  last_time_ = time;
  return last_torque_;
}
}  // namespace dairlib::wuji

namespace dairlib::wuji {
using drake::trajectories::PiecewisePolynomial;
using drake::trajectories::Trajectory;
WujiPositionSplitter::WujiPositionSplitter(std::string name)
    : trajectory_name_(std::move(name)) {
  set_name("wuji_" + trajectory_name_ + "_splitter");
  DeclareAbstractInputPort("lcmt_timestamped_saved_traj",
                           drake::Value<lcmt_timestamped_saved_traj>{});
  for (int i = 0; i < kFingers; ++i)
    DeclareAbstractOutputPort(
        kFingerNames[i],
        []() -> std::unique_ptr<drake::AbstractValue> {
          return std::make_unique<drake::Value<Trajectory<double>>>(
              PiecewisePolynomial<double>(VectorXd::Zero(4)));
        },
        [this, i](const Context& context, drake::AbstractValue* output) {
          Output(context, output, i);
        },
        // Only the trajectory message: by default the cache also depends on
        // time and state, so every 1 kHz step rebuilt every finger's curve
        // from the whole message (a 310-knot reposition path: ~10 ms per
        // step, the OSC fell to ~90 Hz and the fingers flailed).
        {this->input_port_ticket(drake::systems::InputPortIndex(0))});
}
void WujiPositionSplitter::Output(const Context& context,
                                  drake::AbstractValue* output,
                                  int finger) const {
  auto& curve = dynamic_cast<PiecewisePolynomial<double>&>(
      output->get_mutable_value<Trajectory<double>>());
  const auto& message =
      get_input_port_trajectory().Eval<lcmt_timestamped_saved_traj>(context);
  const LcmTrajectory saved(message.saved_traj);
  if (!saved.HasTrajectory(trajectory_name_)) {
    curve = PiecewisePolynomial<double>(VectorXd::Zero(4));
    return;
  }
  const auto& block = saved.GetTrajectory(trajectory_name_);
  DRAKE_THROW_UNLESS(block.datapoints.rows() == 20 &&
                     block.time_vector.size() >= 2);
  DRAKE_THROW_UNLESS(block.datapoints.cols() == block.time_vector.size() &&
                     block.datapoints.allFinite() &&
                     block.time_vector.allFinite());
  for (int i = 1; i < block.time_vector.size(); ++i)
    DRAKE_THROW_UNLESS(block.time_vector[i] > block.time_vector[i - 1]);
  curve = PiecewisePolynomial<double>::FirstOrderHold(
      block.time_vector, MatrixXd(block.datapoints.middleRows(4 * finger, 4)));
}
}  // namespace dairlib::wuji

namespace dairlib::wuji {
namespace {
lcmt_c3_state StateMessage(const VectorXd& value, double time,
                           std::vector<std::string> names = {}) {
  lcmt_c3_state message{};
  message.utime = std::llround(time * 1e6);
  message.num_states = value.size();
  message.state.assign(value.data(), value.data() + value.size());
  if (names.empty())
    for (int i = 0; i < value.size(); ++i)
      names.push_back("x_" + std::to_string(i));
  message.state_names = std::move(names);
  return message;
}
VectorXd Read(const lcmt_c3_state& message, int size) {
  DRAKE_THROW_UNLESS(message.num_states == size &&
                     message.state.size() == static_cast<size_t>(size));
  VectorXd value = Eigen::Map<const Eigen::VectorXf>(message.state.data(), size)
                       .cast<double>();
  DRAKE_THROW_UNLESS(value.allFinite());
  return value;
}
}  // namespace

WujiOscSystem::WujiOscSystem(const Settings& settings, bool forces,
                             bool continuous, bool trajectory_playback)
    : settings_(settings),
      force_tracking_(forces),
      continuous_c3_(continuous),
      trajectory_playback_(trajectory_playback),
      control_(std::make_unique<WujiControl>(settings, forces)) {
  set_name("wuji_osc");
  DeclareVectorInputPort("hand_state",
                         systems::OutputVector<double>(20, 20, 20));
  DeclareVectorInputPort("object_state", systems::StateVector<double>(7, 6));
  DeclareAbstractInputPort("trajectory",
                           drake::Value<lcmt_timestamped_saved_traj>{});
  DeclareAbstractInputPort("mode", drake::Value<lcmt_sampling_c3_debug>{});
  DeclareAbstractInputPort("sample", drake::Value<lcmt_c3_state>{});
  DeclareAbstractInputPort("measured_forces", drake::Value<lcmt_c3_state>{});
  const drake::trajectories::PiecewisePolynomial<double> zero(
      VectorXd::Zero(4));
  for (const std::string kind : {"position", "force", "velocity"})
    for (const auto& name : kFingerNames)
      DeclareAbstractInputPort(
          name + "_" + kind,
          drake::Value<drake::trajectories::Trajectory<double>>(zero));
  DeclareAbstractInputPort("sim_edit", drake::Value<lcmt_c3_state>{});
  output_state_ = DeclareAbstractState(drake::Value<Output>{});
  DeclareForcedUnrestrictedUpdateEvent(&WujiOscSystem::Update);
  DeclareVectorOutputPort("command", systems::TimestampedVector<double>(20),
                          &WujiOscSystem::Command);
  DeclareAbstractOutputPort("debug", &WujiOscSystem::Debug);
  DeclareAbstractOutputPort("ready", &WujiOscSystem::Ready);
  DeclareAbstractOutputPort("status", &WujiOscSystem::Status);
}
drake::systems::EventStatus WujiOscSystem::Update(
    const Context& context, drake::systems::State<double>* state) const {
  const auto* hand = EvalVectorInput<systems::OutputVector>(context, 0);
  const auto& old = context.get_abstract_state<Output>(output_state_);
  const double t = hand->get_timestamp();
  if (t >= old.stamp &&
      t - old.stamp < 1 / settings_.osc.controller_frequency - 1e-9)
    return drake::systems::EventStatus::Succeeded();
  auto& out = state->get_mutable_abstract_state<Output>(output_state_);
  if (t < old.stamp) {
    control_ = std::make_unique<WujiControl>(settings_, force_tracking_);
    control_->set_torque_feedforward(torque_feedforward_, feedforward_limit_);
    out = Output{};
  }
  if (get_input_port_sim_edit().HasValue(context)) {
    const auto& edit = get_input_port_sim_edit().Eval<lcmt_c3_state>(context);
    if (edit.num_states >= 1 && !edit.state.empty() && edit.state[0] != out.edit_count) {
      out.edit_count = edit.state[0];
      out.edit_utime = edit.utime;
      control_->Restart();
    }
  }
  const auto* object = EvalVectorInput<systems::StateVector>(context, 1);
  VectorXd cube(13);
  cube << object->GetPositions(), object->GetVelocities();
  if (cube.head<4>().norm() < 1e-12) cube.head(7) = settings_.initial_cube;
  cube.head<4>().normalize();
  const auto mode =
      continuous_c3_
          ? lcmt_sampling_c3_debug{}
          : get_input_port_mode().Eval<lcmt_sampling_c3_debug>(context);
  const bool track = continuous_c3_ || controller_reposition_ || mode.is_c3_mode ||
                     (trajectory_playback_ && !mode.llm_sample_is_valid);
  const bool enter_reposition = control_->mode_c3() && !track;
  control_->SetMode(track);
  if (trajectory_playback_ && enter_reposition)
    control_->SetSample(VectorXd::Zero(20));
  const auto& sample = get_input_port_sample().Eval<lcmt_c3_state>(context);
  if (!continuous_c3_ && !controller_reposition_ && sample.num_states == 20)
    control_->SetSample(Read(sample, 20));
  const auto& force = get_input_port_forces().Eval<lcmt_c3_state>(context);
  if (force.num_states == 20)
    control_->SetMeasuredTorques(Read(force, 20), force.utime * 1e-6);
  const auto& message =
      get_input_port_trajectory().Eval<lcmt_timestamped_saved_traj>(context);
  if (message.saved_traj.num_trajectories &&
      message.utime != out.trajectory_stamp && message.utime > out.edit_utime) {
    const LcmTrajectory saved(message.saved_traj);
    if (saved.HasTrajectory("joint_stiffness")) {
      if (control_->SetTrajectory(message))
        out.trajectory_stamp = message.utime;
    } else if (saved.HasTrajectory("joint_position_target")) {
      const auto& times =
          saved.GetTrajectory("joint_position_target").time_vector;
      MatrixXd positions(20, times.size()), forces,
          velocities;
      const bool has_torque = saved.HasTrajectory("joint_torque_target");
      if (has_torque) forces.resize(20, times.size());
      const bool has_velocity = saved.HasTrajectory("joint_velocity_target");
      if (has_velocity) velocities.resize(20, times.size());
      for (int i = 0; i < kFingers; ++i) {
        const auto& position =
            get_input_port_position(i)
                .Eval<drake::trajectories::Trajectory<double>>(context);
        for (int k = 0; k < times.size(); ++k) {
          positions.block<4, 1>(4 * i, k) = position.value(times[k]);
          if (has_torque)
            forces.block<4, 1>(4 * i, k) =
                get_input_port_force(i)
                    .Eval<drake::trajectories::Trajectory<double>>(context)
                    .value(times[k]);
          if (has_velocity)
            velocities.block<4, 1>(4 * i, k) =
                get_input_port_velocity(i)
                    .Eval<drake::trajectories::Trajectory<double>>(context)
                    .value(times[k]);
        }
      }
      const bool has_acceleration = saved.HasTrajectory("joint_acceleration_target");
      const bool acceleration_matches = !has_acceleration ||
          (saved.GetTrajectory("joint_acceleration_target").time_vector.size() == times.size() &&
           saved.GetTrajectory("joint_acceleration_target").time_vector.isApprox(times, 1e-12));
      if (acceleration_matches && control_->SetReference(times, positions, forces, velocities,
                                 message.utime * 1e-6,
                                 has_acceleration
                                     ? saved.GetTrajectory("joint_acceleration_target").datapoints
                                     : MatrixXd{}))
        out.trajectory_stamp = message.utime;
    }
  }
  out.torque = control_->Compute(hand->GetPositions(), hand->GetVelocities(),
                                  cube, t,
                                  controller_reposition_ && !mode.is_c3_mode);
  out.debug = control_->debug();
  out.ready = StateMessage(VectorXd::Constant(1, control_->ready()), t,
                           {"reposition_ready"});
  Eigen::Vector2d status(control_->failures(), control_->rejected_plans());
  out.status = StateMessage(status, t, {"osc_failures", "rejected_plans"});
  out.stamp = t;
  return drake::systems::EventStatus::Succeeded();
}
void WujiOscSystem::Command(const Context& context,
                            systems::TimestampedVector<double>* output) const {
  const auto& cached = context.get_abstract_state<Output>(output_state_);
  output->get_mutable_data() = cached.torque;
  output->set_timestamp(cached.stamp);
}
void WujiOscSystem::Debug(const Context& c, lcmt_osc_output* output) const {
  *output = c.get_abstract_state<Output>(output_state_).debug;
}
void WujiOscSystem::Ready(const Context& c, lcmt_c3_state* output) const {
  *output = c.get_abstract_state<Output>(output_state_).ready;
}
void WujiOscSystem::Status(const Context& c, lcmt_c3_state* output) const {
  *output = c.get_abstract_state<Output>(output_state_).status;
}

}  // namespace dairlib::wuji

#ifndef DAIRLIB_WUJI_NO_MAIN

DEFINE_string(hand, "right", "left or right hand");
DEFINE_string(lcm_url, "udpm://239.255.76.67:7667?ttl=0", "LCM URL");
DEFINE_bool(force_tracking, false,
            "Override YAML Cartesian force tracking from the C3 joint torque plan");
DEFINE_bool(glove_covers, false,
            "The hardware's glove (urdf/<hand>_glove.urdf, as wuji_sim "
            "--glove_covers): "
            "the OSC's dynamics include its cover pieces' mass and inertia");
DEFINE_bool(controller_reposition, false,
            "Track the controller's trajectory channel in every mode: the LLM "
            "controllers (--controller_reposition) plan and publish the "
            "collision-free reposition paths; no flatten-then-move here");
DEFINE_bool(trajectory_playback, false,
            "Execute LLM PD trajectories with measured reposition readiness");
DEFINE_bool(optuna_scenario, false,
            "Hold the curled tuning posture, then track continuous C3");
DEFINE_bool(reduced_model, false, "Execute quasidynamic C3 position commands");
DEFINE_bool(yaw_mpc, false, "Hold the initial posture, then execute full-model yaw MPC");
DEFINE_bool(roll_mpc, false, "Hold the initial posture, then execute full-model roll MPC");
DEFINE_bool(yaw_grasp, false,
            "Yaw grasp settings (as --yaw_mpc) for LLM-driven C3: flatten, "
            "move to LLM samples, then track C3 (not continuous)");
DEFINE_string(grasp, "designed",
              "Starting grasp (as wuji_sim --grasp): designed or shelf");
DEFINE_bool(torque_feedforward, false,
            "With force tracking off: expect the plan's generalized contact "
            "reaction, so the OSC outputs C3's planned joint torques when the "
            "planned contact happens (any links)");
DEFINE_double(torque_feedforward_limit, 0.,
              "Per-joint bound (N m) on the torque feedforward (0: none)");
DEFINE_double(controller_frequency, 0.,
              "OSC rate (Hz; 0 = osc_params). The sim must publish states at "
              "least this fast (wuji_sim --publish_rate)");
DEFINE_double(joint_kp, -1,
              "Joint tracking Kp for every joint (1/s^2; negative = osc_params)");
DEFINE_double(joint_kd, -1,
              "Joint tracking Kd for every joint (1/s; negative = osc_params)");
DEFINE_double(joint_acceleration, -1,
              "Joint acceleration bound (rad/s^2; negative = osc_params)");
DEFINE_bool(joint_pd, false,
            "Joint PD in place of the OSC QP (joint-space C3): torque = Kp "
            "(q_plan - q) + Kd (v_plan - v) + C3's planned torque "
            "(--torque_feedforward) or gravity compensation");
DEFINE_string(pd_kp, "",
              "--joint_pd stiffness (N m/rad) per finger joint: MCP flex "
              "(thumb CMC flex), abduction, PIP (thumb MCP), DIP (thumb IP); "
              "4 values for every finger or 20. Empty: osc_params joint_pd_kp");
DEFINE_string(pd_kd, "",
              "--joint_pd damping (N m s/rad), as --pd_kp. Empty: osc_params "
              "joint_pd_kd");
DEFINE_double(pd_reference_speed, -1,
              "--joint_pd: the PD reference follows the plan/path at most this "
              "fast (rad/s; 0: no limit; negative: osc_params "
              "joint_pd_reference_speed)");
DEFINE_double(pd_plan_filter, 0.,
              "--joint_pd: while tracking a C3 plan, the reference follows its "
              "velocity and approaches its positions with this time constant "
              "(s; 0: tracks them directly). The plan's positions are the "
              "measured state at its solve, so tracking them stiffly is a "
              "delayed position loop that oscillates at the C3 rate");
DEFINE_double(pd_damping_limit, -1,
              "--joint_pd: per finger, Kd is scaled down where its fastest "
              "damped mode max eig(M_f^-1 Kd_f) exceeds this (1/s; 0: off; "
              "negative: osc_params joint_pd_damping_limit)");
DEFINE_double(pd_max_error, 0.,
              "--joint_pd: position error clamp (rad; 0: none). With Kp/Kd "
              "~100/s the light distal joints otherwise whip at ~100 rad/s per "
              "rad of error");
DEFINE_double(joint_limit_horizon, -1,
              "Horizon (s) of the joint position/velocity limit acceleration "
              "bounds (negative = osc_params). The velocity bound caps |a| at "
              "joint_velocity / horizon near rest: with the cube's weight on "
              "the shelf grasp's first links, 0.05 s leaves the light PIP/DIP "
              "too little torque, so they fold (use 0.01)");

DEFINE_string(task, "",
              "Object/scene task folder (wuji_task.h), e.g. jack/palm_up: its "
              "parameters, object, start and scene replace the other settings");

namespace dairlib::wuji {
int DoMain(int argc, char** argv) {
  gflags::ParseCommandLineFlags(&argc, &argv, true);
  SetGloveCovers(FLAGS_glove_covers);
  Settings settings =
      FLAGS_reduced_model ? ReducedSettings(FLAGS_hand)
      : FLAGS_roll_mpc ? RollGraspSettings(FLAGS_hand)
      : FLAGS_yaw_mpc || FLAGS_yaw_grasp ? YawGraspSettings(FLAGS_hand)
      : FLAGS_optuna_scenario
          ? OptunaSettings(
                FLAGS_hand,
                Load<OptunaScenario>("examples/wuji/optuna_scenario.yaml"))
          : Settings(FLAGS_hand);
  UseGrasp(FLAGS_grasp, &settings);
  if (!FLAGS_task.empty()) UseTask(FLAGS_task, &settings);
  if (FLAGS_controller_frequency > 0)
    settings.osc.controller_frequency = FLAGS_controller_frequency;
  if (FLAGS_joint_kp >= 0) settings.osc.JointSpaceKp.setConstant(FLAGS_joint_kp);
  if (FLAGS_joint_kd >= 0) settings.osc.JointSpaceKd.setConstant(FLAGS_joint_kd);
  if (FLAGS_joint_acceleration >= 0)
    settings.osc.joint_acceleration = FLAGS_joint_acceleration;
  if (FLAGS_joint_limit_horizon > 0)
    settings.osc.joint_limit_horizon = FLAGS_joint_limit_horizon;
  DRAKE_THROW_UNLESS(!(FLAGS_trajectory_playback &&
                       (FLAGS_optuna_scenario || FLAGS_reduced_model)));
  const bool forces =
      gflags::GetCommandLineFlagInfoOrDie("force_tracking").is_default
          ? settings.osc.force_tracking
          : FLAGS_force_tracking;
  Plant hand_plant(0), object_plant(0);
  AddHand(&hand_plant, nullptr, settings.hand, HandModelPath(settings.hand));
  hand_plant.Finalize();
  drake::multibody::Parser(&object_plant)
      .AddModels(settings.sim.object_models.at(0));
  object_plant.Finalize();
  drake::lcm::DrakeLcm lcm(FLAGS_lcm_url);
  drake::systems::DiagramBuilder<double> builder;
  using drake::systems::lcm::LcmPublisherSystem;
  using drake::systems::lcm::LcmSubscriberSystem;
  const drake::systems::TriggerTypeSet forced{
      drake::systems::TriggerType::kForced};
  auto* hand_receiver =
      builder.AddSystem<systems::RobotOutputReceiver>(hand_plant);
  auto* cube_sub =
      builder.AddSystem(LcmSubscriberSystem::Make<lcmt_object_state>(
          settings.channels.object_state_channels.at(0), &lcm));
  auto* cube_receiver =
      builder.AddSystem<systems::ObjectStateReceiver>(object_plant);
  auto* trajectory_sub =
      builder.AddSystem(LcmSubscriberSystem::Make<lcmt_timestamped_saved_traj>(
          settings.channels.tracking_trajectory_actor_channel, &lcm));
  auto* mode_sub =
      builder.AddSystem(LcmSubscriberSystem::Make<lcmt_sampling_c3_debug>(
          settings.channels.sampling_c3_debug_channel, &lcm));
  const auto subscribe_state = [&](const std::string& channel) {
    return builder.AddSystem(
        LcmSubscriberSystem::Make<lcmt_c3_state>(channel, &lcm));
  };
  auto* sample_sub = subscribe_state(settings.channels.LLM_sample);
  auto* force_sub =
      subscribe_state(settings.channels.joint_contact_torques_channel);
  auto* positions =
      builder.AddSystem<WujiPositionSplitter>("joint_position_target");
  auto* force_targets =
      builder.AddSystem<WujiPositionSplitter>("joint_torque_target");
  auto* velocities =
      builder.AddSystem<WujiPositionSplitter>("joint_velocity_target");
  auto* osc = builder.AddSystem<WujiOscSystem>(
      settings, forces,
      FLAGS_optuna_scenario || FLAGS_reduced_model || FLAGS_yaw_mpc ||
          FLAGS_roll_mpc,
      FLAGS_trajectory_playback);
  DRAKE_THROW_UNLESS(!(forces && FLAGS_torque_feedforward));
  osc->set_controller_reposition(FLAGS_controller_reposition);
  osc->set_torque_feedforward(FLAGS_torque_feedforward,
                              FLAGS_torque_feedforward_limit);
  if (FLAGS_joint_pd) {
    const auto gains = [](const std::string& text) {
      std::vector<double> values;
      std::stringstream stream(text);
      for (std::string item; std::getline(stream, item, ',');)
        values.push_back(std::stod(item));
      DRAKE_THROW_UNLESS(values.size() == 4 || values.size() == 20);
      VectorXd out(20);
      for (int i = 0; i < 20; ++i)
        out[i] = values[values.size() == 4 ? i % 4 : i];
      return out;
    };
    DRAKE_THROW_UNLESS(!forces);
    const auto& osc_params = settings.osc;
    DRAKE_THROW_UNLESS(osc_params.joint_pd_kp.size() == 20 &&
                       osc_params.joint_pd_kd.size() == 20);
    osc->set_joint_pd(
        FLAGS_pd_kp.empty() ? osc_params.joint_pd_kp : gains(FLAGS_pd_kp),
        FLAGS_pd_kd.empty() ? osc_params.joint_pd_kd : gains(FLAGS_pd_kd),
        FLAGS_pd_reference_speed < 0 ? osc_params.joint_pd_reference_speed
                                     : FLAGS_pd_reference_speed,
        FLAGS_pd_max_error, FLAGS_pd_plan_filter,
        FLAGS_pd_damping_limit < 0 ? osc_params.joint_pd_damping_limit
                                   : FLAGS_pd_damping_limit);
  }
  auto* command_sender =
      builder.AddSystem<systems::RobotCommandSender>(hand_plant);
  auto* command_pub =
      builder.AddSystem(LcmPublisherSystem::Make<lcmt_robot_input>(
          settings.channels.wuji_input_channel, &lcm, forced));
  builder.Connect(hand_receiver->get_output_port(),
                  osc->get_input_port_hand_state());
  builder.Connect(cube_sub->get_output_port(), cube_receiver->get_input_port());
  builder.Connect(cube_receiver->get_output_port(),
                  osc->get_input_port_object_state());
  builder.Connect(trajectory_sub->get_output_port(),
                  positions->get_input_port_trajectory());
  builder.Connect(trajectory_sub->get_output_port(),
                  force_targets->get_input_port_trajectory());
  builder.Connect(trajectory_sub->get_output_port(),
                  velocities->get_input_port_trajectory());
  builder.Connect(trajectory_sub->get_output_port(),
                  osc->get_input_port_trajectory());
  builder.Connect(mode_sub->get_output_port(), osc->get_input_port_mode());
  builder.Connect(sample_sub->get_output_port(), osc->get_input_port_sample());
  builder.Connect(force_sub->get_output_port(), osc->get_input_port_forces());
  builder.Connect(subscribe_state(kSimEditChannel)->get_output_port(),
                  osc->get_input_port_sim_edit());
  for (int i = 0; i < kFingers; ++i) {
    builder.Connect(velocities->get_output_port_finger(i),
                    osc->get_input_port_velocity(i));
    builder.Connect(positions->get_output_port_finger(i),
                    osc->get_input_port_position(i));
    builder.Connect(force_targets->get_output_port_finger(i),
                    osc->get_input_port_force(i));
  }
  builder.Connect(osc->get_output_port_command(),
                  command_sender->get_input_port());
  builder.Connect(command_sender->get_output_port(),
                  command_pub->get_input_port());
  for (const auto& [channel, port] : std::vector<
           std::pair<std::string, const drake::systems::OutputPort<double>*>>{
           {settings.channels.reposition_ready_channel,
            &osc->get_output_port_ready()},
           {settings.channels.osc_status_channel,
            &osc->get_output_port_status()}}) {
    auto* pub = builder.AddSystem(
        LcmPublisherSystem::Make<lcmt_c3_state>(channel, &lcm, forced));
    builder.Connect(*port, pub->get_input_port());
  }
  if (settings.osc.publish_debug_info) {
    auto* debug_pub =
        builder.AddSystem(LcmPublisherSystem::Make<lcmt_osc_output>(
            settings.channels.osc_debug_channel, &lcm, forced));
    builder.Connect(osc->get_output_port_debug(), debug_pub->get_input_port());
  }
  std::shared_ptr<drake::systems::Diagram<double>> diagram = builder.Build();
  systems::LcmDrivenLoop<lcmt_robot_output> loop(
      &lcm, diagram, hand_receiver, settings.channels.wuji_state_channel, true);
  auto& cube_context = diagram->GetMutableSubsystemContext(
      *cube_sub, &loop.get_diagram_mutable_context());
  cube_receiver->InitializeSubscriberPositions(object_plant, cube_context);
  auto& initial = cube_context.get_mutable_abstract_state<lcmt_object_state>(0);
  initial.position.assign(settings.initial_cube.data(),
                          settings.initial_cube.data() + 7);
  std::cout << "Wuji OSC diagram: five four-joint tasks; debug on "
            << settings.channels.osc_debug_channel
            << "; force tracking " << (forces ? "ON" : "OFF") << std::endl;
  loop.Simulate();
  return 0;
}
}  // namespace dairlib::wuji

int main(int argc, char** argv) { return dairlib::wuji::DoMain(argc, argv); }
#endif
