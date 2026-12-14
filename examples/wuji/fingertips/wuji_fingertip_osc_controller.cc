// OSC for the fingertip-only C3 model: inverse kinematics/dynamics that
// places the five fingertip sphere centers on C3's planned XYZ trajectory and
// tracks C3's XYZ fingertip force plan. Weak joint-posture tasks resolve each
// finger's redundant degree of freedom toward the initial grasp.
#include <gflags/gflags.h>

#include "examples/wuji/fingertips/wuji_fingertip_model.h"
#include "examples/wuji/wuji_reduced_model.h"
#include "examples/wuji/wuji_utils.h"
#include "lcm/lcm_trajectory.h"
#include "solvers/solver_options_io.h"
#include "systems/controllers/osc/external_force_tracking_data.h"
#include "systems/controllers/osc/joint_space_tracking_data.h"
#include "systems/controllers/osc/operational_space_control.h"
#include "systems/controllers/osc/trans_space_tracking_data.h"
#include "systems/framework/output_vector.h"
#include "systems/robot_lcm_systems.h"

#include "drake/common/trajectories/piecewise_polynomial.h"
#include "drake/lcm/drake_lcm.h"

DEFINE_bool(glove_covers, false,
            "The hardware's glove (urdf/<hand>_glove.urdf, as wuji_sim "
            "--glove_covers): the OSC's dynamics include its cover pieces' "
            "mass and inertia");
DEFINE_string(hand, "right", "left or right hand");
DEFINE_string(lcm_url, "udpm://239.255.76.67:7667?ttl=0", "LCM URL");
DEFINE_bool(yaw_mpc, false, "Yaw task (yaw grasp)");
DEFINE_bool(roll_mpc, false, "Roll task (roll grasp)");
DEFINE_bool(force_tracking, false, "Track C3's XYZ fingertip force plan");
DEFINE_bool(external_force_task, true,
            "With force tracking: track C3's tip forces as OSC external-force "
            "variables; false: add them as joint torques J^T u after the OSC "
            "(as the fingertip toy's force feedforward)");
DEFINE_double(posture_weight, .01,
              "Joint posture task weight, relative to W_posture");
DEFINE_double(joint_acceleration, 5000.,
              "Joint acceleration bound (rad/s^2); the last-joint curl task "
              "needs headroom to hold the light last links against contact");
DEFINE_double(tip_kp, -1, "Tip tracking Kp (1/s^2); negative = osc_params");
DEFINE_double(tip_kd, -1, "Tip tracking Kd (1/s); negative = osc_params");
DEFINE_double(tip_w, -1, "Tip tracking weight; negative = osc_params");
DEFINE_double(force_w, -1, "Tip force tracking weight; negative = osc_params");
DEFINE_double(curl_weight, -1,
              "Override osc_params w_elbow: weight of the task holding each "
              "finger's last joint near its designed-grasp angle (curled toward "
              "the palm), as the Franka OSC's elbow task (negative = osc_params)");
DEFINE_double(tip_acceleration, -1,
              "Bound on each tip task's commanded acceleration per axis "
              "(m/s^2; negative = osc_params end_effector_acceleration), as "
              "the Franka OSC: a blocked tip cannot drive the other joints wild");
DEFINE_double(force_offset_stiffness, 0.,
              "With force tracking: shift each tip target into the object by "
              "its planned force / this stiffness (N/m), so the simulated "
              "contact (which needs penetration) can carry the force (0: off)");
DEFINE_double(force_offset_filter, 0.,
              "Time constant (s) of a first-order filter on the force offset, "
              "so it ramps between C3 plans instead of stepping (0: the "
              "offset follows each plan's force knots)");
DEFINE_double(curl_floor, 0.,
              "Lower stop (rad) for every finger's last two joints, in place of "
              "the URDF limit: they never bend back past it (a tip target that "
              "needs it is not reached)");
DEFINE_double(curl_floor_margin, .15,
              "Within this (rad) of --curl_floor, each finger's last two joints "
              "get a one-sided torque spring back up, added to the OSC's torques "
              "(contact can push the light links back harder than any "
              "acceleration the OSC commands them; 0: off)");
DEFINE_double(curl_floor_stiffness, .1, "That spring's stiffness (N m/rad)");
DEFINE_double(curl_floor_damping, .001,
              "Its damping (N m s/rad; at 1 kHz on the ~2e-6 kg m^2 last links, "
              ".002 overshoots)");
DEFINE_double(curl_kp, -1, "Override osc_params elbow_kp (1/s^2; negative = osc_params)");
DEFINE_double(curl_kd, -1, "Override osc_params elbow_kd (1/s; negative = osc_params)");
DEFINE_double(finger_margin, 0.,
              "Keep different fingers' links (the thumb against every other "
              "finger link) at least this far apart (m; 0: off)");
DEFINE_double(finger_activation, .015,
              "Finger link pairs closer than this (m) are constrained");
DEFINE_double(finger_horizon, .05,
              "Look-ahead (s) of the finger separation constraint");
DEFINE_double(controller_frequency, 1000.,
              "OSC rate (Hz); the sim must publish states at least this fast");

namespace dairlib::wuji {
namespace {
using drake::trajectories::PiecewisePolynomial;
using drake::trajectories::Trajectory;
std::string Tip(int f) { return "tip_" + kFingerNames[f]; }
std::string Force(int f) { return Tip(f) + "_force"; }
std::string Posture(int f) { return "posture_" + kFingerNames[f]; }
std::string Curl(int f) { return "curl_" + kFingerNames[f]; }
void FixConstant(const drake::systems::InputPort<double>& port,
                 Context* context, const VectorXd& value) {
  port.FixValue(context,
                drake::Value<Trajectory<double>>(PiecewisePolynomial<double>(value)));
}
VectorXd Interpolate(const VectorXd& times, const MatrixXd& data, double t) {
  if (t <= times[0]) return data.col(0);
  for (int k = 1; k < times.size(); ++k)
    if (t < times[k]) {
      const double a = (t - times[k - 1]) / (times[k] - times[k - 1]);
      return (1 - a) * data.col(k - 1) + a * data.col(k);
    }
  return data.col(data.cols() - 1);
}
}  // namespace

int DoMain(int argc, char** argv) {
  gflags::ParseCommandLineFlags(&argc, &argv, true);
  SetGloveCovers(FLAGS_glove_covers);
  DRAKE_THROW_UNLESS(FLAGS_yaw_mpc != FLAGS_roll_mpc);
  const auto settings = FLAGS_roll_mpc ? RollGraspSettings(FLAGS_hand)
                                       : YawGraspSettings(FLAGS_hand);
  const auto& gains = settings.osc;
  const auto spheres = FingertipSpheres(settings);
  FingertipKinematics kinematics(settings, spheres);
  Plant& plant = kinematics.plant;
  auto plant_context = plant.CreateDefaultContext();

  systems::controllers::OperationalSpaceControl osc(plant, plant_context.get(),
                                                    false);
  std::vector<std::string> names(20), rates(20);
  for (const auto& index : plant.GetJointIndices(
           plant.GetModelInstanceByName("wujihand2_1-" + settings.hand))) {
    const auto& joint = plant.get_joint(index);
    if (!joint.num_positions()) continue;
    names[joint.position_start()] = joint.name();
    rates[joint.velocity_start()] = joint.name() + "dot";
  }
  const double curl_weight = FLAGS_curl_weight >= 0 ? FLAGS_curl_weight : gains.w_elbow;
  for (int f = 0; f < kFingers; ++f) {
    const MatrixXd I = Eigen::Matrix3d::Identity();
    auto tip = std::make_unique<systems::controllers::TransTaskSpaceTrackingData>(
        Tip(f), FLAGS_tip_kp >= 0 ? MatrixXd(FLAGS_tip_kp * I) : gains.K_p_end_effector,
        FLAGS_tip_kd >= 0 ? MatrixXd(FLAGS_tip_kd * I) : gains.K_d_end_effector,
        FLAGS_tip_w >= 0 ? MatrixXd(FLAGS_tip_w * I) : gains.W_end_effector, plant,
        plant);
    tip->AddPointToTrack(spheres[f].body, spheres[f].center);
    const double tip_acceleration = FLAGS_tip_acceleration >= 0
                                        ? FLAGS_tip_acceleration
                                        : gains.end_effector_acceleration;
    tip->SetCmdAccelerationBounds(Vector3d::Constant(-tip_acceleration),
                                  Vector3d::Constant(tip_acceleration));
    osc.AddTrackingData(std::move(tip));
    auto posture =
        std::make_unique<systems::controllers::JointSpaceTrackingData>(
            Posture(f), gains.JointSpaceKp.segment<4>(4 * f).asDiagonal(),
            gains.JointSpaceKd.segment<4>(4 * f).asDiagonal(),
            FLAGS_posture_weight *
                MatrixXd(gains.W_posture.segment<4>(4 * f).asDiagonal()),
            plant, plant);
    posture->AddJointsToTrack({names.begin() + 4 * f, names.begin() + 4 * f + 4},
                              {rates.begin() + 4 * f, rates.begin() + 4 * f + 4});
    osc.AddTrackingData(std::move(posture));
    if (curl_weight > 0) {
      // Four joints place a 3D tip; the remaining freedom is mostly the last
      // link's curl: hold it stiffly (target set each tick below).
      const int last = 4 * f + 3;
      auto curl = std::make_unique<systems::controllers::JointSpaceTrackingData>(
          Curl(f),
          MatrixXd::Constant(1, 1, FLAGS_curl_kp >= 0 ? FLAGS_curl_kp : gains.elbow_kp),
          MatrixXd::Constant(1, 1, FLAGS_curl_kd >= 0 ? FLAGS_curl_kd : gains.elbow_kd),
          MatrixXd::Constant(1, 1, curl_weight), plant, plant);
      curl->AddJointToTrack(names[last], rates[last]);
      osc.AddTrackingData(std::move(curl));
    }
    if (FLAGS_force_tracking && FLAGS_external_force_task)
      osc.AddForceTrackingData(
          std::make_unique<systems::controllers::ExternalForceTrackingData>(
              Force(f),
              FLAGS_force_w >= 0 ? MatrixXd(FLAGS_force_w * Eigen::Matrix3d::Identity())
                                 : gains.W_ee_lambda,
              plant, plant, spheres[f].body,
              spheres[f].center));
  }
  osc.SetAccelerationCostWeights(gains.W_acceleration);
  osc.SetInputCostWeights(gains.W_input_regularization);
  osc.SetInputSmoothingCostWeights(gains.W_input_smoothing_regularization);
  osc.SetOsqpSolverOptions(
      Load<solvers::SolverOptionsFromYaml>(settings.controller.osc_qp_settings_file)
          .GetAsSolverOptions(drake::solvers::OsqpSolver::id()));
  osc.Build();
  auto& qp = osc.get_mutable_inverse_dynamics_qp();
  auto bounds = qp.get_mutable_prog()
                    .AddBoundingBoxConstraint(VectorXd::Constant(20, -1e3),
                                              VectorXd::Constant(20, 1e3), qp.dv())
                    .evaluator();
  // Finger/finger separation: a . vdot >= b rows, filled each tick.
  constexpr int kSeparationRows = 8;
  std::unique_ptr<FingerSeparation> separation;
  std::shared_ptr<drake::solvers::LinearConstraint> separation_rows;
  if (FLAGS_finger_margin > 0) {
    separation = std::make_unique<FingerSeparation>(settings, FLAGS_finger_margin);
    separation_rows = qp.get_mutable_prog()
                          .AddLinearConstraint(MatrixXd::Zero(kSeparationRows, 20),
                                               VectorXd::Constant(kSeparationRows, -1e9),
                                               VectorXd::Constant(kSeparationRows, 1e9),
                                               qp.dv())
                          .evaluator();
  }
  auto osc_context = osc.CreateDefaultContext();
  VectorXd effort(20);
  {
    HandModel model(settings, false);
    effort = model.effort_limits;
  }

  systems::RobotOutputReceiver receiver(plant);
  systems::RobotCommandSender sender(plant);
  auto rc = receiver.CreateDefaultContext(), sc = sender.CreateDefaultContext();
  drake::lcm::DrakeLcm bus(FLAGS_lcm_url);
  drake::lcm::Subscriber<lcmt_robot_output> hand(
      &bus, settings.channels.wuji_state_channel);
  drake::lcm::Subscriber<lcmt_timestamped_saved_traj> plan(
      &bus, settings.channels.tracking_trajectory_actor_channel);
  VectorXd times, hold, hold_q, joint_times;
  MatrixXd joints;
  MatrixXd positions, forces;
  double stamp = -1, last = -1, offset_time = -1;
  VectorXd offset = VectorXd::Zero(15);  // Filtered planned tip force (N).
  int64_t plan_count = 0, ticks = 0, status_ticks = 0;
  int failures = 0;  // Since the last status line.
  Eigen::VectorXi saturated = Eigen::VectorXi::Zero(20);
  VectorXd lowest = VectorXd::Constant(kFingers, 1e9);
  std::cout << "Wuji fingertip OSC: force tracking "
            << (FLAGS_force_tracking ? "ON" : "OFF") << std::endl;
  while (true) {
    // Drain pending messages (the sim publishes ~5000/s at 1 kHz), so each
    // OSC solve uses the newest state.
    if (bus.HandleSubscriptions(5) > 0)
      for (int k = 0; k < 100 && bus.HandleSubscriptions(0) > 0; ++k) {}
    if (plan.count() != plan_count) {
      plan_count = plan.count();
      const auto& message = plan.message();
      if (message.utime * 1e-6 >= stamp && message.saved_traj.num_trajectories) {
        const LcmTrajectory saved(message.saved_traj);
        if (saved.HasTrajectory("end_effector_position_target") &&
            saved.HasTrajectory("end_effector_force_target")) {
          const auto& p = saved.GetTrajectory("end_effector_position_target");
          const auto& u = saved.GetTrajectory("end_effector_force_target");
          if (p.datapoints.rows() == 15 && u.datapoints.rows() == 15 &&
              p.time_vector.size() >= 2 &&
              u.time_vector.isApprox(p.time_vector) &&
              p.datapoints.allFinite() && u.datapoints.allFinite()) {
            times = p.time_vector;
            positions = p.datapoints;
            forces = u.datapoints;
            stamp = message.utime * 1e-6;
            // A reposition may carry the hand posture along its path: the
            // posture task follows it, then holds its final posture.
            if (saved.HasTrajectory("joint_position_target")) {
              const auto& j = saved.GetTrajectory("joint_position_target");
              if (j.datapoints.rows() == 20 && j.datapoints.allFinite() &&
                  j.time_vector.isApprox(p.time_vector)) {
                joint_times = j.time_vector;
                joints = j.datapoints;
                hold_q = joints.col(joints.cols() - 1);
                // No pressing during a reposition: the filtered offset of the
                // last C3 plan's force would keep each tip target inside the
                // object for a few filter time constants and curl the fingers
                // in (6-13 mm at 0.1-0.2 N and --force_offset_stiffness=15).
                offset.setZero();
              }
            }
          }
        }
      }
    }
    if (!hand.count()) continue;
    const double t = hand.message().utime * 1e-6;
    if (t <= last || (last >= 0 && t - last < 1 / FLAGS_controller_frequency - 1e-9))
      continue;
    last = t;
    receiver.get_input_port().FixValue(rc.get(), hand.message());
    const auto& measured =
        receiver.get_output_port().Eval<systems::OutputVector<double>>(*rc);
    const VectorXd q = measured.GetPositions(), v = measured.GetVelocities();
    if (!hold.size()) {
      hold = kinematics.Positions(q);
      hold_q = q;
    }
    const bool have_plan = times.size() > 1;
    osc_context->SetTime(t);
    systems::OutputVector<double> state(q, v, VectorXd::Zero(20));
    state.SetIMUAccelerations(Vector3d::Zero());
    state.set_timestamp(t);
    osc.get_input_port_robot_output().FixValue(osc_context.get(), state);
    const VectorXd force_target =
        have_plan ? VectorXd(-Interpolate(times, forces, t)) : VectorXd::Zero(15);
    if (FLAGS_force_offset_filter > 0) {
      const double step = offset_time < 0 ? 1. : (t - offset_time) / FLAGS_force_offset_filter;
      offset += std::min(step, 1.) * (-force_target - offset);
      offset_time = t;
    }
    for (int f = 0; f < kFingers; ++f) {
      if (have_plan) {
        // The planned tip force acts on the object: aim that far inside it.
        MatrixXd tip = positions.middleRows(3 * f, 3);
        if (FLAGS_force_tracking && FLAGS_force_offset_stiffness > 0) {
          if (FLAGS_force_offset_filter > 0)
            tip.colwise() += offset.segment<3>(3 * f) / FLAGS_force_offset_stiffness;
          else
            tip += forces.middleRows(3 * f, 3) / FLAGS_force_offset_stiffness;
        }
        osc.get_input_port_tracking_data(Tip(f)).FixValue(
            osc_context.get(),
            drake::Value<Trajectory<double>>(
                PiecewisePolynomial<double>::FirstOrderHold(times, tip)));
      }
      else
        FixConstant(osc.get_input_port_tracking_data(Tip(f)), osc_context.get(),
                    hold.segment<3>(3 * f));
      const VectorXd posture =
          joint_times.size() > 1 && t < joint_times[joint_times.size() - 1]
              ? Interpolate(joint_times, joints, t)
              : hold_q;
      FixConstant(osc.get_input_port_tracking_data(Posture(f)), osc_context.get(),
                  posture.segment<4>(4 * f));
      // The curl target is the posture reference's last joint (the joint path
      // while repositioning, else the last placement's posture), never bent
      // back: a fixed angle would fight the path and bend the joint before it.
      if (curl_weight > 0)
        FixConstant(osc.get_input_port_tracking_data(Curl(f)), osc_context.get(),
                    VectorXd::Constant(1, std::max(posture[4 * f + 3], 0.)));
      // The OSC's external force is the reaction ON the hand; C3's u is the
      // force the fingertip applies to the cube (gravity-free, light tips).
      if (FLAGS_force_tracking && FLAGS_external_force_task)
        FixConstant(osc.get_input_port_tracking_data(Force(f)), osc_context.get(),
                    force_target.segment<3>(3 * f));
    }
    osc.SetForceTrackingEnabled(FLAGS_force_tracking && FLAGS_external_force_task &&
                                have_plan);
    // Joint-stop and acceleration bounds, as in the joint-space Wuji OSC.
    const double h = gains.joint_limit_horizon;
    VectorXd lb = VectorXd::Constant(20, -FLAGS_joint_acceleration), ub = -lb;
    for (int j = 0; j < 20; ++j) {
      const double lower = j % 4 >= 2 ? std::max(kinematics.lower[j], FLAGS_curl_floor)
                                      : kinematics.lower[j];
      lb[j] = std::max(lb[j], 2 * (lower - q[j] - h * v[j]) / (h * h));

      ub[j] = std::min(ub[j], 2 * (kinematics.upper[j] - q[j] - h * v[j]) / (h * h));
      if (lb[j] > ub[j]) lb[j] = ub[j] = -gains.JointSpaceKd[j] * v[j];
    }
    bounds->UpdateLowerBound(lb);
    bounds->UpdateUpperBound(ub);
    if (separation) {
      MatrixXd rows = MatrixXd::Zero(kSeparationRows, 20);
      VectorXd lower = VectorXd::Constant(kSeparationRows, -1e9);
      const int n = separation->Constraints(q, v, FLAGS_finger_activation,
                                            FLAGS_finger_horizon,
                                            kSeparationRows, &rows, &lower);
      // Stay feasible within the acceleration bounds: ask for at most 90% of
      // the separating acceleration they allow.
      for (int k = 0; k < n; ++k) {
        const double most =
            (rows.row(k).transpose().array() * lb.array())
                .max(rows.row(k).transpose().array() * ub.array())
                .sum();
        lower[k] = std::min(lower[k], .9 * most);
      }
      separation_rows->UpdateCoefficients(
          rows, lower, VectorXd::Constant(kSeparationRows, 1e9));
    }
    VectorXd torque = osc.get_output_port_osc_command()
                          .Eval<systems::TimestampedVector<double>>(*osc_context)
                          .get_data();
    if (!osc.last_solution_success() || !torque.allFinite()) {
      ++failures;
      plant.SetPositions(plant_context.get(), q);
      plant.SetVelocities(plant_context.get(), v);
      MatrixXd mass(20, 20);
      VectorXd bias(20);
      plant.CalcMassMatrix(*plant_context, &mass);
      plant.CalcBiasTerm(*plant_context, &bias);
      const VectorXd accel = (gains.JointSpaceKp.array() * (hold_q - q).array() -
                              gains.JointSpaceKd.array() * v.array())
                                 .matrix();
      torque = mass * accel + bias -
               plant.CalcGravityGeneralizedForces(*plant_context);
    }
    // The last two joints' floor spring.
    for (int j = 0; j < 20 && FLAGS_curl_floor_margin > 0; ++j)
      if (j % 4 >= 2 && q[j] < FLAGS_curl_floor + FLAGS_curl_floor_margin)
        torque[j] += std::max(0., FLAGS_curl_floor_stiffness *
                                      (FLAGS_curl_floor + FLAGS_curl_floor_margin - q[j]) -
                                  FLAGS_curl_floor_damping * v[j]);
    // C3's tip forces as feedforward torques (force_target is their reaction).
    if (FLAGS_force_tracking && !FLAGS_external_force_task && have_plan)
      torque -= kinematics.Jacobian(q).transpose() * force_target;
    for (int j = 0; j < 20; ++j) saturated[j] += std::abs(torque[j]) >= effort[j];
    for (int f = 0; f < kFingers; ++f) lowest[f] = std::min(lowest[f], q[4 * f + 3]);
    if (++status_ticks % 5000 == 0) {
      std::printf("t=%.1f: %d failed solves; saturated torque ticks per joint:", t, failures);
      for (int j = 0; j < 20; ++j) std::printf(" %d", saturated[j]);
      std::printf("; lowest last joints:");
      for (int f = 0; f < kFingers; ++f) std::printf(" %.2f", lowest[f]);
      std::printf("\n");
      std::fflush(stdout);
      failures = 0;
      saturated.setZero();
      lowest.setConstant(1e9);
    }
    torque = torque.cwiseMax(-effort).cwiseMin(effort);
    systems::TimestampedVector<double> command(torque);
    command.set_timestamp(t);
    sender.get_input_port().FixValue(sc.get(), command);
    drake::lcm::Publish(&bus, settings.channels.wuji_input_channel,
                        sender.get_output_port().Eval<lcmt_robot_input>(*sc));
    if (gains.publish_debug_info && ++ticks % 4 == 0)
      drake::lcm::Publish(&bus, settings.channels.osc_debug_channel,
                          osc.get_output_port_osc_debug().Eval<lcmt_osc_output>(
                              *osc_context));
  }
  return 0;
}
}  // namespace dairlib::wuji

int main(int argc, char** argv) { return dairlib::wuji::DoMain(argc, argv); }
