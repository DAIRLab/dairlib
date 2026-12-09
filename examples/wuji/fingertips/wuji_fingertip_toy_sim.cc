// Toy simulator on LCM: the fingertip scene (five floating XYZ spheres, the
// cube, and the LCS palm, i.e. exactly C3's fingertip LCS model) stands in for
// wuji_sim + wuji_fingertip_osc_controller, so the same fingertip C3
// controller (its stages and repositions) drives it unchanged.
//
// Each tip is driven like the fingertip OSC drives the real fingertip:
//   a = clamp(Kp (p_ref + offset - p) + Kd (v_ref - v), +-tip_acceleration)
//   F = tip_mass * a + u      (u: C3's planned tip force, force tracking)
// on a sphere of mass tip_mass (the fingers' task-space inertia, ~23 g), with
// the OSC's force offset (u / force_offset_stiffness, optionally filtered).
// The reference is the first-order hold of the latest
// WUJI_TRACKING_TRAJECTORY (clamped at its ends), as in the OSC.
//
// Publishes WUJI_STATE (the hand joints reaching the tips, by IK),
// WUJI_CUBE_STATE, WUJI_FINGER_CONTACT_FORCES (contact force on each tip,
// world frame) and WUJI_TOY_TIPS (tip positions and velocities: run the C3
// controller with --tip_state_channel=WUJI_TOY_TIPS, since the IK posture
// misses tips pushed out of the hand's reach), at --publish_rate.
#include <chrono>
#include <iostream>

#include <gflags/gflags.h>

#include "dairlib/lcmt_object_state.hpp"
#include "dairlib/lcmt_robot_output.hpp"
#include "dairlib/lcmt_c3_state.hpp"
#include "dairlib/lcmt_timestamped_saved_traj.hpp"
#include "examples/wuji/fingertips/wuji_fingertip_model.h"
#include "examples/wuji/wuji_reduced_model.h"
#include "examples/wuji/wuji_utils.h"
#include "lcm/lcm_trajectory.h"
#include "systems/robot_lcm_systems.h"

#include "drake/geometry/meshcat_visualizer.h"
#include "drake/lcm/drake_lcm.h"
#include "drake/lcm/lcm_messages.h"
#include "drake/multibody/plant/contact_results.h"
#include "drake/systems/analysis/simulator.h"
#include "drake/systems/framework/diagram_builder.h"

DEFINE_string(hand, "right", "left or right hand");
DEFINE_string(lcm_url, "udpm://239.255.76.67:7667?ttl=0", "LCM URL");
DEFINE_bool(yaw_mpc, false, "Yaw task (yaw grasp)");
DEFINE_bool(roll_mpc, false, "Roll task (roll grasp)");
DEFINE_string(lcs_palm, "boxes", "Palm geometry: box, boxes, or urdf (as C3's LCS)");
DEFINE_double(tip_standoff, .005, "Initial tip standoff from the cube (m), as wuji_sim");
DEFINE_double(sim_dt, 1e-3, "Simulator time step (s)");
DEFINE_double(tip_mass, .023,
              "Sphere mass (kg): the fingers' task-space inertia at the tip");
DEFINE_double(tip_kp, 1e4, "Tip position gain (1/s^2), as the OSC's");
DEFINE_double(tip_kd, 200, "Tip velocity gain (1/s), as the OSC's");
DEFINE_double(tip_acceleration, 20,
              "Per-axis bound on the commanded tip acceleration (m/s^2), as the OSC's");
DEFINE_bool(force_tracking, true, "Add C3's planned tip force u");
DEFINE_double(force_offset_stiffness, 0.,
              "Shift each tip target by its planned force / this (N/m); 0: off");
DEFINE_double(force_offset_filter, 0.,
              "Time constant (s) of a first-order filter on that offset; 0: the "
              "offset follows each plan's force knots");
DEFINE_double(friction, .4, "Coulomb friction of every contact");
DEFINE_double(publish_rate, 1000, "State publish rate (Hz)");
DEFINE_double(realtime_rate, 1., "Simulator realtime rate");
DEFINE_int32(meshcat_port, 7001, "Meshcat port (0: none)");

namespace dairlib::wuji {
namespace {

VectorXd Interpolate(const VectorXd& times, const MatrixXd& data, double t) {
  if (t <= times[0]) return data.col(0);
  for (int k = 1; k < times.size(); ++k)
    if (t < times[k]) {
      const double a = (t - times[k - 1]) / (times[k] - times[k - 1]);
      return (1 - a) * data.col(k - 1) + a * data.col(k);
    }
  return data.col(data.cols() - 1);
}

// Slope of the first-order hold at t (zero outside it).
VectorXd Slope(const VectorXd& times, const MatrixXd& data, double t) {
  for (int k = 1; k < times.size(); ++k)
    if (t >= times[k - 1] && t < times[k])
      return (data.col(k) - data.col(k - 1)) / (times[k] - times[k - 1]);
  return VectorXd::Zero(data.rows());
}

void SetFriction(SceneGraph* scene_graph, const Plant& plant,
                 drake::geometry::GeometryId id, double mu) {
  auto props = *scene_graph->model_inspector().GetProximityProperties(id);
  props.UpdateProperty("material", "coulomb_friction",
                       drake::multibody::CoulombFriction<double>(mu, mu));
  scene_graph->AssignRole(*plant.get_source_id(), id, props,
                          drake::geometry::RoleAssign::kReplace);
}

}  // namespace

int DoMain(int argc, char** argv) {
  gflags::ParseCommandLineFlags(&argc, &argv, true);
  DRAKE_THROW_UNLESS(FLAGS_yaw_mpc != FLAGS_roll_mpc);
  auto settings = FLAGS_roll_mpc ? RollGraspSettings(FLAGS_hand)
                                 : YawGraspSettings(FLAGS_hand);
  settings.lcs_palm = FLAGS_lcs_palm;
  const auto spheres = FingertipSpheres(settings);
  FingertipKinematics kinematics(settings, spheres);
  VectorXd q_hand = StandoffPosture(settings, spheres, FLAGS_tip_standoff);
  const VectorXd tips0 = kinematics.Positions(q_hand);

  drake::systems::DiagramBuilder<double> builder;
  auto [plant, scene_graph] =
      drake::multibody::AddMultibodyPlantSceneGraph(&builder, FLAGS_sim_dt);
  plant.set_contact_model(drake::multibody::ContactModel::kPoint);
  const auto pairs =
      AddFingertipScene(&plant, &scene_graph, settings, spheres, FLAGS_tip_mass);
  for (const auto& group : pairs)
    for (const auto& pair : group) {
      SetFriction(&scene_graph, plant, pair.first(), FLAGS_friction);
      SetFriction(&scene_graph, plant, pair.second(), FLAGS_friction);
    }
  plant.Finalize();
  DRAKE_THROW_UNLESS(plant.num_positions() == 22 && plant.num_velocities() == 21);
  std::array<drake::multibody::BodyIndex, 5> tip_bodies;
  for (int f = 0; f < kFingers; ++f)
    tip_bodies[f] = plant.GetBodyByName("tip_" + kFingerNames[f]).index();
  const auto cube = plant.GetBodyByName("cube").model_instance();
  auto* cube_sender = builder.AddSystem<systems::ObjectStateSender>(plant, true, cube);
  builder.Connect(plant.get_state_output_port(cube), cube_sender->get_input_port_state());
  std::shared_ptr<drake::geometry::Meshcat> meshcat;
  if (FLAGS_meshcat_port > 0) {
    drake::geometry::MeshcatParams mp;
    mp.port = FLAGS_meshcat_port;
    meshcat = std::make_shared<drake::geometry::Meshcat>(mp);
    drake::geometry::MeshcatVisualizerParams vis;
    vis.role = drake::geometry::Role::kProximity;
    drake::geometry::MeshcatVisualizer<double>::AddToBuilder(&builder, scene_graph,
                                                             meshcat, vis);
  }
  auto diagram = builder.Build();
  drake::systems::Simulator<double> simulator(*diagram);
  simulator.set_target_realtime_rate(FLAGS_realtime_rate);
  auto& root = simulator.get_mutable_context();
  auto& pc = plant.GetMyMutableContextFromRoot(&root);
  VectorXd q0(22);
  q0 << tips0, settings.initial_cube;
  plant.SetPositions(&pc, q0);
  plant.get_actuation_input_port().FixValue(&pc, VectorXd::Zero(15));
  simulator.Initialize();

  // The hand joint state the C3 controller reads (its FK gives the tips).
  systems::RobotOutputSender hand_sender(kinematics.plant, false);
  auto hand_context = hand_sender.CreateDefaultContext();
  drake::lcm::DrakeLcm bus(FLAGS_lcm_url);
  drake::lcm::Subscriber<lcmt_timestamped_saved_traj> plan(
      &bus, settings.channels.tracking_trajectory_actor_channel);
  VectorXd times, hold = tips0, offset = VectorXd::Zero(15);
  MatrixXd positions, forces;
  double stamp = -1, offset_time = -1, next_publish = 0;
  int64_t plan_count = 0;
  std::printf("Wuji fingertip toy sim: tip mass %.3f kg, Kp %g, Kd %g, accel %g, "
              "force tracking %s, offset k %g filter %g, friction %g\n",
              FLAGS_tip_mass, FLAGS_tip_kp, FLAGS_tip_kd, FLAGS_tip_acceleration,
              FLAGS_force_tracking ? "on" : "off", FLAGS_force_offset_stiffness,
              FLAGS_force_offset_filter, FLAGS_friction);
  std::fflush(stdout);
  using Clock = std::chrono::steady_clock;
  const auto seconds = [](Clock::time_point a) {
    return std::chrono::duration<double>(Clock::now() - a).count();
  };
  double time_step = 0, time_ik = 0, time_publish = 0;
  int64_t ticks = 0;
  while (true) {
    while (bus.HandleSubscriptions(0) > 0) {}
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
              p.time_vector.size() >= 2 && u.time_vector.isApprox(p.time_vector) &&
              p.datapoints.allFinite() && u.datapoints.allFinite()) {
            times = p.time_vector;
            positions = p.datapoints;
            forces = u.datapoints;
            stamp = message.utime * 1e-6;
          }
        }
      }
    }
    const double t = root.get_time();
    const VectorXd q = plant.GetPositions(pc), v = plant.GetVelocities(pc);
    const bool have_plan = times.size() > 1;
    const VectorXd u_plan =
        have_plan ? Interpolate(times, forces, t) : VectorXd::Zero(15);
    if (FLAGS_force_offset_filter > 0) {
      const double step =
          offset_time < 0 ? 1. : (t - offset_time) / FLAGS_force_offset_filter;
      offset += std::min(step, 1.) * (u_plan - offset);
      offset_time = t;
    }
    VectorXd reference = have_plan ? Interpolate(times, positions, t) : hold;
    const VectorXd rate = have_plan ? Slope(times, positions, t) : VectorXd::Zero(15);
    if (FLAGS_force_tracking && FLAGS_force_offset_stiffness > 0)
      reference += (FLAGS_force_offset_filter > 0 ? offset : u_plan) /
                   FLAGS_force_offset_stiffness;
    const VectorXd accel =
        (FLAGS_tip_kp * (reference - q.head(15)) + FLAGS_tip_kd * (rate - v.head(15)))
            .cwiseMax(-FLAGS_tip_acceleration)
            .cwiseMin(FLAGS_tip_acceleration);
    VectorXd force = FLAGS_tip_mass * accel;
    if (FLAGS_force_tracking) force += u_plan;
    plant.get_actuation_input_port().FixValue(&pc, force);
    auto clock = Clock::now();
    simulator.AdvanceTo(t + FLAGS_sim_dt);
    time_step += seconds(clock);
    if (++ticks % 5000 == 0) {
      std::printf("t=%.1f: per tick step %.2f ms, IK %.2f ms, publish %.2f ms\n",
                  root.get_time(), 1e3 * time_step / 5000, 1e3 * time_ik / 5000,
                  1e3 * time_publish / 5000);
      std::fflush(stdout);
      time_step = time_ik = time_publish = 0;
    }

    if (root.get_time() + 1e-9 < next_publish) continue;
    next_publish = root.get_time() + 1 / FLAGS_publish_rate;
    const double now = root.get_time();
    const VectorXd qn = plant.GetPositions(pc), vn = plant.GetVelocities(pc);
    clock = Clock::now();
    // Two Gauss-Newton steps per tick (warm-started): the hand posture
    // reaching the tips, and joint rates reproducing the tip velocities.
    for (int iter = 0; iter < 2; ++iter) {
      const VectorXd error = qn.head(15) - kinematics.Positions(q_hand);
      const MatrixXd J = kinematics.Jacobian(q_hand);
      for (int f = 0; f < kFingers; ++f) {
        const MatrixXd Jf = J.block(3 * f, 4 * f, 3, 4);
        const Eigen::Vector4d step =
            Jf.transpose() * (Jf * Jf.transpose() + 1e-6 * Eigen::Matrix3d::Identity())
                                 .ldlt()
                                 .solve(error.segment<3>(3 * f));
        q_hand.segment<4>(4 * f) = (q_hand.segment<4>(4 * f) + step)
                                       .cwiseMax(kinematics.lower.segment<4>(4 * f))
                                       .cwiseMin(kinematics.upper.segment<4>(4 * f));
      }
    }
    VectorXd v_hand = VectorXd::Zero(20);
    {
      const MatrixXd J = kinematics.Jacobian(q_hand);
      for (int f = 0; f < kFingers; ++f) {
        const MatrixXd Jf = J.block(3 * f, 4 * f, 3, 4);
        v_hand.segment<4>(4 * f) =
            Jf.transpose() * (Jf * Jf.transpose() + 1e-6 * Eigen::Matrix3d::Identity())
                                 .ldlt()
                                 .solve(vn.segment<3>(3 * f));
      }
    }
    time_ik += seconds(clock);
    clock = Clock::now();
    VectorXd x_hand(40);
    x_hand << q_hand, v_hand;
    hand_context->SetTime(now);
    hand_sender.get_input_port_state().FixValue(hand_context.get(), x_hand);
    drake::lcm::Publish(&bus, settings.channels.wuji_state_channel,
                        hand_sender.get_output_port().Eval<lcmt_robot_output>(*hand_context),
                        now);
    drake::lcm::Publish(&bus, settings.channels.object_state_channels.at(0),
                        cube_sender->get_output_port().Eval<lcmt_object_state>(
                            cube_sender->GetMyContextFromRoot(root)),
                        now);
    VectorXd contact = VectorXd::Zero(15);
    const auto& results =
        plant.get_contact_results_output_port()
            .Eval<drake::multibody::ContactResults<double>>(pc);
    for (int i = 0; i < results.num_point_pair_contacts(); ++i) {
      const auto& info = results.point_pair_contact_info(i);
      for (int f = 0; f < kFingers; ++f) {
        // contact_force() acts on body B; body A gets the opposite.
        if (info.bodyB_index() == tip_bodies[f])
          contact.segment<3>(3 * f) += info.contact_force();
        else if (info.bodyA_index() == tip_bodies[f])
          contact.segment<3>(3 * f) -= info.contact_force();
      }
    }
    lcmt_c3_state message;
    message.utime = static_cast<int64_t>(now * 1e6);
    message.num_states = 15;
    message.state.assign(contact.data(), contact.data() + 15);
    message.state_names.resize(15);
    for (int i = 0; i < 15; ++i)
      message.state_names[i] = "fingertip_force_" + std::to_string(i);
    drake::lcm::Publish(&bus, settings.channels.finger_contact_forces_channel, message,
                        now);
    // The tips themselves (the C3 controller's --tip_state_channel).
    lcmt_c3_state tips;
    tips.utime = message.utime;
    tips.num_states = 30;
    tips.state.resize(30);
    tips.state_names.resize(30);
    for (int i = 0; i < 15; ++i) {
      tips.state[i] = qn[i];
      tips.state[15 + i] = vn[i];
      tips.state_names[i] = "tip_position_" + std::to_string(i);
      tips.state_names[15 + i] = "tip_velocity_" + std::to_string(i);
    }
    drake::lcm::Publish(&bus, "WUJI_TOY_TIPS", tips, now);
    time_publish += seconds(clock);
  }
  return 0;
}
}  // namespace dairlib::wuji

int main(int argc, char** argv) { return dairlib::wuji::DoMain(argc, argv); }
