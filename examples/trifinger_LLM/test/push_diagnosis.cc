// Offline push diagnosis for the trifinger jack (manual; no LCM, no YAML
// edits). Simulates the trifinger + jack exactly like trifinger_sim, runs the
// trifinger OSC (Control) at 1 kHz in-process, and feeds it C3-shaped plans:
// every --plan_period seconds a 4-knot, 0.05 s plan starts at the measured
// fingertips, finger 1's knots advance along --dir at --vref, and finger 1's
// force knots are --force * dir (C3's u: the force applied to the object).
// Knot 0 is stamped measurement time + --lag (the LLM C3 controller stamps it
// measurement time + filtered solve time), and the plan reaches the OSC one
// --plan_period after the measurement, as in the live system. The planner's
// contact gate (force_contact_distance) is reproduced.
#include <iostream>

#include <gflags/gflags.h>

#include "examples/trifinger_LLM/trifinger_utils.h"
#include "lcm/lcm_trajectory.h"

#include "drake/multibody/plant/contact_results.h"
#include "drake/systems/analysis/simulator.h"
#include "drake/systems/framework/diagram_builder.h"

DEFINE_double(force, 0.3, "Planned push force magnitude (N)");
DEFINE_double(lag, 0.067, "Knot-0 stamp minus measurement time (s)");
DEFINE_double(plan_period, 0.067, "Replan / delivery period (s)");
DEFINE_double(vref, 0.03, "Planned fingertip speed along the push (m/s)");
DEFINE_double(push_time, 2.0, "Push duration (s)");
DEFINE_double(gap, 0.004, "Initial fingertip-surface gap before the push (m)");
DEFINE_double(kp_scale, 1.0, "Scale on the OSC fingertip Kp and Kd");
DEFINE_double(lambda_w, -1, "Override LambdaEndEffectorW diagonal (<0 keeps)");
DEFINE_string(point, "top", "top: upper arm end (+y side); low: lower arm end");
DEFINE_bool(gate, true, "Zero the force when the measured gap exceeds force_contact_distance");

namespace dairlib::trifinger_llm {
namespace {
lcmt_timestamped_saved_traj Plan(const MatrixXd& p, const MatrixXd& v,
                                 const MatrixXd& f, const VectorXd& times,
                                 double stamp) {
  LcmTrajectory saved({}, {}, "", "", false);
  for (const auto& [name, data] :
       std::vector<std::pair<std::string, const MatrixXd*>>{
           {"end_effector_position_target", &p},
           {"end_effector_velocity_target", &v},
           {"end_effector_force_target", &f}}) {
    LcmTrajectory::Trajectory block;
    block.traj_name = name;
    block.datatypes = std::vector<std::string>(9, "double");
    block.time_vector = times;
    block.datapoints = *data;
    saved.AddTrajectory(name, block);
  }
  lcmt_timestamped_saved_traj message{};
  message.utime = stamp * 1e6;
  message.saved_traj = saved.GenerateLcmObject();
  return message;
}
}  // namespace

int Main() {
  Settings settings("", "jack");
  settings.osc.K_p_end_effector *= FLAGS_kp_scale;
  settings.osc.K_d_end_effector *= FLAGS_kp_scale;
  if (FLAGS_lambda_w >= 0)
    settings.osc.W_ee_lambda = FLAGS_lambda_w * Eigen::Matrix3d::Identity();
  Control control(settings);

  drake::systems::DiagramBuilder<double> builder;
  auto [plant, scene] =
      drake::multibody::AddMultibodyPlantSceneGraph(&builder, settings.sim.dt);
  const auto robot = AddRobot(&plant, &scene);
  const auto jack =
      AddCubeAndGround(&plant, false, settings.sim.object_models.at(0));
  plant.Finalize();
  auto diagram = builder.Build();
  drake::systems::Simulator<double> simulator(*diagram);
  auto& root = simulator.get_mutable_context();
  auto& pc = plant.GetMyMutableContextFromRoot(&root);
  plant.SetPositions(&pc, robot, settings.sim.q_init_franka);
  plant.SetPositions(&pc, jack, settings.sim.q_init_objects.at(0));
  plant.get_actuation_input_port(robot).FixValue(&pc, VectorXd::Zero(9));
  simulator.Initialize();

  const auto& tip1 = plant.GetBodyByName("fingertip_1");
  std::vector<drake::multibody::BodyIndex> jack_bodies =
      plant.GetBodyIndices(jack);
  // Contact geometry from trifinger_utils' JackClearance (surface distance).
  const auto jack_pose = [&]() {
    Eigen::Matrix<double, 7, 1> pose;
    pose = plant.GetPositions(pc, jack);
    return pose;
  };
  const auto tips = [&]() {
    VectorXd p(9);
    for (int i = 0; i < 3; ++i)
      p.segment<3>(3 * i) =
          plant.EvalBodyPoseInWorld(pc, plant.GetBodyByName(kTips[i]))
              .translation();
    return p;
  };

  // Contact target on the jack (sim pose at start), push direction -y.
  const Vector3d dir(0, -1, 0);
  Vector3d surface;  // fingertip center at zero gap
  if (FLAGS_point == "top")
    surface = Vector3d(0, 0.034 + 0.02666667, 0.0648);
  else  // lower arm end c1- (0.0295, 0.017, 0.0167), approached from +y
    surface = Vector3d(0.0295, 0.017 + 0.02666667, 0.0167 + 0.0);
  const Vector3d start = surface - FLAGS_gap * dir;

  VectorXd hold = settings.initial_tips;
  const auto step_to = [&](double t_end, const std::function<void(double)>& per_ms) {
    while (root.get_time() < t_end - 1e-9) {
      const double t = root.get_time();
      per_ms(t);
      const VectorXd q = plant.GetPositions(pc, robot);
      const VectorXd v = plant.GetVelocities(pc, robot);
      plant.get_actuation_input_port(robot).FixValue(&pc,
                                                     control.Compute(q, v, t));
      simulator.AdvanceTo(t + 1e-3);
    }
  };

  // Approach: above the contact point first, then down to the start point.
  VectorXd above = hold, target = hold;
  above.segment<3>(0) = start + Vector3d(0, 0.02, 0.02);
  target.segment<3>(0) = start;
  control.SetReference(MakeReference(above, VectorXd::Zero(9), 0, 1.0));
  step_to(1.0, [](double) {});
  control.SetReference(MakeReference(target, VectorXd::Zero(9), 1.0, 1.0));
  step_to(2.0, [](double) {});
  const Eigen::Matrix<double, 7, 1> pose0 = jack_pose();
  const VectorXd tips0 = tips();
  std::cout << "start tip1 " << tips0.head<3>().transpose() << "  clearance "
            << JackClearance(pose0, tips0.head<3>()) << "\n";

  // Push with C3-shaped plans.
  struct Pending { double deliver; lcmt_timestamped_saved_traj msg; };
  std::vector<Pending> queue;
  double next_plan = root.get_time();
  const double t_start = root.get_time();
  double lambda_sum = 0, desired_sum = 0, success_sum = 0, force_sum = 0, contact_ms = 0, n = 0;
  const int N = 4;
  const double dt = 0.05;
  step_to(t_start + FLAGS_push_time, [&](double t) {
    if (t >= next_plan - 1e-9) {
      const VectorXd p = tips();
      MatrixXd P(9, N), V = MatrixXd::Zero(9, N), F = MatrixXd::Zero(9, N);
      VectorXd times(N);
      const bool on = !FLAGS_gate ||
                      JackClearance(jack_pose(), p.head<3>()) <=
                          settings.execution.force_contact_distance;
      for (int k = 0; k < N; ++k) {
        times[k] = t + FLAGS_lag + k * dt;
        P.col(k) = p;
        for (int i = 1; i < 3; ++i) P.col(k).segment<3>(3 * i) = hold.segment<3>(3 * i);
        P.col(k).head<3>() = p.head<3>() + FLAGS_vref * k * dt * dir;
        V.col(k).head<3>() = FLAGS_vref * dir;
        if (on) F.col(k).head<3>() = FLAGS_force * dir;
      }
      queue.push_back({t + FLAGS_plan_period, Plan(P, V, F, times, t)});
      next_plan += FLAGS_plan_period;
    }
    while (!queue.empty() && queue.front().deliver <= t + 1e-9) {
      control.SetReference(queue.front().msg);
      queue.erase(queue.begin());
    }
    // Contact force on the jack from fingertip 1.
    const auto& results =
        plant.get_contact_results_output_port()
            .Eval<drake::multibody::ContactResults<double>>(pc);
    Vector3d f = Vector3d::Zero();
    for (int c = 0; c < results.num_point_pair_contacts(); ++c) {
      const auto& info = results.point_pair_contact_info(c);
      const bool a_tip = info.bodyA_index() == tip1.index();
      const bool b_tip = info.bodyB_index() == tip1.index();
      const auto other = a_tip ? info.bodyB_index() : info.bodyA_index();
      if ((a_tip || b_tip) &&
          std::count(jack_bodies.begin(), jack_bodies.end(), other))
        f += b_tip ? -info.contact_force() : info.contact_force();  // on jack (contact_force acts on B)
    }
    for (int c = 0; c < results.num_hydroelastic_contacts(); ++c) {
      const auto& info = results.hydroelastic_contact_info(c);
      (void)info;  // tip-jack pairs are point contacts (rigid-rigid)
    }
    const auto& debug = control.debug();
    if (debug.qp_output.lambda_e_sol.size() == 9) {
      lambda_sum -= Vector3d(debug.qp_output.lambda_e_sol[0],
                             debug.qp_output.lambda_e_sol[1],
                             debug.qp_output.lambda_e_sol[2]).dot(dir);
      for (const auto& data : debug.tracking_data)
        if (data.name == "fingertip_1_force")
          desired_sum -= Vector3d(data.y_des[0], data.y_des[1], data.y_des[2]).dot(dir);
    }
    success_sum += control.success();
    force_sum += f.dot(dir);
    contact_ms += f.norm() > 1e-6;
    n += 1;
  });
  const Eigen::Matrix<double, 7, 1> pose1 = jack_pose();
  const Eigen::Quaterniond q0(pose0[0], pose0[1], pose0[2], pose0[3]);
  const Eigen::Quaterniond q1(pose1[0], pose1[1], pose1[2], pose1[3]);
  std::cout << "force " << FLAGS_force << " lag " << FLAGS_lag << " vref "
            << FLAGS_vref << " point " << FLAGS_point << " gate " << FLAGS_gate
            << " kp_scale " << FLAGS_kp_scale << "\n";
  std::cout << "  jack XY displacement along push (mm): "
            << 1000 * (pose1.segment<2>(4) - pose0.segment<2>(4)).dot(dir.head<2>())
            << "  |XY| " << 1000 * (pose1.segment<2>(4) - pose0.segment<2>(4)).norm()
            << "  dz " << 1000 * (pose1[6] - pose0[6])
            << "  rotation (deg) " << q1.angularDistance(q0) * 180 / M_PI << "\n";
  std::cout << "  mean delivered push (N): " << force_sum / n
            << "  contact fraction " << contact_ms / n
            << "  tip1 travel along push (mm): "
            << 1000 * (tips().head<3>() - tips0.head<3>()).dot(dir) << "\n";
  std::cout << "  OSC: mean desired push " << desired_sum / n
            << "  mean QP lambda_e push " << lambda_sum / n
            << "  QP success fraction " << success_sum / n << "\n";
  return 0;
}
}  // namespace dairlib::trifinger_llm

int main(int argc, char** argv) {
  gflags::ParseCommandLineFlags(&argc, &argv, true);
  return dairlib::trifinger_llm::Main();
}
