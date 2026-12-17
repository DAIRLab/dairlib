// Offline closed-loop jack run (manual): trifinger_sim's plant, the trifinger
// OSC (Control) at 1 kHz and the LLM C3 planner (TrifingerLlmController), all
// in-process. No network LCM: planner channels go to an in-process memq:// DrakeLcm, and YAML
// files are only read. The simulator pauses while C3 solves; each plan
// reaches the OSC after the solve's wall time, as in the live system.
//
// Variants: --fix_stamp re-stamps C3 plans so knot 0 is at the measurement
// time; --gate_distance overrides force_contact_distance; --force_tracking=0
// disables force feedforward; --pos_noise/--ang_noise_deg/--noise_seed add the
// controller's jack pose measurement noise (ObjectPoseNoise, per update). Writes
// one CSV row per planner update (jack pose columns are the true pose; the
// measured pose follows at the end of the row).
#include <chrono>
#include <fstream>
#include <iostream>

#include <gflags/gflags.h>

#include "examples/trifinger_LLM/trifinger_sampling.h"
#include "examples/trifinger_LLM/trifinger_utils.h"
#include "systems/primitives/object_pose_noise.h"
#include "lcm/lcm_trajectory.h"
#include "c3/lcmt_output.hpp"

#include "drake/lcm/drake_lcm.h"
#include "drake/multibody/plant/contact_results.h"
#include "drake/systems/analysis/simulator.h"
#include "drake/systems/framework/diagram_builder.h"

DEFINE_string(goal, "translate", "translate | yaw");
DEFINE_double(goal_dx, 0.0, "Translation goal x offset (m)");
DEFINE_double(goal_dy, -0.04, "Translation goal y offset (m)");
DEFINE_double(goal_yaw, 30, "Yaw goal (deg)");
DEFINE_double(duration, 8, "Seconds of simulation after C3 first becomes active");
DEFINE_bool(fix_stamp, false, "Stamp C3 knot 0 at the measurement time");
DEFINE_double(gate_distance, -1, "Override force_contact_distance (<0 keeps)");
DEFINE_bool(force_tracking, true, "OSC force feedforward");
DEFINE_int32(predict, -1, "Override use_predicted_x0_c3 (-1 keeps YAML)");
DEFINE_int32(predict_reset, -1,
             "Override use_predicted_x0_reset_mechanism (-1 keeps YAML)");
DEFINE_double(nominal_accel, -1, "Override nominal_ee_accel (<0 keeps YAML)");
DEFINE_int32(gating, -1, "Override force_contact_gating (-1 keeps YAML)");
DEFINE_string(force_hold, "foh",
              "foh: OSC interpolates force knots linearly (current); zoh: each "
              "knot's force is held over its interval, as in C3's LCS");
DEFINE_double(fixed_solve, -1, "Use this solve delay instead of wall time (s)");
DEFINE_string(sample, "0,0.064,0.065,0.07,-0.02,0.04,-0.07,-0.02,0.04",
              "9D fingertip sample");
DEFINE_string(csv, "", "Per-update CSV output");
DEFINE_string(controller_params, "",
              "Controller params YAML (default: the jack's own file)");
DEFINE_string(dump, "", "Write C3's x/u solution per active update (CSV)");
DEFINE_bool(resample, false,
            "After each C3 exit, re-send the sample shifted by the jack's XY "
            "displacement (LLM stand-in)");
DEFINE_double(pos_noise, 0, "Jack position measurement noise std (m), isotropic");
DEFINE_double(ang_noise_deg, 0, "Jack RPY measurement noise std (deg)");
DEFINE_int32(noise_seed, 1, "Measurement noise seed");
DEFINE_int32(goal_seed, -1,
             "Benchmark goal: RandomizeFinalGoal(seed), as the controller's "
             "--goal_seed (new support face, yaw, XY); overrides --goal");
DEFINE_int32(topple_arm, -1,
             "Pivot goal: ToppleJack(initial pose, arm) (0-2), as manual mode's "
             "single-topple goal; overrides --goal");
DEFINE_bool(sampling, false,
            "Sampling C3 (TrifingerSamplingC3) chooses samples and subgoals; "
            "--duration is then total sim time and the run stops at the tight "
            "tolerance");
DEFINE_int32(sampler_seed, 1, "TrifingerSamplingC3 seed");
DEFINE_double(tight_pos, 0.02 * 2 / 3, "Tight position tolerance (m, 3D)");
DEFINE_double(tight_ang, 0.1, "Tight orientation tolerance (rad)");
DEFINE_double(loose_pos, 0.05 * 2 / 3, "Loose position tolerance (m, 3D)");
DEFINE_double(loose_ang, 0.4, "Loose orientation tolerance (rad)");

namespace dairlib::trifinger_llm {
namespace {
VectorXd Parse(const std::string& s) {
  std::vector<double> v;
  std::stringstream ss(s);
  std::string item;
  while (std::getline(ss, item, ',')) v.push_back(std::stod(item));
  return Eigen::Map<VectorXd>(v.data(), v.size());
}
}  // namespace

int Main() {
  Settings settings(FLAGS_controller_params, "jack");
  if (FLAGS_gate_distance >= 0)
    settings.execution.force_contact_distance = FLAGS_gate_distance;
  settings.execution.force_tracking = FLAGS_force_tracking;
  auto& options = settings.controller.sampling_c3_options;
  if (FLAGS_predict >= 0) options.use_predicted_x0_c3 = FLAGS_predict;
  if (FLAGS_predict_reset >= 0)
    options.use_predicted_x0_reset_mechanism = FLAGS_predict_reset;
  if (FLAGS_nominal_accel >= 0) options.nominal_ee_accel = FLAGS_nominal_accel;
  if (FLAGS_gating >= 0) settings.execution.force_contact_gating = FLAGS_gating == 1;
  std::cout << "use_predicted_x0_c3 " << options.use_predicted_x0_c3
            << " reset " << options.use_predicted_x0_reset_mechanism
            << " gating " << settings.execution.force_contact_gating.value_or(true)
            << "\n";

  if (FLAGS_goal_seed >= 0) RandomizeFinalGoal(&settings, FLAGS_goal_seed);
  // Goal: the initial jack pose, translated or yawed (or the benchmark goal).
  VectorXd goal = settings.final;
  goal.head(9) = settings.initial_tips;
  goal.segment(16, 15).setZero();
  const auto& q0v = settings.sim.q_init_objects.at(0);
  Eigen::Quaterniond q0(q0v[0], q0v[1], q0v[2], q0v[3]);
  Vector3d p0(q0v[4], q0v[5], q0v[6]);
  if (FLAGS_goal == "yaw") {
    const Eigen::Quaterniond yaw(
        Eigen::AngleAxisd(FLAGS_goal_yaw * M_PI / 180, Vector3d::UnitZ()));
    q0 = yaw * q0;
  } else {
    p0 += Vector3d(FLAGS_goal_dx, FLAGS_goal_dy, 0);
  }
  if (FLAGS_topple_arm >= 0) {
    goal.segment<7>(9) = ToppleJack(q0v.head<7>(), FLAGS_topple_arm);
  } else if (FLAGS_goal_seed < 0) {
    goal.segment<4>(9) << q0.w(), q0.x(), q0.y(), q0.z();
    goal.segment<3>(13) = p0;
  }
  std::cout << "GOAL " << goal.segment<7>(9).transpose() << "\n";
  settings.final = goal;

  const VectorXd sample0 = Parse(FLAGS_sample);
  // As query_LLM does, the subgoal's fingertip targets are the sample.
  goal.head(9) = sample0;
  settings.final.head(9) = sample0;
  TrifingerLlmController planner(settings);
  std::unique_ptr<TrifingerSamplingC3> sampler;
  if (FLAGS_sampling)
    sampler = std::make_unique<TrifingerSamplingC3>(settings, FLAGS_sampler_seed);
  Control control(settings);
  RobotModel robot;
  drake::lcm::DrakeLcm mock("memq://");  // in-process only
  drake::lcm::Subscriber<lcmt_timestamped_saved_traj> exe(
      &mock, settings.channels.c3_trajectory_exec_actor_channel);
  drake::lcm::Subscriber<c3::lcmt_output> c3out(
      &mock, settings.channels.c3_debug_output_curr_channel);
  std::ofstream dump;
  if (!FLAGS_dump.empty()) dump.open(FLAGS_dump);
  drake::lcm::Subscriber<lcmt_timestamped_saved_traj> actplan(
      &mock, settings.channels.c3_actor_curr_plan_channel);
  drake::lcm::Subscriber<lcmt_timestamped_saved_traj> objplan(
      &mock, settings.channels.c3_object_curr_plan_channel);

  drake::systems::DiagramBuilder<double> builder;
  auto [plant, scene] =
      drake::multibody::AddMultibodyPlantSceneGraph(&builder, settings.sim.dt);
  const auto robot_instance = AddRobot(&plant, &scene);
  const auto jack =
      AddCubeAndGround(&plant, false, settings.sim.object_models.at(0));
  plant.Finalize();
  auto diagram = builder.Build();
  drake::systems::Simulator<double> simulator(*diagram);
  auto& root = simulator.get_mutable_context();
  auto& pc = plant.GetMyMutableContextFromRoot(&root);
  plant.SetPositions(&pc, robot_instance, settings.sim.q_init_franka);
  plant.SetPositions(&pc, jack, settings.sim.q_init_objects.at(0));
  plant.get_actuation_input_port(robot_instance).FixValue(&pc, VectorXd::Zero(9));
  simulator.Initialize();
  const auto jack_bodies = plant.GetBodyIndices(jack);
  std::array<drake::multibody::BodyIndex, 3> tip_bodies;
  for (int i = 0; i < 3; ++i) tip_bodies[i] = plant.GetBodyByName(kTips[i]).index();

  const auto measure = [&]() {
    VectorXd object(13);
    object << plant.GetPositions(pc, jack), plant.GetVelocities(pc, jack);
    return robot.State(plant.GetPositions(pc, robot_instance),
                       plant.GetVelocities(pc, robot_instance), object);
  };
  // As trifinger_LLM_c3_controller: noise on the jack pose (velocity kept),
  // Gauss-Markov (tau = 0.3 s) per measurement time.
  const bool noisy = FLAGS_pos_noise > 0 || FLAGS_ang_noise_deg > 0;
  systems::ObjectPoseNoise pose_noise(
      noisy, FLAGS_noise_seed, Vector3d::Constant(FLAGS_pos_noise),
      FLAGS_ang_noise_deg * M_PI / 180);
  auto noise_context = pose_noise.CreateDefaultContext();
  const auto add_noise = [&](const VectorXd& truth, double t) {
    lcmt_object_state msg;
    msg.utime = static_cast<int64_t>(t * 1e6);
    msg.num_positions = 7;
    msg.num_velocities = 6;
    msg.position.assign(truth.data() + 9, truth.data() + 16);
    msg.velocity.assign(truth.data() + 16, truth.data() + 22);
    pose_noise.get_input_port().FixValue(noise_context.get(), msg);
    const auto& out =
        pose_noise.get_output_port().Eval<lcmt_object_state>(*noise_context);
    VectorXd x = truth;
    x.segment<7>(9) = Eigen::Map<const VectorXd>(out.position.data(), 7);
    return x;
  };
  // Force on the jack from each fingertip (world).
  const auto tip_forces = [&]() {
    const auto& results =
        plant.get_contact_results_output_port()
            .Eval<drake::multibody::ContactResults<double>>(pc);
    MatrixXd f = MatrixXd::Zero(3, 3);
    for (int c = 0; c < results.num_point_pair_contacts(); ++c) {
      const auto& info = results.point_pair_contact_info(c);
      for (int i = 0; i < 3; ++i) {
        const bool a = info.bodyA_index() == tip_bodies[i];
        const bool b = info.bodyB_index() == tip_bodies[i];
        if (!a && !b) continue;
        const auto other = a ? info.bodyB_index() : info.bodyA_index();
        if (!std::count(jack_bodies.begin(), jack_bodies.end(), other)) continue;
        // contact_force() acts on body B.
        f.col(i) += a ? Vector3d(info.contact_force())
                      : Vector3d(-info.contact_force());
      }
    }
    return f;
  };

  const Eigen::Vector2d jack0(q0v[4], q0v[5]);
  if (!sampler) {
    planner.SetSample(sample0);
    planner.SetSubgoal(goal);
  }
  const Eigen::Quaterniond q_goal(goal[9], goal[10], goal[11], goal[12]);
  const Vector3d p_goal = goal.segment<3>(13);
  double t_loose = -1, t_tight = -1, min_pos = 1e9, min_ang = 1e9, max_pos = 0,
         max_ang = 0;
  const auto errors = [&](const VectorXd& xt) {
    const Eigen::Quaterniond q(xt[9], xt[10], xt[11], xt[12]);
    return std::make_pair((xt.segment<3>(13) - p_goal).norm(),
                          q.normalized().angularDistance(q_goal.normalized()));
  };
  bool was_active = false;
  int episodes = 0;

  std::ofstream csv;
  if (!FLAGS_csv.empty()) {
    csv.open(FLAGS_csv);
    csv << "wall,t,active,solve,jx,jy,jz,qw,qx,qy,qz,"
           "plan_dx,plan_dy,plan_dyaw,"
           "u0x,u0y,u0z,u1x,u1y,u1z,u2x,u2y,u2z,"
           "g0x,g0y,g0z,g1x,g1y,g1z,g2x,g2y,g2z,"
           "f0x,f0y,f0z,f1x,f1y,f1z,f2x,f2y,f2z,"
           "gap0,gap1,gap2,"
           "e0x,e0y,e0z,e1x,e1y,e1z,e2x,e2y,e2z,"
           "l0x,l0y,l0z,l1x,l1y,l1z,l2x,l2y,l2z,"
           "tc0,tc1,tc2,uk0,uk1,uk2,uk3,vk0,vk1,vk2,vk3,"
           "m1x,m1y,m1z,s1x,s1y,s1z,k1x,k1y,k1z,mv1x,mv1y,mv1z,sv1x,sv1y,sv1z,"
           "mqw,mqx,mqy,mqz,mjx,mjy,mjz\n";
  }
  double t_active = -1;
  int updates = 0, active_updates = 0;
  while (true) {
    const double t = root.get_time();
    {
      const auto [pe, ae] = errors(measure());
      min_pos = std::min(min_pos, pe);
      min_ang = std::min(min_ang, ae);
      max_pos = std::max(max_pos, pe);
      max_ang = std::max(max_ang, ae);
      if (t_loose < 0 && pe < FLAGS_loose_pos && ae < FLAGS_loose_ang) t_loose = t;
      if (t_tight < 0 && pe < FLAGS_tight_pos && ae < FLAGS_tight_ang) {
        t_tight = t;
        if (sampler) break;
      }
    }
    if (sampler) {
      if (t > FLAGS_duration) break;
    } else if (t_active >= 0 && t > t_active + FLAGS_duration) {
      break;
    }
    if (!sampler && t_active < 0 && t > 30) {
      std::cout << "C3 never became active\n";
      break;
    }
    const VectorXd x_true = measure();
    const VectorXd x = add_noise(x_true, t);
    const auto wall0 = std::chrono::steady_clock::now();
    if (sampler) sampler->Step(planner, x, plant.GetPositions(pc, robot_instance), t);
    planner.Update(x, t);
    const double wall =
        std::chrono::duration<double>(std::chrono::steady_clock::now() - wall0)
            .count();
    const bool active = planner.active();
    // The planner solves C3 every update (also while repositioning, ~65 ms),
    // so --fixed_solve applies to every update.
    const double solve = FLAGS_fixed_solve > 0 ? FLAGS_fixed_solve : wall;
    lcmt_timestamped_saved_traj reference = planner.tracking();
    if (active && !was_active) ++episodes;
    if (!sampler && FLAGS_resample && was_active && !active) {
      VectorXd shifted = sample0;
      for (int i = 0; i < 3; ++i)
        shifted.segment<2>(3 * i) += x.segment<2>(13) - jack0;
      planner.SetSample(shifted);
      VectorXd subgoal = goal;
      subgoal.head(9) = shifted;
      planner.SetSubgoal(subgoal);
    }
    was_active = active;
    if (active && t_active < 0) {
      t_active = t;
      std::cout << "C3 active at t=" << t << "\n";
    }
    double plan_dx = 0, plan_dy = 0, plan_dyaw = 0;
    MatrixXd u = MatrixXd::Zero(3, 3), g = u;
    VectorXd uk = VectorXd::Zero(8);  // finger 1 y-force knots, finger 2 y-force knots
    if (active) {
      ++active_updates;
      planner.PublishPlannerChannels(&mock);
      mock.HandleSubscriptions(0);
      if (dump.is_open()) {
        // One row per knot: t, knot, x (31), u (9).
        const auto& sol = c3out.message().solution;
        for (int k = 0; k < sol.num_points; ++k) {
          dump << t << "," << k;
          for (int r = 0; r < sol.num_state_variables; ++r) dump << "," << sol.x_sol[r][k];
          for (int r = 0; r < sol.num_input_variables; ++r) dump << "," << sol.u_sol[r][k];
          dump << "\n";
        }
      }
      const LcmTrajectory obj(objplan.message().saved_traj);
      const auto& P = obj.GetTrajectory("object_position_target_0").datapoints;
      const auto& Q = obj.GetTrajectory("object_orientation_target_0").datapoints;
      plan_dx = P(0, P.cols() - 1) - P(0, 0);
      plan_dy = P(1, P.cols() - 1) - P(1, 0);
      const Eigen::Quaterniond qa(Q(0, 0), Q(1, 0), Q(2, 0), Q(3, 0));
      const Eigen::Quaterniond qb(Q(0, Q.cols() - 1), Q(1, Q.cols() - 1),
                                  Q(2, Q.cols() - 1), Q(3, Q.cols() - 1));
      plan_dyaw = (qb * qa.conjugate()).toRotationMatrix().eulerAngles(2, 1, 0)[0];
      const LcmTrajectory ex(exe.message().saved_traj);
      const auto& F = ex.GetTrajectory("end_effector_force_target").datapoints;
      for (int i = 0; i < 3; ++i) u.col(i) = F.block<3, 1>(3 * i, 0);
      for (int k = 0; k < 4 && k < F.cols(); ++k) {
        uk[k] = F(1, k);
        uk[4 + k] = F(4, k);
      }
      if (FLAGS_fix_stamp) {
        for (auto& block : reference.saved_traj.trajectories) {
          const double shift = block.time_vec[0] - t;
          for (double& time : block.time_vec) time -= shift;
        }
      }
      if (FLAGS_force_hold == "zoh") {
        // Rebuild with 2 points per interval: positions/velocities stay
        // piecewise linear, forces are piecewise constant.
        const LcmTrajectory old(reference.saved_traj);
        const auto& p = old.GetTrajectory("end_effector_position_target");
        const auto& f = old.GetTrajectory("end_effector_force_target");
        const int n = p.time_vector.size();
        // Same velocity reference the OSC derives when none is sent.
        LcmTrajectory::Trajectory v = p;
        v.datapoints.setZero();
        if (old.HasTrajectory("end_effector_velocity_target"))
          v = old.GetTrajectory("end_effector_velocity_target");
        else
          for (int k = 0; k + 1 < n; ++k)
            v.datapoints.col(k) = (p.datapoints.col(k + 1) - p.datapoints.col(k)) /
                                  (p.time_vector[k + 1] - p.time_vector[k]);
        VectorXd times(2 * n - 1);
        MatrixXd P(9, 2 * n - 1), V = P, Fz = P;
        for (int k = 0; k < n; ++k) {
          times[2 * k] = p.time_vector[k];
          P.col(2 * k) = p.datapoints.col(k);
          V.col(2 * k) = v.datapoints.col(k);
          Fz.col(2 * k) = f.datapoints.col(k);
          if (k + 1 < n) {
            const double eps = 1e-4, span = p.time_vector[k + 1] - p.time_vector[k];
            const double s = 1 - eps / span;
            times[2 * k + 1] = p.time_vector[k + 1] - eps;
            P.col(2 * k + 1) = (1 - s) * p.datapoints.col(k) + s * p.datapoints.col(k + 1);
            V.col(2 * k + 1) = (1 - s) * v.datapoints.col(k) + s * v.datapoints.col(k + 1);
            Fz.col(2 * k + 1) = f.datapoints.col(k);
          }
        }
        LcmTrajectory rebuilt({}, {}, "", "", false);
        for (const auto& [name, data] :
             std::vector<std::pair<std::string, const MatrixXd*>>{
                 {"end_effector_position_target", &P},
                 {"end_effector_velocity_target", &V},
                 {"end_effector_force_target", &Fz}}) {
          LcmTrajectory::Trajectory block;
          block.traj_name = name;
          block.datatypes = std::vector<std::string>(9, "double");
          block.time_vector = times;
          block.datapoints = *data;
          rebuilt.AddTrajectory(name, block);
        }
        reference.saved_traj = rebuilt.GenerateLcmObject();
      }
      const LcmTrajectory tr(reference.saved_traj);
      const auto& G = tr.GetTrajectory("end_effector_force_target").datapoints;
      for (int i = 0; i < 3; ++i) g.col(i) = G.block<3, 1>(3 * i, 0);
    }
    // Run the OSC on the previous reference while this plan is "solving".
    MatrixXd delivered = MatrixXd::Zero(3, 3), error = delivered, lambda = delivered;
    int steps = 0;
    const double t_deliver = t + std::max(solve, 1e-3);
    while (root.get_time() < t_deliver - 1e-9) {
      const double now = root.get_time();
      plant.get_actuation_input_port(robot_instance)
          .FixValue(&pc, control.Compute(plant.GetPositions(pc, robot_instance),
                                         plant.GetVelocities(pc, robot_instance),
                                         now));
      simulator.AdvanceTo(now + 1e-3);
      delivered += tip_forces();
      const auto& debug = control.debug();
      for (const auto& data : debug.tracking_data)
        for (int i = 0; i < 3; ++i)
          if (data.name == kTips[i])
            for (int a = 0; a < 3; ++a) error(a, i) += data.y_des[a] - data.y[a];
      if (debug.qp_output.lambda_e_sol.size() == 9)
        for (int i = 0; i < 3; ++i)
          for (int a = 0; a < 3; ++a)
            lambda(a, i) += -debug.qp_output.lambda_e_sol[3 * i + a];  // on object
      ++steps;
    }
    delivered /= std::max(steps, 1);
    error /= std::max(steps, 1);
    lambda /= std::max(steps, 1);
    control.SetReference(reference);
    ++updates;
    if (csv.is_open()) {
      const VectorXd pose = plant.GetPositions(pc, jack);
      csv << wall << "," << t << "," << active << "," << solve << "," << x_true[13] << ","
          << x_true[14] << "," << x_true[15] << "," << x_true[9] << "," << x_true[10] << ","
          << x_true[11] << "," << x_true[12] << "," << plan_dx << "," << plan_dy << ","
          << plan_dyaw;
      for (const auto* m : {&u, &g, &delivered})
        for (int i = 0; i < 3; ++i)
          for (int a = 0; a < 3; ++a) csv << "," << (*m)(a, i);
      Eigen::Matrix<double, 7, 1> jp = x_true.segment<7>(9);
      for (int i = 0; i < 3; ++i)
        csv << "," << JackClearance(jp, x.segment<3>(3 * i));
      for (const auto* m : {&error, &lambda})
        for (int i = 0; i < 3; ++i)
          for (int a = 0; a < 3; ++a) csv << "," << (*m)(a, i);
      // Clearance of each tip's first planned knot (position target).
      const LcmTrajectory tr(reference.saved_traj);
      const auto& P = tr.GetTrajectory("end_effector_position_target").datapoints;
      for (int i = 0; i < 3; ++i)
        csv << "," << JackClearance(jp, P.block<3, 1>(3 * i, P.cols() > 1 ? 1 : 0));
      for (int k = 0; k < 8; ++k) csv << "," << uk[k];
      // Finger 2: measured, C3 start (x_sol[0]) and knot 1 positions, plus
      // measured and C3 start velocities.
      MatrixXd K = MatrixXd::Zero(9, 2), AP = MatrixXd::Zero(18, 1);
      if (active) {
        K = LcmTrajectory(exe.message().saved_traj)
                .GetTrajectory("end_effector_position_target").datapoints;
        AP = LcmTrajectory(actplan.message().saved_traj)
                 .GetTrajectory("end_effector_position_target").datapoints;
      }
      for (int a = 0; a < 3; ++a) csv << "," << x[3 + a];
      for (int a = 0; a < 3; ++a) csv << "," << K(3 + a, 0);
      for (int a = 0; a < 3; ++a) csv << "," << K(3 + a, 1);
      for (int a = 0; a < 3; ++a) csv << "," << x[19 + a];
      for (int a = 0; a < 3; ++a) csv << "," << (AP.rows() == 18 ? AP(12 + a, 0) : 0.);
      for (int a = 0; a < 7; ++a) csv << "," << x[9 + a];
      csv << "\n";
    }
  }
  const VectorXd x = measure();
  {
    const auto [pe, ae] = errors(x);
    std::cout << "RESULT goal_seed " << FLAGS_goal_seed << " t_active " << t_active
              << " t_end " << root.get_time() << " max_pos " << max_pos
              << " max_ang " << max_ang
              << " t_loose " << t_loose << " t_tight " << t_tight << " pos_err " << pe
              << " ang_err " << ae << " min_pos " << min_pos << " min_ang " << min_ang
              << " episodes " << episodes << "\n";
  }
  std::cout << "episodes " << episodes << " ";
  std::cout << "updates " << updates << " active " << active_updates
            << "  jack xy " << x.segment<2>(13).transpose() << " (goal "
            << goal.segment<2>(13).transpose() << ")  quat "
            << x.segment<4>(9).transpose() << "\n";
  return 0;
}
}  // namespace dairlib::trifinger_llm

int main(int argc, char** argv) {
  gflags::ParseCommandLineFlags(&argc, &argv, true);
  return dairlib::trifinger_llm::Main();
}
