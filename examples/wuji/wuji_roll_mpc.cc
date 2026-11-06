// Full-model C3/OSC roll experiment with synchronous measured feedback.
#include <chrono>
#include <fstream>
#include <iomanip>
#include <iostream>

#include <gflags/gflags.h>

#include "examples/wuji/wuji_reduced_model.h"

#include "drake/geometry/meshcat_visualizer.h"
#include "drake/multibody/parsing/parser.h"
#include "drake/systems/analysis/simulator.h"
#include "drake/systems/framework/diagram_builder.h"

DEFINE_string(grasp, "examples/wuji/calibration/right_roll_grasp.json",
              "Initial joint configuration");
DEFINE_string(options, "examples/wuji/controller_profiles/roll_c3.yaml",
              "Full C3 options");
DEFINE_string(prefix, "/tmp/wuji_roll", "Output CSV/JSON prefix");
DEFINE_string(html, "", "Optional standalone Meshcat recording");
DEFINE_double(duration, 12., "MPC simulated seconds after settling");
DEFINE_double(roll, -90.,
              "World X rotation in degrees; negative rolls toward +Y fingers");
DEFINE_bool(meshcat, false, "Show Meshcat during the experiment");

int main(int argc, char** argv) {
  gflags::ParseCommandLineFlags(&argc, &argv, true);
  using namespace dairlib::wuji;
  auto settings = YawGraspSettings("right");
  const std::string cube_file = "examples/wuji/urdf/cube/cube_roll_4cm.sdf";
  settings.sim.object_models = {cube_file};
  settings.controller.object_models = {cube_file};
  settings.initial_cube[6] = settings.geometry.palm_top + .02;
  settings.initial_q = Load<ReducedGrasp>(FLAGS_grasp).joint_positions;
  settings.controller.sampling_c3_options =
      Load<SamplingC3Options>(FLAGS_options);
  DRAKE_THROW_UNLESS(settings.initial_q.size() == 20 && FLAGS_duration > 0);
  WujiC3Controller planner(settings);
  // Retain C3's built-in orientation metric; add no custom coupled costs.
  DRAKE_THROW_UNLESS(
      settings.controller.sampling_c3_options.use_quaternion_dependent_cost);
  WujiControl osc(settings, true);
  DRAKE_THROW_UNLESS(osc.model.JointSelfSafe(settings.initial_q));
  osc.SetMode(true);
  drake::systems::DiagramBuilder<double> builder;
  auto [plant, sg] =
      drake::multibody::AddMultibodyPlantSceneGraph(&builder, settings.sim.dt);
  const auto hand = AddHand(&plant, &sg, "right");
  const auto cube = drake::multibody::Parser(&plant).AddModels(
      settings.sim.object_models.at(0))[0];
  plant.Finalize();
  std::shared_ptr<drake::geometry::Meshcat> meshcat;
  drake::geometry::MeshcatVisualizer<double>* vis = nullptr;
  if (FLAGS_meshcat || !FLAGS_html.empty()) {
    drake::geometry::MeshcatParams mp;
    mp.port = 0;
    meshcat = std::make_shared<drake::geometry::Meshcat>(mp);
    meshcat->SetCameraPose(Vector3d(.23, -.11, .23), Vector3d(0, .075, .055));
    drake::geometry::MeshcatVisualizerParams vp;
    vp.publish_period = .025;
    vis = &drake::geometry::MeshcatVisualizer<double>::AddToBuilder(
        &builder, sg, meshcat, vp);
  }
  auto diagram = builder.Build();
  drake::systems::Simulator<double> sim(*diagram);
  auto& pc = plant.GetMyMutableContextFromRoot(&sim.get_mutable_context());
  plant.SetPositions(&pc, hand, settings.initial_q);
  plant.SetPositions(&pc, cube, settings.initial_cube);
  plant.get_actuation_input_port(hand).FixValue(&pc, VectorXd::Zero(20));
  sim.Initialize();
  if (vis) vis->StartRecording(false);
  const auto cube_id =
      plant.GetCollisionGeometriesForBody(plant.GetBodyByName("cube", cube))[0];
  const auto& inspector = sg.model_inspector();
  std::ofstream states(FLAGS_prefix + "_states.csv"),
      contacts(FLAGS_prefix + "_contacts.csv"),
      plans(FLAGS_prefix + "_plans.csv");
  DRAKE_THROW_UNLESS(states.good() && contacts.good() && plans.good());
  states << std::setprecision(12);
  states << "time,roll_deg,pitch_deg,yaw_deg,goal_error_deg,x,y,z,qw,qx,qy,qz";
  for (int j = 0; j < 20; ++j) states << ",q" << j;
  for (int j = 0; j < 20; ++j) states << ",v" << j;
  for (const auto& f : kFingerNames) states << ",force_" << f;
  states << '\n';
  contacts << "time,finger,body,force_N,fx,fy,fz,taux,px,py,pz,cube_local_x,"
              "cube_local_y,cube_local_z\n";
  plans << "time,predicted_roll_deg,predicted_x,predicted_y,predicted_z,solve_"
           "seconds,accepted";
  for (int j = 0; j < 20; ++j) plans << ",next_q" << j;
  for (int j = 0; j < 20; ++j) plans << ",torque" << j;
  for (int j = 0; j < 6; ++j) plans << ",lambda_group" << j;
  plans << '\n';
  const Eigen::Quaterniond target(
      Eigen::AngleAxisd(FLAGS_roll * M_PI / 180, Vector3d::UnitX()));
  const Eigen::Vector4d target_q(target.w(), target.x(), target.y(),
                                 target.z());
  VectorXd goal = VectorXd::Zero(53), reaction = VectorXd::Zero(20);
  goal.head(20) = settings.initial_q;
  goal.segment<4>(20) = target_q;
  goal.segment<3>(24) = settings.initial_cube.tail<3>();
  double max_progress = 0, min_error = 180, max_speed_ratio = 0, min_margin = 1,
         max_displacement = 0;
  double final_progress = 0, final_error = 180, solve_seconds = 0;
  int samples = 0, coordinated = 0, solves = 0, accepted = 0;
  VectorXd loaded = VectorXd::Zero(5), impulses = VectorXd::Zero(5),
           peaks = VectorXd::Zero(5);
  const auto speed_limits = plant.GetVelocityUpperLimits().head(20).eval();
  const double servo_dt = 1 / settings.osc.controller_frequency;
  const int substeps = std::llround(servo_dt / settings.sim.dt);
  const int mpc_steps = std::llround(
      settings.controller.sampling_c3_options.planning_dt_pose / servo_dt);
  DRAKE_THROW_UNLESS(substeps > 0 && mpc_steps > 0);
  bool fell = false;
  for (int step = 0; step <= std::llround((FLAGS_duration + .5) / servo_dt);
       ++step) {
    const double t = step * servo_dt;
    const auto q = plant.GetPositions(pc, hand),
               v = plant.GetVelocities(pc, hand);
    VectorXd object(13);
    object << plant.GetPositions(pc, cube), plant.GetVelocities(pc, cube);
    object.head<4>().normalize();
    const drake::math::RollPitchYawd rpy(
        Eigen::Quaterniond(object[0], object[1], object[2], object[3]));
    const double roll = rpy.roll_angle() * 180 / M_PI;
    final_progress = -roll;
    final_error = QuaternionError(target_q, object.head<4>()) * 180 / M_PI;
    if (t < .5) {
      osc.SetReference(Eigen::Vector2d(t, t + .25),
                       settings.initial_q.replicate(1, 2),
                       MatrixXd::Zero(20, 2));
    } else if (step % mpc_steps == 0) {
      const auto start = std::chrono::steady_clock::now();
      planner.Update(JointState(q, v, object), VectorXd::Zero(20), goal, goal,
                     false, t, true);
      const double elapsed = std::chrono::duration<double>(
                                 std::chrono::steady_clock::now() - start)
                                 .count();
      solve_seconds += elapsed;
      ++solves;
      const auto& message =
          planner.controller()
              .get_output_port_traj_execute_actor()
              .Eval<dairlib::lcmt_timestamped_saved_traj>(planner.context());
      const bool ok = osc.SetTrajectory(message);
      accepted += ok;
      const auto& solution =
          planner.controller()
              .get_output_port_c3_solution_curr_plan()
              .Eval<c3::systems::C3Output::C3Solution>(planner.context());
      if (solution.x_sol_.cols()) {
        const auto x = solution.x_sol_.col(solution.x_sol_.cols() - 1).eval();
        const drake::math::RollPitchYawd prediction(
            Eigen::Quaterniond(x[20], x[21], x[22], x[23]));
        plans << t << ',' << prediction.roll_angle() * 180 / M_PI << ','
              << x[24] << ',' << x[25] << ',' << x[26] << ',' << elapsed << ','
              << ok;
        for (int j = 0; j < 20; ++j) plans << ',' << solution.x_sol_(j, 1);
        for (int j = 0; j < 20; ++j) plans << ',' << solution.u_sol_(j, 0);
        for (int j = 0; j < 6; ++j)
          plans
              << ','
              << solution.lambda_sol_.block(j * 8, 0, j == 5 ? 12 : 8, 1).sum();
        plans << '\n';


        for (int i = 0; i < solution.x_sol_.cols(); i++) {
          std::cout << "c3 x" << i << " " << solution.x_sol_.col(i).eval().segment(20, 7) << std::endl;
        }
        std::cout << std::endl;

      }

      if (step % std::llround(.5 / servo_dt) == 0)
        std::cout << "t " << t - .5 << " roll " << roll << " error "
                  << final_error << " xyz " << object.segment<3>(4).transpose()
                  << std::endl;
    }
    if (t >= .5) {
      max_progress = std::max(max_progress, -roll);
      min_error = std::min(min_error, final_error);
      min_margin = std::min({min_margin, (q - osc.model.lower).minCoeff(),
                             (osc.model.upper - q).minCoeff()});
      max_speed_ratio = std::max(
          max_speed_ratio, v.cwiseAbs().cwiseQuotient(speed_limits).maxCoeff());
      max_displacement = std::max(
          max_displacement,
          (object.segment<3>(4) - settings.initial_cube.tail<3>()).norm());
    }
    if (step % 2 == 0) {
      VectorXd forces = VectorXd::Zero(5);
      const auto& result =
          plant.get_contact_results_output_port()
              .Eval<drake::multibody::ContactResults<double>>(pc);
      for (int i = 0; i < result.num_point_pair_contacts(); ++i) {
        const auto& info = result.point_pair_contact_info(i);
        const auto a = info.point_pair().id_A, b = info.point_pair().id_B;
        if (a != cube_id && b != cube_id) continue;
        const auto other = a == cube_id ? b : a;
        const auto* body =
            plant.GetBodyFromFrameId(inspector.GetFrameId(other));
        int f = -1;
        for (int j = 0; j < 5; ++j)
          if (body->name().find("r_" + kFingerNames[j] + "_") == 0) f = j;
        if (f < 0) continue;
        const Vector3d force = (b == cube_id ? 1 : -1) * info.contact_force();
        forces[f] += force.norm();
        const Vector3d point = info.contact_point();
        const Vector3d local =
            plant.EvalBodyPoseInWorld(pc, plant.GetBodyByName("cube", cube))
                .inverse() *
            point;
        contacts << t << ',' << f << ',' << body->name() << ',' << force.norm()
                 << ',' << force.x() << ',' << force.y() << ',' << force.z()
                 << ',' << (point - object.segment<3>(4)).cross(force).x()
                 << ',' << point.x() << ',' << point.y() << ',' << point.z()
                 << ',' << local.x() << ',' << local.y() << ',' << local.z()
                 << '\n';
      }
      if (t >= .5) {
        ++samples;
        coordinated += (forces.array() > .05).count() >= 3;
        loaded += (forces.array() > .05).cast<double>().matrix();
        impulses += .01 * forces;
        peaks = peaks.cwiseMax(forces);
      }
      states << t << ',' << roll << ',' << rpy.pitch_angle() * 180 / M_PI << ','
             << rpy.yaw_angle() * 180 / M_PI << ',' << final_error;
      for (int j = 4; j < 7; ++j) states << ',' << object[j];
      for (int j = 0; j < 4; ++j) states << ',' << object[j];
      for (double value : q) states << ',' << value;
      for (double value : v) states << ',' << value;
      for (double value : forces) states << ',' << value;
      states << '\n';
    }
    fell =
        object[6] < settings.geometry.palm_top - .01 ||
        (object.segment<3>(4) - settings.initial_cube.tail<3>()).norm() > .12;
    if (fell) break;
    osc.SetMeasuredTorques(reaction, t);
    const auto torque = osc.Compute(q, v, object, t);
    DRAKE_THROW_UNLESS(torque.allFinite());
    plant.get_actuation_input_port(hand).FixValue(&pc, torque);
    reaction.setZero();
    for (int sub = 1; sub <= substeps; ++sub) {
      sim.AdvanceTo(t + sub * settings.sim.dt);
      reaction +=
          plant.get_generalized_contact_forces_output_port(hand).Eval(pc) /
          substeps;
    }
  }
  if (vis) {
    vis->StopRecording();
    vis->PublishRecording();
    if (!FLAGS_html.empty()) {
      std::ofstream html(FLAGS_html);
      html << meshcat->StaticHtml();
    }
  }
  std::ofstream summary(FLAGS_prefix + "_summary.json");
  summary << std::setprecision(10)
          << "{\n  \"final_progress_degrees\": " << final_progress
          << ",\n  \"max_progress_degrees\": " << max_progress
          << ",\n  \"final_orientation_error_degrees\": " << final_error
          << ",\n  \"min_orientation_error_degrees\": " << min_error
          << ",\n  \"fell\": " << (fell ? "true" : "false")
          << ",\n  \"max_speed_ratio\": " << max_speed_ratio
          << ",\n  \"min_joint_margin\": " << min_margin
          << ",\n  \"max_center_displacement_m\": " << max_displacement
          << ",\n  \"solves\": " << solves
          << ",\n  \"accepted_plans\": " << accepted
          << ",\n  \"mean_solve_seconds\": "
          << solve_seconds / std::max(1, solves)
          << ",\n  \"osc_failures\": " << osc.failures()
          << ",\n  \"rejected_reference_steps\": " << osc.rejected_plans()
          << ",\n  \"three_finger_contact_fraction\": "
          << double(coordinated) / std::max(1, samples);
  for (const auto& item : std::vector<std::pair<std::string, VectorXd>>{
           {"loaded_fraction", loaded / std::max(1, samples)},
           {"impulse_Ns", impulses},
           {"peak_force_N", peaks}}) {
    summary << ",\n  \"" << item.first << "\": [";
    for (int j = 0; j < 5; ++j) summary << (j ? ", " : "") << item.second[j];
    summary << ']';
  }
  summary << "\n}\n";
  std::cout << "final roll progress " << final_progress
            << " degrees, orientation error " << final_error << std::endl;
  return fell ? 2 : 0;
}
