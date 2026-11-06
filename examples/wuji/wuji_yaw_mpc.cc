#include <chrono>
#include <fstream>
#include <iostream>

#include <gflags/gflags.h>

#include "examples/wuji/wuji_reduced_model.h"
#include "examples/wuji/wuji_reduced_diagnostics.h"

#include "drake/geometry/collision_filter_declaration.h"
#include "drake/geometry/meshcat_visualizer.h"
#include "drake/math/roll_pitch_yaw.h"
#include "drake/multibody/parsing/parser.h"
#include "drake/systems/analysis/simulator.h"
#include "drake/systems/framework/diagram_builder.h"

DEFINE_string(hand, "right", "Hand side");
DEFINE_double(duration, 8., "MPC simulated duration");
DEFINE_double(yaw, -30., "Signed yaw target in degrees");
DEFINE_double(stiffness, 4., "Joint stiffness N m/rad");
DEFINE_double(mass_scale, 1., "Object mass scaling in planner");
DEFINE_double(contact_weight, 1., "C3 contact consensus weight");
DEFINE_double(orientation_weight, 100000., "Orientation cost");
DEFINE_double(input_weight, 1., "Position command cost");
DEFINE_double(position_weight, 100., "Cube position cost");
DEFINE_double(palm_friction, .7, "Planning palm friction");
DEFINE_double(command_step, .03, "Maximum local joint command step");
DEFINE_double(rho_scale, 1.2, "C3 rho growth");
DEFINE_int32(iterations, 3, "ADMM iterations");
DEFINE_int32(horizon, 5, "MPC stages");
DEFINE_string(csv, "/tmp/wuji_yaw.csv", "Measured trajectory");
DEFINE_bool(polish, false, "Enforce C3 contact modes in a final convex solve");
DEFINE_bool(urdf_surface_linearization, true,
            "Calibrate planner contacts to the URDF surface");
DEFINE_bool(grasp, true,
            "Use the CAD-calibrated, yaw-independent starting grasp");
DEFINE_string(
    initial_joints_file, "",
    "Override the initial joint configuration for contact calibration");
DEFINE_string(options, "examples/wuji/controller_profiles/reduced_c3.yaml",
              "Reduced-model MPC options");
DEFINE_string(html, "", "Optional standalone Meshcat animation output");
DEFINE_bool(meshcat, false, "Open Meshcat visualization");
DEFINE_bool(
    show_planning_contacts, false,
    "Show illustration-only fitted controller spheres over URDF physics");
DEFINE_double(min_progress, 10.,
              "Required signed measured yaw progress in degrees (0 disables)");
DEFINE_double(hold_duration, .25, "Hold final finger commands after MPC");
DEFINE_double(servo_period, .001, "Joint servo sampling period (seconds)");
DEFINE_double(servo_damping_ratio, 2., "Joint servo damping ratio");
DEFINE_double(servo_speed_fraction, .25,
              "Fraction of hardware speed reserved for servo motion");
DEFINE_string(contact_csv, "",
              "Optional measured finger/cube contact audit CSV");
DEFINE_string(diagnostics_prefix, "",
              "Optional prefix for plan/contact/cost/physics audit CSV files");
DEFINE_bool(disable_finger_cube_contacts, false,
            "Diagnostic control: disable physical finger/cube collisions only");

int main(int argc, char** argv) {
  gflags::ParseCommandLineFlags(&argc, &argv, true);
  using namespace dairlib::wuji;
  const double yaw_degrees =
      gflags::GetCommandLineFlagInfoOrDie("yaw").is_default &&
              FLAGS_hand == "left"
          ? -FLAGS_yaw
          : FLAGS_yaw;
  auto settings =
      FLAGS_grasp
          ? ReducedSettings(FLAGS_hand)
          : OptunaSettings(
                FLAGS_hand,
                Load<OptunaScenario>("examples/wuji/optuna_scenario.yaml"));
  auto options = Load<ReducedOptions>(FLAGS_options);
  if (!FLAGS_initial_joints_file.empty())
    settings.initial_q =
        Load<ReducedGrasp>(FLAGS_initial_joints_file).joint_positions;
#define WUJI_OVERRIDE(name)                                   \
  if (!gflags::GetCommandLineFlagInfoOrDie(#name).is_default) \
  options.name = FLAGS_##name
  WUJI_OVERRIDE(stiffness);
  WUJI_OVERRIDE(mass_scale);
  WUJI_OVERRIDE(contact_weight);
  WUJI_OVERRIDE(orientation_weight);
  WUJI_OVERRIDE(input_weight);
  WUJI_OVERRIDE(position_weight);
  WUJI_OVERRIDE(command_step);
  WUJI_OVERRIDE(iterations);
  WUJI_OVERRIDE(rho_scale);
  WUJI_OVERRIDE(horizon);
  WUJI_OVERRIDE(polish);
  WUJI_OVERRIDE(urdf_surface_linearization);
  WUJI_OVERRIDE(palm_friction);
  WUJI_OVERRIDE(servo_speed_fraction);
  WUJI_OVERRIDE(servo_damping_ratio);
#undef WUJI_OVERRIDE
  DRAKE_THROW_UNLESS(FLAGS_duration > 0 && FLAGS_hold_duration >= 0 &&
                     FLAGS_min_progress >= 0 && std::abs(yaw_degrees) <= 180);
  WujiReducedModel planner(settings, options);
  if (!FLAGS_diagnostics_prefix.empty()) planner.EnableAudit();
  drake::systems::DiagramBuilder<double> builder;
  auto [plant, sg] =
      drake::multibody::AddMultibodyPlantSceneGraph(&builder, .001);
  const auto hand = AddHand(&plant, &sg, FLAGS_hand, "", false);
  const auto cube = drake::multibody::Parser(&plant).AddModels(
      settings.sim.object_models[0])[0];
  if (FLAGS_show_planning_contacts)
    AddPlanningContactIllustrations(&plant, hand, FLAGS_hand);
  if (FLAGS_disable_finger_cube_contacts) {
    for (auto bi : plant.GetBodyIndices(hand)) {
      const auto& body = plant.get_body(bi);
      bool finger = false;
      for (const auto& name : kFingerNames)
        finger |=
            body.name().find(FLAGS_hand.substr(0, 1) + "_" + name + "_") == 0;
      if (!finger) continue;
      for (auto id : plant.GetCollisionGeometriesForBody(body))
        sg.collision_filter_manager().Apply(
            drake::geometry::CollisionFilterDeclaration().ExcludeBetween(
                drake::geometry::GeometrySet(id),
                drake::geometry::GeometrySet(
                    plant.GetCollisionGeometriesForBody(
                        plant.GetBodyByName("cube", cube)))));
    }
  }
  plant.Finalize();
  std::shared_ptr<drake::geometry::Meshcat> meshcat;
  drake::geometry::MeshcatVisualizer<double>* visualizer = nullptr;
  if (FLAGS_meshcat || !FLAGS_html.empty()) {
    drake::geometry::MeshcatParams mp;
    mp.port = 0;
    meshcat = std::make_shared<drake::geometry::Meshcat>(mp);
    meshcat->SetCameraPose(Vector3d(.24, -.1, .25), Vector3d(0, .07, .04));
    drake::geometry::MeshcatVisualizerParams vp;
    vp.publish_period = .02;
    visualizer = &drake::geometry::MeshcatVisualizer<double>::AddToBuilder(
        &builder, sg, meshcat, vp);
    std::cout << meshcat->web_url() << std::endl;
  }
  auto diagram = builder.Build();
  drake::systems::Simulator<double> sim(*diagram);
  auto& pc = plant.GetMyMutableContextFromRoot(&sim.get_mutable_context());
  plant.SetPositions(&pc, hand, settings.initial_q);
  plant.SetPositions(&pc, cube, settings.initial_cube);
  plant.get_actuation_input_port(hand).FixValue(&pc, VectorXd::Zero(20));
  sim.Initialize();
  std::unique_ptr<ReducedDiagnostics> diagnostics;
  if (!FLAGS_diagnostics_prefix.empty())
    diagnostics = std::make_unique<ReducedDiagnostics>(
        FLAGS_diagnostics_prefix, settings, options, plant, hand, *diagram);
  if (visualizer) visualizer->StartRecording(false);
  VectorXd command = settings.initial_q;
  const char* test_tmp = std::getenv("TEST_TMPDIR");
  const std::string csv_path =
      test_tmp && gflags::GetCommandLineFlagInfoOrDie("csv").is_default
          ? std::string(test_tmp) + "/wuji_yaw.csv"
          : FLAGS_csv;
  std::ofstream csv(csv_path);
  DRAKE_THROW_UNLESS(csv.good());
  csv << "time,yaw,roll,pitch,x,y,z,residual";
  for (int j = 0; j < 20; ++j) csv << ",q" << j;
  csv << '\n';
  std::ofstream contact_csv;
  if (!FLAGS_contact_csv.empty()) {
    contact_csv.open(FLAGS_contact_csv);
    DRAKE_THROW_UNLESS(contact_csv.good());
    contact_csv << "time,finger,body,geometry,force_N,collision_gap_m,cad_hull_"
                   "gap_m,contact_depth_m,px,py,pz,fx_on_cube_N,fy_on_cube_N,"
                   "fz_on_cube_N,tauz_on_cube_Nm\n";
  }
  int measured_finger_contacts = 0;
  double max_contact_cad_gap = 0, max_loaded_collision_gap = -1;
  VectorXd goal;
  double yaw0 = 0, max_yaw = 0, max_motion = 0, min_margin = 1e9,
         max_speed_ratio = 0, max_tilt = 0, max_position_error = 0;
  double solve_seconds = 0, max_solve_seconds = 0;
  int solves = 0, polished = 0;
  VectorXd finger_motion = VectorXd::Zero(5), peak_force = VectorXd::Zero(5);
  const auto velocity_limit = plant.GetVelocityUpperLimits().head(20).eval();
  const int planning_steps = std::llround(options.dt / .001);
  const int servo_steps = std::llround(FLAGS_servo_period / .001);
  DRAKE_THROW_UNLESS(servo_steps >= 1 &&
                     std::abs(servo_steps * .001 - FLAGS_servo_period) < 1e-9);
  DRAKE_THROW_UNLESS(std::abs(planning_steps * .001 - options.dt) < 1e-9);
  for (int k = 0;
       k < static_cast<int>((FLAGS_duration + .5 + FLAGS_hold_duration) / .001);
       ++k) {
    const double t = k * .001;
    const VectorXd q = plant.GetPositions(pc), v = plant.GetVelocities(pc);
    if (diagnostics && k == 500 + std::llround(FLAGS_duration / .001))
      diagnostics->Observe(t, q);
    const drake::math::RollPitchYawd rpy(
        Eigen::Quaterniond(q[20], q[21], q[22], q[23]));
    DRAKE_THROW_UNLESS(q.allFinite() && v.allFinite());
    min_margin =
        std::min({min_margin, (q.head(20) - planner.lower()).minCoeff(),
                  (planner.upper() - q.head(20)).minCoeff()});
    max_speed_ratio = std::max(
        max_speed_ratio,
        v.head(20).cwiseAbs().cwiseQuotient(velocity_limit).maxCoeff());
    max_tilt =
        std::max(max_tilt, std::hypot(rpy.roll_angle(), rpy.pitch_angle()));
    if (k == 500) {
      goal = q;
      yaw0 = rpy.yaw_angle();
      goal.segment<4>(20) =
          YawGoal(q.segment<4>(20), yaw_degrees * M_PI / 180.);
    }
    if (k >= 500 && t < .5 + FLAGS_duration - 1e-9 &&
        (k - 500) % planning_steps == 0) {
      const auto start = std::chrono::steady_clock::now();
      command = planner.Plan(q, goal);
      if (diagnostics)
        diagnostics->Record(t, planner, q, v, sim.get_context());
      const double elapsed = std::chrono::duration<double>(
                                 std::chrono::steady_clock::now() - start)
                                 .count();
      solve_seconds += elapsed;
      max_solve_seconds = std::max(max_solve_seconds, elapsed);
      ++solves;
      polished += planner.polished();
      max_yaw = std::max(max_yaw, rpy.yaw_angle() - yaw0);
      max_motion = std::max(
          max_motion, (q.head(20) - settings.initial_q).cwiseAbs().maxCoeff());
      if (k % 500 == 0)
        std::cout << "t " << t << " yaw_deg "
                  << (rpy.yaw_angle() - yaw0) * 180 / M_PI << " xyz "
                  << q.tail(3).transpose() << " residual " << planner.residual()
                  << " polished " << planner.polished() << std::endl;
    }
    if (k >= 500 && k % 10 == 0) {
      max_position_error =
          std::max(max_position_error,
                   (q.tail(3) - settings.initial_cube.tail(3)).norm());
      const auto forces = FingerContactForces(plant, pc, hand, FLAGS_hand);
      if (contact_csv.is_open()) {
        const auto& contacts =
            plant.get_contact_results_output_port()
                .Eval<drake::multibody::ContactResults<double>>(pc);
        const auto& query = sg.get_query_output_port()
                                .Eval<drake::geometry::QueryObject<double>>(
                                    sg.GetMyContextFromRoot(sim.get_context()));
        const auto cube_id = plant.GetCollisionGeometriesForBody(
            plant.GetBodyByName("cube", cube))[0];
        const auto& inspector = query.inspector();
        for (int ci = 0; ci < contacts.num_point_pair_contacts(); ++ci) {
          const auto& contact = contacts.point_pair_contact_info(ci);
          const auto a = contact.point_pair().id_A,
                     b = contact.point_pair().id_B;
          if (a != cube_id && b != cube_id) continue;
          const auto id = a == cube_id ? b : a;
          const auto* body = plant.GetBodyFromFrameId(inspector.GetFrameId(id));
          int finger = -1;
          for (int f = 0; f < 5; ++f)
            if (body->name().find(FLAGS_hand.substr(0, 1) + "_" +
                                  kFingerNames[f] + "_") == 0)
              finger = f;
          if (contact.contact_force().norm() < 1e-5) continue;
          const double gap =
              query.ComputeSignedDistancePairClosestPoints(id, cube_id)
                  .distance;
          double cad_gap = std::numeric_limits<double>::infinity();
          // Tip frames may have no mesh. Compare all CAD links of this finger.
          const std::string prefix = finger < 0 ? body->name() :
              FLAGS_hand.substr(0, 1) + "_" + kFingerNames[finger] + "_";
          for (auto bi : plant.GetBodyIndices(hand)) {
            const auto& cad_body = plant.get_body(bi);
            if (cad_body.name().find(prefix) != 0) continue;
            for (auto geometry : plant.GetCollisionGeometriesForBody(cad_body))
              if (dynamic_cast<const drake::geometry::Mesh*>(
                      &inspector.GetShape(geometry)))
                cad_gap = std::min(cad_gap,
                                   query
                                       .ComputeSignedDistancePairClosestPoints(
                                           geometry, cube_id)
                                       .distance);
          }
          DRAKE_THROW_UNLESS(std::isfinite(cad_gap));
          if (finger >= 0) ++measured_finger_contacts;
          max_contact_cad_gap = std::max(max_contact_cad_gap, cad_gap);
          max_loaded_collision_gap = std::max(max_loaded_collision_gap, gap);
          const Vector3d point = contact.contact_point();
          const Vector3d force = (b == cube_id ? 1 : -1) * contact.contact_force();
          const double torque_z = (point - q.tail<3>()).cross(force).z();
          contact_csv << t << ',' << finger << ',' << body->name() << ','
                      << inspector.GetName(id) << ','
                      << contact.contact_force().norm() << ',' << gap << ','
                      << cad_gap << ',' << contact.point_pair().depth << ','
                      << point.x() << ',' << point.y() << ',' << point.z() << ','
                      << force.x() << ',' << force.y() << ',' << force.z()
                      << ',' << torque_z << '\n';
        }
      }
      for (int f = 0; f < 5; ++f) {
        finger_motion[f] = std::max(
            finger_motion[f],
            (q.segment<4>(4 * f) - settings.initial_q.segment<4>(4 * f))
                .cwiseAbs()
                .maxCoeff());
        peak_force[f] =
            std::max(peak_force[f], forces.segment<3>(3 * f).norm());
      }
      csv << t << ',' << rpy.yaw_angle() << ',' << rpy.roll_angle() << ','
          << rpy.pitch_angle() << ',' << q[24] << ',' << q[25] << ',' << q[26]
          << ',' << planner.residual();
      for (int j = 0; j < 20; ++j) csv << ',' << q[j];
      csv << '\n';
      if (q[26] < settings.geometry.palm_top - kCubeSize / 2) {
        std::cout << "FELL" << std::endl;
        return 2;
      }
    }
    if (k % servo_steps == 0)
      plant.get_actuation_input_port(hand).FixValue(
          &pc, planner.Servo(q, v, command, FLAGS_servo_period));
    sim.AdvanceTo(t + .001);
  }
  const auto q = plant.GetPositions(pc);
  const drake::math::RollPitchYawd rpy(
      Eigen::Quaterniond(q[20], q[21], q[22], q[23]));
  if (visualizer) {
    visualizer->StopRecording();
    visualizer->PublishRecording();
    if (!FLAGS_html.empty()) {
      std::ofstream html(FLAGS_html);
      html << meshcat->StaticHtml();
      DRAKE_THROW_UNLESS(html.good());
    }
  }
  const double progress = (rpy.yaw_angle() - yaw0) * 180 / M_PI;
  std::cout << "RESULT yaw_progress_deg "
            << (rpy.yaw_angle() - yaw0) * 180 / M_PI << " max_yaw_deg "
            << max_yaw * 180 / M_PI << " max_joint_motion " << max_motion
            << " min_joint_margin_rad " << min_margin
            << " max_hardware_speed_ratio " << max_speed_ratio
            << " max_tilt_deg " << max_tilt * 180 / M_PI
            << " max_position_error_m " << max_position_error
            << " mean_solve_seconds " << solve_seconds / solves
            << " max_solve_seconds " << max_solve_seconds << " polished "
            << polished << '/' << solves << " final_error_deg "
            << QuaternionError(goal.segment<4>(20), q.segment<4>(20)) * 180 /
                   M_PI
            << " finger_motion_rad " << finger_motion.transpose()
            << " peak_force_N " << peak_force.transpose() << std::endl;
  if (contact_csv.is_open())
    std::cout << "CONTACT_AUDIT loaded_contacts " << measured_finger_contacts
              << " max_loaded_collision_gap_m " << max_loaded_collision_gap
              << " max_contact_cad_hull_gap_m " << max_contact_cad_gap
              << std::endl;
  const bool useful =
      FLAGS_min_progress == 0 ||
      std::copysign(1., yaw_degrees) * progress >= FLAGS_min_progress;
  return useful && min_margin >= -.001 && max_speed_ratio <= 1.001 &&
                 max_tilt < .15 && max_position_error < .025
             ? 0
             : 3;
}
