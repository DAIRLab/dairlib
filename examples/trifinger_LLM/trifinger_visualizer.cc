#include <algorithm>
#include <chrono>

#include <gflags/gflags.h>

#include "dairlib/lcmt_c3_state.hpp"
#include "dairlib/lcmt_sampling_c3_debug.hpp"
#include "dairlib/lcmt_timestamped_saved_traj.hpp"
#include "examples/trifinger_LLM/trifinger_utils.h"
#include "lcm/lcm_trajectory.h"
#include "systems/robot_lcm_systems.h"

#include "drake/geometry/meshcat_visualizer.h"
#include "drake/lcm/drake_lcm.h"
#include "drake/systems/framework/diagram_builder.h"

DEFINE_string(controller_parameters, "", "Override task controller YAML");
DEFINE_string(task, "yaw_180", "Trifinger task: yaw_180, pivot, jack or anything");
DEFINE_string(lcm_url, "udpm://239.255.76.67:7667?ttl=0", "LCM URL");
namespace dairlib::trifinger_llm {
int Main(int argc, char** argv) {
  gflags::ParseCommandLineFlags(&argc, &argv, true);
  const Settings settings(FLAGS_controller_parameters, FLAGS_task);
  const auto vis = Load<VisParams>(settings.controller.vis_params_file);
  drake::systems::DiagramBuilder<double> builder;
  auto [plant, scene] =
      drake::multibody::AddMultibodyPlantSceneGraph(&builder, 0.0);
  const auto robot = AddRobot(&plant, &scene, vis.ee_vis_model);
  const auto cube =
      AddCubeAndGround(&plant, false, vis.object_vis_models.at(0));
  plant.Finalize();
  auto meshcat = std::make_shared<drake::geometry::Meshcat>();
  meshcat->SetCameraPose(vis.camera_pose, vis.camera_target);
  // As in sampling_c3's C3 target drawer: a translucent triad for the LLM
  // subgoal, and solid triads for the final goal and the object's measured
  // pose. cube.sdf draws its own axes, so only the jack and generated objects
  // need the latter.
  const bool object_triad = !plant.HasBodyNamed("cube");
  const bool jack = plant.HasBodyNamed("capsule_1");
  std::vector<std::pair<std::string, double>> triads{{"subgoal", .3},
                                                     {"final_goal", 1.}};
  if (object_triad) triads.emplace_back("object", 1.);
  const drake::geometry::Cylinder triad_axis(0.005, 0.1);
  const std::array<drake::math::RigidTransformd, 3> triad_axis_transforms{
      drake::math::RigidTransformd(
          Eigen::AngleAxisd(.5 * M_PI, Vector3d::UnitY()),
          Vector3d(.05, 0, 0)),
      drake::math::RigidTransformd(
          Eigen::AngleAxisd(.5 * M_PI, Vector3d::UnitX()),
          Vector3d(0, .05, 0)),
      drake::math::RigidTransformd(
          Eigen::AngleAxisd(.5 * M_PI, Vector3d::UnitZ()),
          Vector3d(0, 0, .05))};
  for (const auto& [triad, alpha] : triads) {
    for (int axis = 0; axis < 3; ++axis) {
      const std::string path = triad + "/" + "xyz"[axis];
      meshcat->SetObject(path, triad_axis,
                         drake::geometry::Rgba(axis == 0, axis == 1, axis == 2,
                                               alpha));
      meshcat->SetTransform(path, triad_axis_transforms[axis]);
    }
    meshcat->SetProperty(triad, "visible", false);
  }
  drake::geometry::MeshcatVisualizerParams vp;
  vp.prefix = "trifinger";
  vp.publish_period = 1 / vis.visualizer_publish_rate;
  drake::geometry::MeshcatVisualizer<double>::AddToBuilder(&builder, scene,
                                                           meshcat, vp);
  meshcat->SetProperty(vp.prefix, "visible", vis.visualize_c3_state);
  using drake::geometry::Rgba;
  const auto color = [](const VectorXd& rgb, const Rgba& fallback) {
    return rgb.size() == 3 ? Rgba(rgb[0], rgb[1], rgb[2]) : fallback;
  };
  if (vis.visualize_c3_workspace)
    for (int i = 0; i < 3; ++i) {
      const Vector3d size = (settings.upper - settings.lower).segment<3>(3 * i);
      const Vector3d center =
          (.5 * (settings.upper + settings.lower)).segment<3>(3 * i);
      const std::string path = "workspace/" + kTips[i];
      meshcat->SetObject(path, drake::geometry::Box(size),
                         Rgba(.2, .5, 1, .12));
      meshcat->SetTransform(path, drake::math::RigidTransformd(center));
    }
  auto diagram = builder.Build();
  auto context = diagram->CreateDefaultContext();
  auto& pc = plant.GetMyMutableContextFromRoot(context.get());
  plant.SetPositions(&pc, robot, settings.sim.q_init_franka);
  plant.SetPositions(&pc, cube, settings.sim.q_init_objects.at(0));
  RobotModel model;
  systems::RobotOutputReceiver receiver(model.plant);
  auto rc = receiver.CreateDefaultContext();
  drake::lcm::DrakeLcm bus(FLAGS_lcm_url);
  drake::lcm::Subscriber<lcmt_robot_output> joints(
      &bus, settings.channels.franka_state_channel);
  drake::lcm::Subscriber<lcmt_object_state> object(
      &bus, settings.channels.object_state_channels.at(0));
  drake::lcm::Subscriber<lcmt_c3_state> sample(&bus,
                                               settings.channels.LLM_sample);
  drake::lcm::Subscriber<lcmt_c3_state> subgoal(
      &bus, settings.channels.LLM_subgoal);
  drake::lcm::Subscriber<lcmt_c3_state> final_goal(
      &bus, settings.channels.c3_final_target_state_channel);
  // trifinger_manual_start's slider fingertips, hidden once they go stale.
  drake::lcm::Subscriber<lcmt_c3_state> preview(&bus, kManualPreviewChannel);
  int64_t preview_count = 0;
  auto preview_received = std::chrono::steady_clock::time_point::min();
  drake::lcm::Subscriber<lcmt_sampling_c3_debug> mode(
      &bus, settings.channels.sampling_c3_debug_channel);
  drake::lcm::Subscriber<lcmt_timestamped_saved_traj> plan(
      &bus, settings.channels.tracking_trajectory_actor_channel);
  drake::lcm::Subscriber<lcmt_timestamped_saved_traj> c3_plan(
      &bus, settings.channels.c3_actor_curr_plan_channel);
  // As in the Wuji visualizer, C3's fingertip plan is drawn as fingertip-size
  // orange spheres fading along the horizon.
  int64_t c3_plan_count = 0;
  int c3_plan_knots = 0;  // Knots with spheres drawn so far.
  double c3_plan_time = -1;
  bool c3_plan_visible = false;
  int64_t last_plan = 0;
  int64_t sample_count_at_reset = 0, mode_count_at_reset = 0;
  int64_t subgoal_count_at_reset = 0, final_goal_count_at_reset = 0;
  // Shows a pose from an object state's quaternion and position, if valid.
  const auto show_pose = [&](const std::string& path,
                             const std::vector<float>& state) {
    if ((state.size() != 16 && state.size() != 31) ||
        !Eigen::Map<const Eigen::VectorXf>(state.data(), state.size())
             .allFinite())
      return;
    Eigen::Quaterniond orientation(state[9], state[10], state[11], state[12]);
    if (orientation.norm() <= 1e-8) return;
    orientation.normalize();
    const Vector3d origin(state[13], state[14], state[15]);
    meshcat->SetTransform(path,
                          drake::math::RigidTransformd(orientation, origin));
    meshcat->SetProperty(path, "visible", true);
  };
  double last_time = -1;
  auto last_publish = std::chrono::steady_clock::now() - std::chrono::seconds(1);
  while (true) {
    bus.HandleSubscriptions(30);
    if (!joints.count()) continue;
    const double time = joints.message().utime * 1e-6;
    const bool reset = time < last_time;
    const auto now = std::chrono::steady_clock::now();
    // The visualizer stays alive across procman experiment restarts. Rate
    // limit by wall time so a new simulation clock never waits for the old
    // experiment's timestamp to catch up.
    if (!reset && std::chrono::duration<double>(now - last_publish).count() <
                      1 / vis.visualizer_publish_rate)
      continue;
    if (reset) {
      sample_count_at_reset = sample.count();
      mode_count_at_reset = mode.count();
      subgoal_count_at_reset = subgoal.count();
      final_goal_count_at_reset = final_goal.count();
      last_plan = plan.count();
      meshcat->Delete("execution");
      meshcat->Delete("c3_plan");
      c3_plan_count = c3_plan.count();
      c3_plan_knots = 0;
      c3_plan_time = -1;
      c3_plan_visible = false;
      for (const auto& tip : kTips)
        meshcat->SetProperty("samples/" + tip, "visible", false);
      meshcat->SetProperty("subgoal", "visible", false);
      meshcat->SetProperty("final_goal", "visible", false);
      plant.SetPositions(&pc, cube, settings.sim.q_init_objects.at(0));
    }
    receiver.get_input_port().FixValue(rc.get(), joints.message());
    plant.SetPositions(&pc, robot,
                       receiver.get_output_port()
                           .Eval<systems::OutputVector<double>>(*rc)
                           .GetPositions());
    if (object.message().position.size() == 7 &&
        std::abs(object.message().utime * 1e-6 - time) <= .05) {
      const Eigen::Map<const VectorXd> pose(object.message().position.data(), 7);
      plant.SetPositions(&pc, cube, pose);
      if (object_triad) {
        meshcat->SetTransform(
            "object", drake::math::RigidTransformd(
                          Eigen::Quaterniond(pose[0], pose[1], pose[2], pose[3])
                              .normalized(),
                          pose.tail<3>()));
        meshcat->SetProperty("object", "visible", true);
      }
    }
    context->SetTime(time);
    diagram->ForcedPublish(*context);
    if (vis.visualize_sample_locations) {
      const auto& points = sample.message().state;
      const bool valid =
          sample.count() > sample_count_at_reset && points.size() == 9 &&
          Eigen::Map<const Eigen::VectorXf>(points.data(), 9).allFinite() &&
          !Eigen::Map<const Eigen::VectorXf>(points.data(), 9).isZero();
      for (int i = 0; i < 3; ++i) {
        const std::string path = "samples/" + kTips[i];
        meshcat->SetProperty(path, "visible", valid);
        if (!valid) continue;
        meshcat->SetObject(path, drake::geometry::Sphere(.01),
                           color(vis.sample_color, Rgba(1, 1, 0)));
        const Vector3d point =
            Eigen::Map<const Eigen::Vector3f>(points.data() + 3 * i)
                .cast<double>();
        meshcat->SetTransform(path, drake::math::RigidTransformd(point));
      }
    }
    if (preview.count() != preview_count) {
      preview_count = preview.count();
      preview_received = now;
    }
    {
      const auto& points = preview.message().state;
      const bool c3_mode = mode.count() > mode_count_at_reset &&
                           mode.message().is_c3_mode;
      const bool valid =
          !c3_mode && points.size() == 9 &&
          std::chrono::duration<double>(now - preview_received).count() < 1 &&
          Eigen::Map<const Eigen::VectorXf>(points.data(), 9).allFinite();
      VectorXd pose = plant.GetPositions(pc, cube);
      for (int i = 0; i < 3; ++i) {
        const std::string path = "manual_preview/" + kTips[i];
        meshcat->SetProperty(path, "visible", valid);
        if (!valid) continue;
        const Vector3d point =
            Eigen::Map<const Eigen::Vector3f>(points.data() + 3 * i)
                .cast<double>();
        // Fingertip-size spheres: red when overlapping the jack, orange within
        // 5 mm of it, cyan otherwise.
        Rgba shade(0, .8, 1, .6);
        if (jack) {
          const double clearance = JackClearance(pose.head<7>(), point);
          if (clearance < 0) shade = Rgba(1, 0, 0, .8);
          else if (clearance < .005) shade = Rgba(1, .5, 0, .7);
        }
        meshcat->SetObject(path, drake::geometry::Sphere(.01), shade);
        meshcat->SetTransform(path, drake::math::RigidTransformd(point));
      }
    }
    if (subgoal.count() > subgoal_count_at_reset)
      show_pose("subgoal", subgoal.message().state);
    if (final_goal.count() > final_goal_count_at_reset)
      show_pose("final_goal", final_goal.message().state);
    if (vis.visualize_execution_plan && plan.count() != last_plan) {
      last_plan = plan.count();
      if (ValidTrajectoryMessage(plan.message().saved_traj, 9)) {
        const LcmTrajectory saved(plan.message().saved_traj);
        if (saved.HasTrajectory("end_effector_position_target")) {
          const auto& points =
              saved.GetTrajectory("end_effector_position_target").datapoints;
          for (int i = 0; i < 3; ++i)
            meshcat->SetLine("execution/" + kTips[i],
                             points.middleRows<3>(3 * i), 2,
                             color(vis.c3_curr_ee_color, Rgba(.8, .8, .8)));
        }
      }
    }
    if (vis.visualize_c3_plan_curr) {
      if (c3_plan.count() != c3_plan_count) {
        c3_plan_count = c3_plan.count();
        const LcmTrajectory saved(c3_plan.message().saved_traj);
        // The actor plan stacks the nine tip positions over their velocities.
        if (saved.HasTrajectory("end_effector_position_target")) {
          const MatrixXd& block =
              saved.GetTrajectory("end_effector_position_target").datapoints;
          if (block.rows() >= 9 && block.allFinite()) {
            const MatrixXd knots = block.topRows(9);
            c3_plan_time = c3_plan.message().utime * 1e-6;
            for (int k = 0; k < knots.cols(); ++k)
              for (int i = 0; i < 3; ++i) {
                const std::string path =
                    "c3_plan/knot" + std::to_string(k) + "/" + kTips[i];
                if (k >= c3_plan_knots)
                  meshcat->SetObject(
                      path, drake::geometry::Sphere(.01),
                      Rgba(1, .55, 0,
                           .7 - .45 * k / std::max<int>(1, knots.cols() - 1)));
                meshcat->SetTransform(
                    path, drake::math::RigidTransformd(
                              Vector3d(knots.block<3, 1>(3 * i, k))));
              }
            for (int k = knots.cols(); k < c3_plan_knots; ++k)
              meshcat->Delete("c3_plan/knot" + std::to_string(k));
            c3_plan_knots = knots.cols();
          }
        }
      }
      // Hide a plan C3 no longer refreshes (repositioning, PD playback).
      const bool fresh = c3_plan_time >= 0 && time - c3_plan_time < .3 &&
                         mode.count() > mode_count_at_reset &&
                         mode.message().is_c3_mode;
      if (fresh != c3_plan_visible) {
        c3_plan_visible = fresh;
        meshcat->SetProperty("c3_plan", "visible", fresh);
      }
    }
    last_time = time;
    last_publish = now;
  }
}
}  // namespace dairlib::trifinger_llm
int main(int argc, char** argv) {
  return dairlib::trifinger_llm::Main(argc, argv);
}
