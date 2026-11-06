#include <gflags/gflags.h>

#include <chrono>
#include <filesystem>
#include <map>
#include <set>
#include <sstream>

#include "examples/sampling_c3/parameter_headers/visualizer_params.h"
#include "examples/wuji/wuji_reduced_model.h"
#include "examples/wuji/wuji_utils.h"
#include "lcm/lcm_trajectory.h"
#include "systems/primitives/subvector_pass_through.h"
#include "systems/robot_lcm_systems.h"

#include "drake/common/yaml/yaml_io.h"
#include "drake/geometry/meshcat_visualizer.h"
#include "drake/lcm/drake_lcm.h"
#include "drake/lcm/lcm_messages.h"
#include "drake/multibody/parsing/parser.h"
#include "drake/systems/analysis/simulator.h"
#include "drake/systems/framework/diagram_builder.h"
#include "drake/systems/lcm/lcm_interface_system.h"
#include "drake/systems/lcm/lcm_subscriber_system.h"
#include "drake/systems/primitives/multiplexer.h"
#include "drake/systems/rendering/multibody_position_to_geometry_pose.h"

DEFINE_string(hand, "right", "left or right hand");
DEFINE_bool(reduced_model, false,
            "Use the reduced MPC initial configuration with URDF visuals");
DEFINE_bool(show_planning_contacts, false,
            "Overlay fitted controller spheres as illustrations, never collisions");
DEFINE_string(lcm_url, "udpm://239.255.76.67:7667?ttl=0", "LCM URL");
DEFINE_double(duration, std::numeric_limits<double>::infinity(),
              "Visualization wall-clock duration");
DEFINE_int32(meshcat_port, 0,
             "Meshcat port; 0 selects a free port, -1 uses the YAML port");
DEFINE_bool(show_llm_subgoal, true,
            "Draw the LLM's cube subgoal (LLM_subgoal) as a translucent cube "
            "with its axes (x red, y green, z blue)");
DEFINE_bool(show_c3_plan, true,
            "Draw C3's fingertip plan (the actor plan's knot positions, "
            "fingertip model) as spheres, fading along the horizon");
DEFINE_double(plan_sphere_radius, .007,
              "Radius of the C3 plan spheres (m): the fingertip model's tip "
              "spheres (fingertip_sphere_radius in the LLM limits file)");
DEFINE_string(tip_boxes_file, "examples/wuji/test/results/fingertip_llm_limits.json",
              "The fingertip controller's tip boxes (its --llm_limits_file), "
              "drawn per finger as translucent boxes and reloaded whenever "
              "the controller rewrites the file");
DEFINE_string(show_tip_boxes, "all",
              "Fingers whose tip box is shown at startup: all, none, or a comma "
              "list of thumb, index_finger, middle_finger, ring_finger, pinky. "
              "Meshcat's \"Tip box: <finger>\" buttons toggle each one");

namespace dairlib::wuji {
namespace {
// The part of the fingertip controller's LLM limits file (JSON, read as
// YAML) the visualizer draws: per finger, the world [lower, upper] of x, y, z.
struct TipBoxFile {
  std::map<std::string, std::map<std::string, std::vector<double>>> tip_boxes;
  template <typename Archive>
  void Serialize(Archive* a) {
    a->Visit(DRAKE_NVP(tip_boxes));
  }
};
}  // namespace

int DoMain(int argc, char** argv) {
  gflags::ParseCommandLineFlags(&argc, &argv, true);
  const auto settings =
      FLAGS_reduced_model ? ReducedSettings(FLAGS_hand) : Settings(FLAGS_hand);
  const auto vis =
      Load<SamplingC3VisualizerParams>(settings.controller.vis_params_file);
  DRAKE_THROW_UNLESS(
      !vis.visualize_c3_workspace && !vis.visualize_center_of_mass_plan_curr &&
      !vis.visualize_c3_forces_curr &&
      !vis.visualize_center_of_mass_plan_best &&
      !vis.visualize_c3_forces_best && !vis.visualize_is_c3_mode &&
      !vis.visualize_sample_locations && !vis.visualize_sample_buffer &&
      !vis.visualize_execution_plan && !vis.visualize_c3_plan_curr &&
      !vis.visualize_c3_plan_best);
  std::string hand_path = vis.ee_vis_model;
  const auto token = hand_path.find("{hand}");
  if (token != std::string::npos) hand_path.replace(token, 6, settings.hand);

  drake::lcm::DrakeLcm bus(FLAGS_lcm_url);
  drake::systems::DiagramBuilder<double> builder;
  auto* scene_graph = builder.AddSystem<SceneGraph>();
  Plant plant(0);
  const auto hand = AddHand(&plant, scene_graph, settings.hand, hand_path, false);
  const auto cube = drake::multibody::Parser(&plant)
                        .AddModels(vis.object_vis_models.at(0))
                        .at(0);
  if (FLAGS_show_planning_contacts)
    AddPlanningContactIllustrations(&plant, hand, settings.hand);
  plant.Finalize();
  auto* lcm = builder.AddSystem<drake::systems::lcm::LcmInterfaceSystem>(&bus);
  using drake::systems::lcm::LcmSubscriberSystem;
  auto* hand_sub =
      builder.AddSystem(LcmSubscriberSystem::Make<lcmt_robot_output>(
          settings.channels.wuji_state_channel, lcm));
  auto* cube_sub =
      builder.AddSystem(LcmSubscriberSystem::Make<lcmt_object_state>(
          settings.channels.object_state_channels.at(0), lcm));
  auto* hand_receiver =
      builder.AddSystem<systems::RobotOutputReceiver>(plant, hand);
  auto* cube_receiver =
      builder.AddSystem<systems::ObjectStateReceiver>(plant, cube);
  auto* hand_positions =
      builder.AddSystem<systems::SubvectorPassThrough<double>>(
          hand_receiver->get_output_port().size(), 0, 20);
  auto* cube_positions =
      builder.AddSystem<systems::SubvectorPassThrough<double>>(
          cube_receiver->get_output_port().size(), 0, 7);
  auto* positions = builder.AddSystem<drake::systems::Multiplexer<double>>(
      std::vector<int>{20, 7});
  auto* geometry_pose = builder.AddSystem<
      drake::systems::rendering::MultibodyPositionToGeometryPose<double>>(
      plant);
  builder.Connect(hand_sub->get_output_port(), hand_receiver->get_input_port());
  builder.Connect(cube_sub->get_output_port(), cube_receiver->get_input_port());
  builder.Connect(hand_receiver->get_output_port(),
                  hand_positions->get_input_port());
  builder.Connect(cube_receiver->get_output_port(),
                  cube_positions->get_input_port());
  builder.Connect(hand_positions->get_output_port(),
                  positions->get_input_port(0));
  builder.Connect(cube_positions->get_output_port(),
                  positions->get_input_port(1));
  builder.Connect(positions->get_output_port(),
                  geometry_pose->get_input_port());
  builder.Connect(
      geometry_pose->get_output_port(),
      scene_graph->get_source_pose_port(plant.get_source_id().value()));

  drake::geometry::MeshcatParams mp;
  if (FLAGS_meshcat_port == 0)
    mp.port = std::nullopt;
  else
    mp.port = FLAGS_meshcat_port < 0
                  ? Load<MeshcatSettings>(settings.controller.vis_params_file)
                        .meshcat_port
                  : FLAGS_meshcat_port;
  auto meshcat = std::make_shared<drake::geometry::Meshcat>(mp);
  meshcat->SetCameraPose(vis.camera_pose, vis.camera_target);
  drake::geometry::MeshcatVisualizerParams vp;
  vp.prefix = "wuji";
  vp.publish_period = 1 / vis.visualizer_publish_rate;
  drake::geometry::MeshcatVisualizer<double>::AddToBuilder(
      &builder, *scene_graph, meshcat, vp);
  auto diagram = builder.Build();
  auto context = diagram->CreateDefaultContext();
  auto& hand_context =
      diagram->GetMutableSubsystemContext(*hand_sub, context.get());
  auto& cube_context =
      diagram->GetMutableSubsystemContext(*cube_sub, context.get());
  hand_receiver->InitializeSubscriberPositions(plant, hand_context);
  cube_receiver->InitializeSubscriberPositions(plant, cube_context);
  auto& initial_hand =
      hand_context.get_mutable_abstract_state<lcmt_robot_output>(0);
  initial_hand.position.assign(settings.initial_q.data(),
                               settings.initial_q.data() + 20);
  auto& initial_cube =
      cube_context.get_mutable_abstract_state<lcmt_object_state>(0);
  initial_cube.position.assign(settings.initial_cube.data(),
                               settings.initial_cube.data() + 7);
  drake::systems::Simulator<double> simulator(*diagram, std::move(context));
  simulator.set_target_realtime_rate(1);
  simulator.Initialize();
  meshcat->SetProperty(vp.prefix, "visible", vis.visualize_c3_state);

  // Overlays: the LLM's cube subgoal and C3's fingertip plan, drawn straight
  // into Meshcat from their LCM messages (the LcmInterfaceSystem above
  // services these subscribers too).
  using drake::geometry::Rgba;
  using drake::math::RigidTransformd;
  using drake::math::RotationMatrixd;
  drake::lcm::Subscriber<lcmt_c3_state> subgoal(&bus, settings.channels.LLM_subgoal);
  drake::lcm::Subscriber<lcmt_timestamped_saved_traj> plan(
      &bus, settings.channels.c3_actor_curr_plan_channel);
  drake::lcm::Subscriber<lcmt_robot_output> state(&bus,
                                                  settings.channels.wuji_state_channel);
  meshcat->SetObject("llm_subgoal/cube",
                     drake::geometry::Box(kCubeSize, kCubeSize, kCubeSize),
                     Rgba(.1, .8, .3, .35));
  // Axes: 3 cm cylinders (Meshcat's along z) turned onto x, y and z.
  const std::array<RotationMatrixd, 3> to_axis{RotationMatrixd::MakeYRotation(M_PI / 2),
                                               RotationMatrixd::MakeXRotation(-M_PI / 2),
                                               RotationMatrixd()};
  for (int axis = 0; axis < 3; ++axis) {
    const std::string path = std::string("llm_subgoal/") + "xyz"[axis];
    meshcat->SetObject(path, drake::geometry::Cylinder(.0015, .03),
                       Rgba(axis == 0, axis == 1, axis == 2, .9));
    meshcat->SetTransform(path, RigidTransformd(to_axis[axis],
                                                .015 * Vector3d::Unit(axis)));
  }
  meshcat->SetProperty("llm_subgoal", "visible", false);
  meshcat->SetProperty("c3_plan", "visible", false);
  // Tip boxes: one translucent box per finger at tip_boxes/<finger>, toggled
  // by its Meshcat button.
  const std::array<Rgba, kFingers> box_colors{
      Rgba(.9, .2, .2, .15), Rgba(.95, .6, .1, .15), Rgba(.2, .7, .2, .15),
      Rgba(.2, .4, .95, .15), Rgba(.6, .3, .85, .15)};
  std::set<std::string> shown_fingers;
  if (FLAGS_show_tip_boxes == "all") {
    shown_fingers.insert(kFingerNames.begin(), kFingerNames.end());
  } else if (FLAGS_show_tip_boxes != "none") {
    std::stringstream list(FLAGS_show_tip_boxes);
    for (std::string name; std::getline(list, name, ',');) {
      if (std::find(kFingerNames.begin(), kFingerNames.end(), name) == kFingerNames.end())
        throw std::runtime_error("--show_tip_boxes: unknown finger " + name +
                                 " (thumb, index_finger, middle_finger, "
                                 "ring_finger, pinky)");
      shown_fingers.insert(name);
    }
  }
  std::array<bool, kFingers> box_shown{};
  std::array<int, kFingers> box_clicks{};
  for (int f = 0; f < kFingers; ++f) {
    box_shown[f] = shown_fingers.count(kFingerNames[f]) > 0;
    meshcat->AddButton("Tip box: " + kFingerNames[f]);
  }
  std::filesystem::file_time_type boxes_written{};
  auto boxes_checked = std::chrono::steady_clock::now() - std::chrono::seconds(1);
  const auto load_tip_boxes = [&] {
    std::error_code error;
    const auto written = std::filesystem::last_write_time(FLAGS_tip_boxes_file, error);
    if (error || written == boxes_written) return;
    TipBoxFile file;
    try {
      file = drake::yaml::LoadYamlFile<TipBoxFile>(
          FLAGS_tip_boxes_file, std::nullopt, std::nullopt,
          drake::yaml::LoadYamlOptions{.allow_yaml_with_no_cpp = true});
    } catch (const std::exception&) {
      return;  // Being rewritten: try again next poll.
    }
    boxes_written = written;
    std::cout << "tip boxes loaded from " << FLAGS_tip_boxes_file << std::endl;
    for (int f = 0; f < kFingers; ++f) {
      const auto box = file.tip_boxes.find(kFingerNames[f]);
      if (box == file.tip_boxes.end()) continue;
      Vector3d lower, upper;
      bool valid = true;
      for (int axis = 0; axis < 3; ++axis) {
        const auto range = box->second.find(std::string(1, "xyz"[axis]));
        valid = valid && range != box->second.end() && range->second.size() == 2;
        if (!valid) break;
        lower[axis] = range->second[0];
        upper[axis] = range->second[1];
      }
      if (!valid || !(upper.array() > lower.array()).all()) continue;
      const Vector3d size = upper - lower;
      const std::string path = "tip_boxes/" + kFingerNames[f];
      meshcat->SetObject(path, drake::geometry::Box(size.x(), size.y(), size.z()),
                         box_colors[f]);
      meshcat->SetTransform(path, RigidTransformd(Vector3d((lower + upper) / 2)));
      meshcat->SetProperty(path, "visible", box_shown[f]);
    }
  };
  int64_t subgoal_count = 0, plan_count = 0;
  int plan_knots = 0;  // Knots with spheres drawn so far.
  double plan_time = -1;
  bool plan_visible = false;
  simulator.set_monitor([&](const drake::systems::Context<double>&) {
    if (std::chrono::steady_clock::now() - boxes_checked > std::chrono::seconds(1)) {
      boxes_checked = std::chrono::steady_clock::now();
      load_tip_boxes();
    }
    for (int f = 0; f < kFingers; ++f) {
      const int clicks = meshcat->GetButtonClicks("Tip box: " + kFingerNames[f]);
      if (clicks == box_clicks[f]) continue;
      if ((clicks - box_clicks[f]) % 2) {
        box_shown[f] = !box_shown[f];
        meshcat->SetProperty("tip_boxes/" + kFingerNames[f], "visible", box_shown[f]);
      }
      box_clicks[f] = clicks;
    }
    if (FLAGS_show_llm_subgoal && subgoal.count() != subgoal_count) {
      subgoal_count = subgoal.count();
      const auto& message = subgoal.message();
      // The cube pose follows the actor block: 15 fingertip coordinates
      // (fingertip model) or 20 joints.
      const int offset = message.num_states == 43 ? 15 : message.num_states == 53 ? 20 : -1;
      bool show = offset >= 0 && message.state.size() == size_t(message.num_states);
      if (show) {
        const Eigen::Quaterniond q(message.state[offset], message.state[offset + 1],
                                   message.state[offset + 2], message.state[offset + 3]);
        show = q.norm() > .5;
        if (show)
          meshcat->SetTransform(
              "llm_subgoal",
              RigidTransformd(q.normalized(),
                              Vector3d(message.state[offset + 4], message.state[offset + 5],
                                       message.state[offset + 6])));
      }
      meshcat->SetProperty("llm_subgoal", "visible", show);
    }
    if (FLAGS_show_c3_plan) {
      if (plan.count() != plan_count) {
        plan_count = plan.count();
        const LcmTrajectory saved(plan.message().saved_traj);
        // Fingertip model only: 15 tip positions over 15 tip velocities.
        if (saved.HasTrajectory("end_effector_position_target")) {
          const MatrixXd& knots =
              saved.GetTrajectory("end_effector_position_target").datapoints;
          if (knots.rows() == 30 && knots.allFinite()) {
            plan_time = plan.message().utime * 1e-6;
            for (int k = 0; k < knots.cols(); ++k)
              for (int f = 0; f < kFingers; ++f) {
                const std::string path = "c3_plan/knot" + std::to_string(k) + "/" +
                                         kFingerNames[f];
                if (k >= plan_knots)
                  meshcat->SetObject(
                      path, drake::geometry::Sphere(FLAGS_plan_sphere_radius),
                      Rgba(1, .55, 0, .7 - .45 * k / std::max<int>(1, knots.cols() - 1)));
                meshcat->SetTransform(path,
                                      RigidTransformd(Vector3d(knots.block<3, 1>(3 * f, k))));
              }
            for (int k = knots.cols(); k < plan_knots; ++k)
              meshcat->Delete("c3_plan/knot" + std::to_string(k));
            plan_knots = knots.cols();
          }
        }
      }
      // Hide a plan C3 no longer refreshes (no solves: a scripted
      // reposition, PD playback, success).
      const bool fresh = plan_time >= 0 && state.count() &&
                         state.message().utime * 1e-6 - plan_time < .3;
      if (fresh != plan_visible) {
        plan_visible = fresh;
        meshcat->SetProperty("c3_plan", "visible", fresh);
      }
    }
    return drake::systems::EventStatus::Succeeded();
  });
  std::cout << meshcat->web_url() << std::endl;
  simulator.AdvanceTo(FLAGS_duration);
  return 0;
}
}  // namespace dairlib::wuji

int main(int argc, char** argv) { return dairlib::wuji::DoMain(argc, argv); }
