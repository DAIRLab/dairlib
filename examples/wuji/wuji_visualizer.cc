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
#include "multibody/multipose_visualizer.h"
#include "systems/primitives/subvector_pass_through.h"
#include "systems/robot_lcm_systems.h"
#include "systems/primitives/object_pose_noise.h"
#include "systems/visualization/goal_object_ghost.h"
#include "systems/visualization/meshcat_figure_controls.h"
#include "systems/visualization/meshcat_hide.h"
#include "systems/visualization/noisy_object_state_visualizer.h"
#include "systems/visualization/object_state_triad.h"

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
DEFINE_bool(show_llm_sample, true,
            "Draw the LLM's joint sample (LLM_sample, joint model only) as a "
            "translucent green hand: the posture repositioning moves to");
DEFINE_bool(show_c3_plan, true,
            "Draw C3's plan: fingertip model, the actor plan's knot positions "
            "as spheres fading along the horizon; joint model (--model=joint), "
            "a translucent orange hand and cube at the plan's last knot. "
            "Hidden while C3 is not solving");
DEFINE_bool(show_c3_goal, true,
            "Draw C3's goal cube pose (its target state channel) as a "
            "translucent blue cube");
DEFINE_double(omega_arrow_scale, .01,
              "Cube angular velocity arrows from the cube center (m per rad/s; "
              "0: off): orange = C3's plan (first knot interval), green = "
              "measured");
DEFINE_double(plan_sphere_radius, .007,
              "Radius of the C3 plan spheres (m): the fingertip model's tip "
              "spheres (fingertip_sphere_radius in the LLM limits file)");
DEFINE_string(tip_boxes_file, "examples/wuji/test/results/fingertip_llm_limits.json",
              "The fingertip controller's tip boxes (its --llm_limits_file), "
              "drawn per finger as translucent boxes and reloaded whenever "
              "the controller rewrites the file");
DEFINE_string(show_tip_boxes, "all",
              "Fingers whose tip box is shown at startup (default: all, or "
              "none with --figure_mode): all, none, or a comma "
              "list of thumb, index_finger, middle_finger, ring_finger, pinky. "
              "Meshcat's \"Tip box: <finger>\" buttons toggle each one");

DEFINE_string(object_vis_model, "",
              "Object model drawn for the cube (and the figure goal ghost); "
              "empty: vis_params object_vis_models. The figure pmd uses "
              "examples/wuji/urdf/cube/cube_letters.sdf (a letter per face)");
DEFINE_bool(cube_yaw_edit, true,
            "Figure mode: a \"cube yaw edit (deg)\" slider turns the cube about "
            "the world z axis while the experiment is frozen (wuji_sim moves "
            "the fingers clear); the experiment resumes from the edited state");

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
  const std::string object_model = FLAGS_object_vis_model.empty()
                                       ? vis.object_vis_models.at(0)
                                       : FLAGS_object_vis_model;
  std::string hand_path = vis.ee_vis_model;
  const auto token = hand_path.find("{hand}");
  if (token != std::string::npos) hand_path.replace(token, 6, settings.hand);

  drake::lcm::DrakeLcm bus(FLAGS_lcm_url);
  drake::systems::DiagramBuilder<double> builder;
  auto* scene_graph = builder.AddSystem<SceneGraph>();
  Plant plant(0);
  const auto hand = AddHand(&plant, scene_graph, settings.hand, hand_path, false);
  const auto cube = drake::multibody::Parser(&plant)
                        .AddModels(object_model)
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
  // The LLM subgoal and joint sample overlays are created on their first
  // valid message and their visibility is never set here, so a Meshcat
  // toggle holds until the visualizer restarts. Between experiments they
  // keep the last drawn pose.
  // Figure mode draws no triads (measured, noisy, LLM subgoal cube).
  const bool draw_triads = !FLAGS_figure_mode;
  bool subgoal_drawn = false;
  const auto create_subgoal = [&] {
    meshcat->SetObject("llm_subgoal/cube",
                       drake::geometry::Box(kCubeSize, kCubeSize, kCubeSize),
                       Rgba(.1, .8, .3, .35));
    // Its triad, as sampling_c3 draws the C3 target object: 10 cm axes (x
    // red, y green, z blue), translucent next to the measured cube's solid
    // triad (c3_state/c3_actual_object).
    const std::array<RotationMatrixd, 3> to_axis{RotationMatrixd::MakeYRotation(M_PI / 2),
                                                 RotationMatrixd::MakeXRotation(-M_PI / 2),
                                                 RotationMatrixd()};
    for (int axis = 0; axis < 3 && draw_triads; ++axis) {
      const std::string path = std::string("llm_subgoal/triad/") + "xyz"[axis] + "-axis";
      meshcat->SetObject(path, drake::geometry::Cylinder(.005, .1),
                         Rgba(axis == 0, axis == 1, axis == 2, .3));
      meshcat->SetTransform(path, RigidTransformd(to_axis[axis],
                                                  .05 * Vector3d::Unit(axis)));
    }
  };
  // The LLM's joint sample (LLM_sample, 20 joints): a translucent green hand,
  // the posture repositioning moves to before C3 starts.
  drake::lcm::Subscriber<lcmt_c3_state> llm_sample(&bus, settings.channels.LLM_sample);
  std::unique_ptr<multibody::MultiposeVisualizer> sample_hand;
  int64_t sample_count = 0;
  // Joint-space C3: goal cube, planned cube and hand, angular velocity arrows.
  drake::lcm::Subscriber<lcmt_c3_state> c3_goal(&bus,
                                               settings.channels.c3_target_state_channel);
  drake::lcm::Subscriber<lcmt_timestamped_saved_traj> object_plan(
      &bus, settings.channels.c3_object_curr_plan_channel);
  // Every drawing below is created once. Its "visible" property (the Scene
  // checkbox) is the user's: it is set at most once, at creation, and never
  // again, so an unchecked drawing stays off. Drawings without data are
  // shrunk to nothing instead (HideByScale), and redraws only move/scale them
  // (SetObject again would reset the checkbox in the browser).
  using systems::HideByScale;
  const drake::geometry::Box cube_box(kCubeSize, kCubeSize, kCubeSize);
  meshcat->SetObject("c3_goal", cube_box, Rgba(.2, .45, 1, .3));
  HideByScale(meshcat.get(), "c3_goal");
  meshcat->SetObject("c3_plan/cube", cube_box, Rgba(1, .55, 0, .3));
  HideByScale(meshcat.get(), "c3_plan/cube");
  std::unique_ptr<multibody::MultiposeVisualizer> plan_hand;
  const auto kinematics = Load<Kinematics>("examples/wuji/calibration/" +
                                           settings.hand + "_kinematics.json");
  if (FLAGS_show_c3_plan) {
    plan_hand = std::make_unique<multibody::MultiposeVisualizer>(
        hand_path, 1, Eigen::VectorXd::Constant(1, .35),
        settings.hand.substr(0, 1) + "_mount", meshcat, "c3_plan_hand",
        Eigen::Vector3d(1, .55, 0), "c3_plan/hand",
        RigidTransformd(drake::math::RollPitchYawd(kinematics.mount_rpy),
                        Vector3d::Zero()));
    // Its first draw sets its "visible" (Drake's MeshcatVisualizer): now,
    // at creation; shrunk away until the first plan.
    plan_hand->DrawPoses(settings.initial_q);
    HideByScale(meshcat.get(), "c3_plan/hand");
  }
  // An arrow (cylinder) along w from origin, FLAGS_omega_arrow_scale m per
  // rad/s: a unit-length cylinder, created once, scaled to the length.
  std::set<std::string> arrows;
  const auto draw_arrow = [&](const std::string& path, const Vector3d& origin,
                              const Vector3d& w, const Rgba& color) {
    if (arrows.insert(path).second)
      meshcat->SetObject(path, drake::geometry::Cylinder(.0015, 1), color);
    const double length = FLAGS_omega_arrow_scale * w.norm();
    if (!(length > 1e-4) || !w.allFinite()) {
      HideByScale(meshcat.get(), path);
      return;
    }
    const Vector3d axis = w.normalized();
    Eigen::Matrix4d X = Eigen::Matrix4d::Identity();
    X.topLeftCorner<3, 3>() = RotationMatrixd::MakeFromOneVector(axis, 2).matrix() *
                              Eigen::Vector3d(1, 1, length).asDiagonal();
    X.topRightCorner<3, 1>() = origin + axis * length / 2;
    meshcat->SetTransform(path, X);
  };
  auto arrow_drawn = std::chrono::steady_clock::now();
  // Set once at startup; stale plans are shrunk away, never hidden.
  meshcat->SetProperty("c3_plan", "visible", FLAGS_show_c3_plan);
  HideByScale(meshcat.get(), "c3_plan/current");
  // Tip boxes: one translucent box per finger at tip_boxes/<finger>, toggled
  // by its Meshcat button.
  const std::array<Rgba, kFingers> box_colors{
      Rgba(.9, .2, .2, .15), Rgba(.95, .6, .1, .15), Rgba(.2, .7, .2, .15),
      Rgba(.2, .4, .95, .15), Rgba(.6, .3, .85, .15)};
  std::set<std::string> shown_fingers;
  // Figures start without tip boxes unless --show_tip_boxes says otherwise.
  const std::string show_tip_boxes =
      FLAGS_figure_mode &&
              gflags::GetCommandLineFlagInfoOrDie("show_tip_boxes").is_default
          ? "none"
          : FLAGS_show_tip_boxes;
  if (show_tip_boxes == "all") {
    shown_fingers.insert(kFingerNames.begin(), kFingerNames.end());
  } else if (show_tip_boxes != "none") {
    std::stringstream list(show_tip_boxes);
    for (std::string name; std::getline(list, name, ',');) {
      if (std::find(kFingerNames.begin(), kFingerNames.end(), name) == kFingerNames.end())
        throw std::runtime_error("--show_tip_boxes: unknown finger " + name +
                                 " (thumb, index_finger, middle_finger, "
                                 "ring_finger, pinky)");
      shown_fingers.insert(name);
    }
  }
  std::array<bool, kFingers> box_shown{}, box_created{};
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
      // A unit box, created once (its visibility set then), scaled to size.
      if (!box_created[f]) {
        meshcat->SetObject(path, drake::geometry::Box(1, 1, 1), box_colors[f]);
        meshcat->SetProperty(path, "visible", box_shown[f]);
        box_created[f] = true;
      }
      Eigen::Matrix4d X = Eigen::Matrix4d::Identity();
      X.topLeftCorner<3, 3>() = size.asDiagonal();
      X.topRightCorner<3, 1>() = (lower + upper) / 2;
      meshcat->SetTransform(path, X);
    }
  };
  std::unique_ptr<systems::ObjectStateTriad> true_triad;
  if (draw_triads)
    true_triad = std::make_unique<systems::ObjectStateTriad>(
        meshcat, "c3_state/c3_actual_object");
  std::unique_ptr<systems::ObjectStateTriad> noisy_triad;
  std::unique_ptr<drake::lcm::Subscriber<lcmt_object_state>> noisy_state;
  std::unique_ptr<systems::NoisyObjectStateVisualizer> noisy_overlay;
  int64_t noisy_count = 0;
  if (settings.controller.enable_object_pose_noise.value_or(false)) {
    noisy_state =
        std::make_unique<drake::lcm::Subscriber<lcmt_object_state>>(
            &bus, systems::NoisyObjectStateChannel(
                      settings.channels.object_state_channels.at(0)));
    noisy_overlay = std::make_unique<systems::NoisyObjectStateVisualizer>(
        meshcat, object_model, "noisy_object/0");
    if (draw_triads)
      noisy_triad = std::make_unique<systems::ObjectStateTriad>(
          meshcat, "c3_state/c3_actual_object_noisy", 1.0);
  }
  // Figure mode: a figure window whose Scene checkboxes stay as the user
  // sets them, cube alpha, freeze and capture (meshcat_figure_controls.h).
  // Figure mode: the cube at C3's final goal, translucent ("goal alpha").
  drake::lcm::Subscriber<lcmt_c3_state> final_goal(
      &bus, settings.channels.c3_final_target_state_channel);
  int64_t final_goal_count = 0;
  std::unique_ptr<systems::GoalObjectGhost> goal_ghost;
  std::unique_ptr<systems::MeshcatFigureControls> figure;
  if (FLAGS_figure_mode) {
    goal_ghost = std::make_unique<systems::GoalObjectGhost>(
        meshcat, std::vector<std::string>{object_model},
        "goal_object");
    std::string cube_path = vp.prefix + "/" + plant.GetModelInstanceName(cube);
    for (size_t at; (at = cube_path.find("::")) != std::string::npos;)
      cube_path.replace(at, 2, "/");
    figure = std::make_unique<systems::MeshcatFigureControls>(
        meshcat, "wuji_" + settings.hand, std::vector<std::string>{cube_path},
        std::vector<std::string>{"goal_object"});
  }
  // Figure mode: turn the cube about the world z axis while the experiment
  // is frozen. wuji_sim (paused, not stopped) applies the slider's angle to
  // the cube's pose at the freeze and moves the fingers clear; resuming
  // continues from there. The slider snaps back to 0 while the sim runs.
  constexpr char kYawSlider[] = "cube yaw edit (deg)";
  const bool yaw_edit = FLAGS_figure_mode && FLAGS_cube_yaw_edit;
  drake::lcm::Subscriber<lcmt_c3_state> sim_edit(&bus, kSimEditChannel);
  int64_t sim_edit_count = 0;
  auto sim_edit_heard = std::chrono::steady_clock::now() - std::chrono::hours(1);
  double sent_yaw = 0;
  auto yaw_sent = std::chrono::steady_clock::now();
  if (yaw_edit) meshcat->AddSlider(kYawSlider, -180, 180, 1, 0);
  const auto poll_yaw_edit = [&] {
    const auto now = std::chrono::steady_clock::now();
    if (sim_edit.count() != sim_edit_count) {
      sim_edit_count = sim_edit.count();
      sim_edit_heard = now;
    }
    const auto& status = sim_edit.message();
    // The sim reports at 20 Hz while running; it is silent while paused.
    const bool running = now - sim_edit_heard < std::chrono::milliseconds(300) &&
                         status.state.size() >= 2 && status.state[1] < .5;
    const double yaw = meshcat->GetSliderValue(kYawSlider);
    if (running) {
      if (yaw != 0) meshcat->SetSliderValue(kYawSlider, 0);
      sent_yaw = 0;
    } else if (yaw != sent_yaw && now - yaw_sent > std::chrono::milliseconds(50)) {
      lcmt_c3_state request{};
      request.utime = std::chrono::duration_cast<std::chrono::microseconds>(
                          std::chrono::system_clock::now().time_since_epoch())
                          .count();
      request.num_states = 1;
      request.state = {static_cast<float>(yaw)};
      request.state_names = {"cube_yaw_degrees"};
      drake::lcm::Publish(&bus, kSimEditRequestChannel, request);
      sent_yaw = yaw;
      yaw_sent = now;
    }
  };
  int64_t subgoal_count = 0, plan_count = 0, object_plan_count = 0, c3_goal_count = 0;
  int plan_knots = 0;     // Knots in the current plan.
  int knots_created = 0;  // Knots with spheres created so far.
  bool plan_hand_shown = false;
  double plan_time = -1;
  bool plan_visible = false;
  simulator.set_monitor([&](const drake::systems::Context<double>&) {
    if (figure) figure->Poll();
    if (yaw_edit) poll_yaw_edit();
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
    if (true_triad)
      true_triad->Draw(cube_context.get_abstract_state<lcmt_object_state>(0));
    if (FLAGS_omega_arrow_scale > 0 &&
        std::chrono::steady_clock::now() - arrow_drawn > std::chrono::milliseconds(33)) {
      arrow_drawn = std::chrono::steady_clock::now();
      const auto& cube = cube_context.get_abstract_state<lcmt_object_state>(0);
      if (cube.position.size() == 7 && cube.velocity.size() >= 3)
        draw_arrow("cube_omega", Vector3d(cube.position[4], cube.position[5], cube.position[6]),
                   Vector3d(cube.velocity[0], cube.velocity[1], cube.velocity[2]),
                   Rgba(.1, .75, .25, .9));
    }
    if (goal_ghost && final_goal.count() != final_goal_count) {
      final_goal_count = final_goal.count();
      const auto& message = final_goal.message();
      // The cube pose follows the actor block: 15 fingertip coordinates
      // (fingertip model) or 20 joints.
      const int offset = message.num_states == 43 ? 15 : message.num_states == 53 ? 20 : -1;
      if (offset >= 0 && message.state.size() == size_t(message.num_states)) {
        const Eigen::Quaterniond q(message.state[offset], message.state[offset + 1],
                                   message.state[offset + 2], message.state[offset + 3]);
        if (q.norm() > .5)
          goal_ghost->DrawPose(
              0, RigidTransformd(q.normalized(),
                                 Vector3d(message.state[offset + 4], message.state[offset + 5],
                                          message.state[offset + 6])));
      }
    }
    if (FLAGS_show_c3_goal && c3_goal.count() != c3_goal_count) {
      c3_goal_count = c3_goal.count();
      const auto& message = c3_goal.message();
      const int offset = message.num_states == 43 ? 15 : message.num_states == 53 ? 20 : -1;
      bool show = offset >= 0 && message.state.size() == size_t(message.num_states);
      if (show) {
        const Eigen::Quaterniond q(message.state[offset], message.state[offset + 1],
                                   message.state[offset + 2], message.state[offset + 3]);
        show = q.norm() > .5;
        if (show)
          meshcat->SetTransform(
              "c3_goal",
              RigidTransformd(q.normalized(),
                              Vector3d(message.state[offset + 4], message.state[offset + 5],
                                       message.state[offset + 6])));
      }
      if (!show) HideByScale(meshcat.get(), "c3_goal");
    }
    if (noisy_state && noisy_state->count() != noisy_count) {
      noisy_count = noisy_state->count();
      noisy_overlay->Draw(noisy_state->message());
      if (noisy_triad) noisy_triad->Draw(noisy_state->message());
    }
    if (FLAGS_show_llm_subgoal && subgoal.count() != subgoal_count) {
      subgoal_count = subgoal.count();
      const auto& message = subgoal.message();
      // The cube pose follows the actor block: 15 fingertip coordinates
      // (fingertip model) or 20 joints.
      const int offset = message.num_states == 43 ? 15 : message.num_states == 53 ? 20 : -1;
      if (offset >= 0 && message.state.size() == size_t(message.num_states)) {
        const Eigen::Quaterniond q(message.state[offset], message.state[offset + 1],
                                   message.state[offset + 2], message.state[offset + 3]);
        if (q.norm() > .5) {
          if (!subgoal_drawn) create_subgoal();
          subgoal_drawn = true;
          meshcat->SetTransform(
              "llm_subgoal",
              RigidTransformd(q.normalized(),
                              Vector3d(message.state[offset + 4], message.state[offset + 5],
                                       message.state[offset + 6])));
        }
      }
    }
    if (FLAGS_show_llm_sample && llm_sample.count() != sample_count) {
      sample_count = llm_sample.count();
      const auto& message = llm_sample.message();
      if (message.num_states == 20 && message.state.size() == 20) {
        const Eigen::Map<const Eigen::VectorXf> q(message.state.data(), 20);
        if (q.allFinite() && !q.isZero()) {
          if (!sample_hand)
            sample_hand = std::make_unique<multibody::MultiposeVisualizer>(
                hand_path, 1, Eigen::VectorXd::Constant(1, .3),
                settings.hand.substr(0, 1) + "_mount", meshcat, "llm_sample_hand",
                Eigen::Vector3d(.1, .8, .3), "llm_sample/hand",
                RigidTransformd(drake::math::RollPitchYawd(kinematics.mount_rpy),
                                Vector3d::Zero()));
          sample_hand->DrawPoses(q.cast<double>());
        }
      }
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
            // Knots are created once and never deleted: unused ones shrink.
            for (int k = 0; k < knots.cols(); ++k) {
              const std::string knot = "c3_plan/current/knot" + std::to_string(k);
              for (int f = 0; f < kFingers; ++f) {
                const std::string path = knot + "/" + kFingerNames[f];
                if (k >= knots_created)
                  meshcat->SetObject(
                      path, drake::geometry::Sphere(FLAGS_plan_sphere_radius),
                      Rgba(1, .55, 0, .7 - .45 * k / std::max<int>(1, knots.cols() - 1)));
                meshcat->SetTransform(path,
                                      RigidTransformd(Vector3d(knots.block<3, 1>(3 * f, k))));
              }
              if (k >= plan_knots && k < knots_created)
                meshcat->SetTransform(knot, RigidTransformd());
            }
            for (int k = knots.cols(); k < plan_knots; ++k)
              HideByScale(meshcat.get(), "c3_plan/current/knot" + std::to_string(k));
            knots_created = std::max<int>(knots_created, knots.cols());
            plan_knots = knots.cols();
          }
        } else if (saved.HasTrajectory("joint_position_target") && plan_hand) {
          // Joint model: 20 joint positions over 20 velocities per knot.
          const MatrixXd& knots = saved.GetTrajectory("joint_position_target").datapoints;
          if (knots.rows() == 40 && knots.allFinite()) {
            plan_time = plan.message().utime * 1e-6;
            plan_hand->DrawPoses(knots.col(knots.cols() - 1).head(20));
            if (!plan_hand_shown) meshcat->SetTransform("c3_plan/hand", RigidTransformd());
            plan_hand_shown = true;
          }
        }
      }
      if (object_plan.count() != object_plan_count) {
        object_plan_count = object_plan.count();
        const LcmTrajectory saved(object_plan.message().saved_traj);
        if (saved.HasTrajectory("object_position_target_0") &&
            saved.HasTrajectory("object_orientation_target_0")) {
          const auto& p = saved.GetTrajectory("object_position_target_0");
          const auto& o = saved.GetTrajectory("object_orientation_target_0");
          const int n = o.datapoints.cols();
          if (n >= 2 && o.datapoints.rows() == 4 && o.datapoints.allFinite()) {
            const auto quaternion = [&](int k) {
              return Eigen::Quaterniond(o.datapoints(0, k), o.datapoints(1, k),
                                        o.datapoints(2, k), o.datapoints(3, k))
                  .normalized();
            };
            meshcat->SetTransform("c3_plan/cube",
                                  RigidTransformd(quaternion(n - 1),
                                                  p.datapoints.col(n - 1).head<3>()));
            const double dt = o.time_vector(1) - o.time_vector(0);
            const Eigen::AngleAxisd turn(quaternion(1) * quaternion(0).inverse());
            if (FLAGS_omega_arrow_scale > 0 && dt > 0) {
              const auto& cube = cube_context.get_abstract_state<lcmt_object_state>(0);
              draw_arrow("c3_plan/omega",
                         Vector3d(cube.position[4], cube.position[5], cube.position[6]),
                         turn.angle() / dt * turn.axis(), Rgba(1, .45, 0, .9));
            }
          }
        }
      }
      // Hide a plan C3 no longer refreshes (no solves: a scripted
      // reposition, PD playback, success).
      const bool fresh = plan_time >= 0 && state.count() &&
                         state.message().utime * 1e-6 - plan_time < .3;
      if (fresh != plan_visible) {
        plan_visible = fresh;
        if (fresh)
          meshcat->SetTransform("c3_plan/current", RigidTransformd());
        else
          HideByScale(meshcat.get(), "c3_plan/current");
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
