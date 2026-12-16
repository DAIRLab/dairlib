#include <gflags/gflags.h>
#include <map>

#include <array>
#include <chrono>
#include <filesystem>
#include <future>
#include <optional>
#include <map>
#include <set>
#include <sstream>

#include "examples/sampling_c3/parameter_headers/visualizer_params.h"
#include "examples/wuji/wuji_cube_placement.h"
#include "examples/wuji/wuji_reduced_model.h"
#include "examples/wuji/wuji_reposition.h"
#include "examples/wuji/wuji_task.h"
#include "examples/wuji/wuji_utils.h"
#include "lcm/lcm_trajectory.h"
#include "systems/primitives/subvector_pass_through.h"
#include "systems/robot_lcm_systems.h"
#include "systems/primitives/object_pose_noise.h"
#include "systems/visualization/c3_inspector.h"
#include "systems/visualization/meshcat_figure_controls.h"
#include "systems/visualization/meshcat_hide.h"
#include "systems/visualization/noisy_object_state_visualizer.h"
#include "systems/visualization/object_state_triad.h"

#include "drake/common/yaml/yaml_io.h"
#include "drake/geometry/meshcat_visualizer.h"
#include "drake/geometry/proximity/obj_to_surface_mesh.h"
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
DEFINE_string(grasp, "",
              "Scene of the grasp (as the sim's --grasp); table...: the palm-down "
              "table scene (hand pose and table). Empty: palm up");
DEFINE_bool(reduced_model, false,
            "Use the reduced MPC initial configuration with URDF visuals");
DEFINE_bool(show_planning_contacts, false,
            "Overlay fitted controller spheres as illustrations, never collisions");
DEFINE_bool(glove_covers, false,
            "Draw the gloved hand (urdf/<hand>_glove.urdf, as wuji_sim "
            "--glove_covers) instead of vis_params' ee_vis_model");
DEFINE_string(lcm_url, "udpm://239.255.76.67:7667?ttl=0", "LCM URL");
DEFINE_double(duration, std::numeric_limits<double>::infinity(),
              "Visualization wall-clock duration");
DEFINE_int32(meshcat_port, 0,
             "Meshcat port; 0 selects a free port, -1 uses the YAML port");
DEFINE_bool(show_llm_subgoal, true,
            "Draw the LLM's cube subgoal (LLM_subgoal) as a translucent cube "
            "with its axes (x red, y green, z blue)");
DEFINE_bool(show_llm_sample, false,
            "Show the LLM's joint sample as a translucent green hand at "
            "startup. Use the llm_sample checkbox in Meshcat to toggle it");
DEFINE_bool(show_c3_plan, false,
            "Show the hand and cube plans at startup. Meshcat's c3_hand_plan "
            "and c3_cube_plan checkboxes control them independently");
DEFINE_bool(show_c3_goal, true,
            "Outline the cube pose from C3's running target state channel");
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
DEFINE_string(show_tip_boxes, "none",
              "Tip box overlay: none disables it (default). Use all or a comma "
              "list of thumb, index_finger, middle_finger, ring_finger, pinky "
              "to select which boxes are visible at startup. "
              "Meshcat's \"Tip box: <finger>\" buttons toggle each one");

DEFINE_string(object_vis_model, "",
              "Object model drawn for the cube (and the figure goal ghost); "
              "empty: vis_params object_vis_models. The figure pmd uses "
              "examples/wuji/urdf/cube/cube_letters.sdf (a letter per face)");
DEFINE_string(task, "",
              "Object/scene task folder (wuji_task.h), e.g. jack/palm_up: its "
              "object, start pose, scene and final-goal triad");
DEFINE_bool(cube_yaw_edit, true,
            "Figure mode: a \"cube yaw edit (deg)\" slider turns the cube about "
            "the world z axis while the experiment is frozen (wuji_sim moves "
            "the fingers clear); the experiment resumes from the edited state");

DECLARE_string(c3_inspection_channel);  // systems/visualization/c3_inspector.cc
DEFINE_bool(cube_pose_edit, false,
            "Sliders for the cube's x, y (mm) and roll, pitch, yaw (deg, the "
            "start orientation turned about the world axes); its height locks "
            "to rest on the palm and the fingers move clear of it. While no sim "
            "runs the visualizer draws that start itself and offers it to the "
            "next wuji_sim --start_pose_from_visualizer (kSimStartPoseChannel); "
            "while a sim runs, each change moves its cube at once");
DEFINE_string(cube_pose_default_file, "",
              "--cube_pose_edit: the sliders' saved default (Meshcat button "
              "\"save cube pose as default\"); empty: the task's "
              "parameters/cube_pose_default.yaml (examples/wuji/parameters/ "
              "without --task). Loaded at startup when it exists");
DEFINE_double(edit_drop, .0005,
              "--cube_pose_edit: the cube's height above where it touches the "
              "palm (m); keep it equal to wuji_sim --edit_drop");

namespace dairlib::wuji {
namespace {
// The part of the fingertip controller's LLM limits file (JSON, read as
// YAML) the visualizer draws: per finger, the world [lower, upper] of x, y, z.
// --cube_pose_edit's saved slider default (cube_pose_default.yaml).
struct CubePoseDefault {
  double x_mm{}, y_mm{}, roll_deg{}, pitch_deg{}, yaw_deg{};
  template <typename Archive>
  void Serialize(Archive* a) {
    a->Visit(DRAKE_NVP(x_mm));
    a->Visit(DRAKE_NVP(y_mm));
    a->Visit(DRAKE_NVP(roll_deg));
    a->Visit(DRAKE_NVP(pitch_deg));
    a->Visit(DRAKE_NVP(yaw_deg));
  }
};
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
  auto settings =
      FLAGS_reduced_model ? ReducedSettings(FLAGS_hand) : Settings(FLAGS_hand);
  if (!FLAGS_grasp.empty()) UseGrasp(FLAGS_grasp, &settings);
  if (!FLAGS_task.empty()) UseTask(FLAGS_task, &settings);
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
  // A task's object must be drawn from its own model folder (e.g. not the
  // cube for the jack): its vis_params.yaml names it.
  if (!settings.task.empty()) {
    const std::string model = ObjectModelPath(settings.object);
    const std::string folder = model.substr(0, model.rfind('/') + 1);
    if (object_model.rfind(folder, 0) != 0)
      throw std::runtime_error("Task " + settings.task + " (" + settings.object +
                               ") would draw " + object_model + "; set object_vis_models in " +
                               settings.controller.vis_params_file);
  }
  std::string hand_path = vis.ee_vis_model;
  const auto token = hand_path.find("{hand}");
  if (token != std::string::npos) hand_path.replace(token, 6, settings.hand);
  SetGloveCovers(FLAGS_glove_covers);
  if (FLAGS_glove_covers) hand_path = HandModelPath(settings.hand);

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
  if (settings.table)
    plant.RegisterVisualGeometry(
        plant.world_body(),
        drake::math::RigidTransformd(Vector3d(0, 0, -kTableSize.z() / 2)),
        drake::geometry::Box(kTableSize), "table_visual",
        Eigen::Vector4d(.55, .45, .35, 1));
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
  if (settings.table)  // The cube on the table at the origin, the hand above.
    meshcat->SetCameraPose(Vector3d(.25, .3, .2), Vector3d(0, -.03, .04));
  else
    meshcat->SetCameraPose(vis.camera_pose, vis.camera_target);
  drake::geometry::MeshcatVisualizerParams vp;
  vp.prefix = "wuji";
  vp.publish_period = 1 / vis.visualizer_publish_rate;
  // With the C3 inspector: a "wuji α" slider fades the hand and the object,
  // so the inspector's contact force arrows (which end at contact points,
  // between the hand and the object) can be seen.
  vp.enable_alpha_slider = !FLAGS_c3_inspection_channel.empty();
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
  // Draw the LLM overlays from their first valid message. Between
  // experiments they keep the last drawn pose.
  // Figure mode draws no triads (measured, noisy, LLM subgoal cube).
  const bool draw_triads = !FLAGS_figure_mode;
  bool subgoal_drawn = false;
  // Translucent goal shapes (the LLM subgoal, C3's goal): the legacy setups'
  // cube and the rod task. The cube and jack tasks draw their goals as
  // triads only.
  const bool goal_shapes = settings.task.empty() || settings.object == "rod";
  const auto create_subgoal = [&] {
    if (goal_shapes)
      meshcat->SetObject("llm_subgoal/cube",
                         drake::geometry::Convex(settings.object == "rod"
                                                     ? "examples/wuji/urdf/rod/rod_filleted_convex.obj"
                                                     : kCubeMeshPath),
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
  const std::string sample_path = "llm_sample";
  meshcat->SetProperty(sample_path, "visible", FLAGS_show_llm_sample);
  int64_t sample_count = 0;
  // Joint-space C3: goal cube, planned cube and hand, angular velocity arrows.
  drake::lcm::Subscriber<lcmt_c3_state> c3_goal(&bus,
                                               settings.channels.c3_target_state_channel);
  drake::lcm::Subscriber<lcmt_timestamped_saved_traj> object_plan(
      &bus, settings.channels.c3_object_curr_plan_channel);
  // Set initial visibility once so Meshcat's Scene checkboxes stay under
  // user control. Shrink drawings without data instead (HideByScale).
  using systems::HideByScale;
  const drake::geometry::Convex cube_box(kCubeMeshPath);  // filleted
  // The object's shape at `path` (the jack: three capsules below it).
  const auto set_object_shape = [&](const std::string& path, const Rgba& color) {
    if (settings.object == "jack") {
      const std::array<RigidTransformd, 3> poses{
          RigidTransformd(), RigidTransformd(RotationMatrixd::MakeYRotation(M_PI / 2)),
          RigidTransformd(RotationMatrixd::MakeXRotation(M_PI / 2))};
      for (int i = 0; i < 3; ++i) {
        const std::string capsule = path + "/capsule_" + std::to_string(i);
        meshcat->SetObject(capsule, drake::geometry::Capsule(kJackRadius, 2 * kJackHalfLength),
                           color);
        meshcat->SetTransform(capsule, poses[i]);
      }
    } else if (settings.object == "rod") {
      meshcat->SetObject(path, drake::geometry::Convex("examples/wuji/urdf/rod/rod_filleted_convex.obj"),
                         color);
    } else {
      meshcat->SetObject(path, cube_box, color);
    }
  };
  const Rgba plan_color(1, .55, 0, .55);
  const std::string plan_hand_path = "c3_hand_plan";
  const std::string plan_hand_mesh_path = plan_hand_path + "/hand";
  const std::string plan_cube_path = "c3_cube_plan";
  const std::string plan_omega_path = plan_cube_path + "/omega";
  const std::string goal_path = "c3_goal";
  // Draw the target just outside the cube faces so the outline stays
  // visible when the cube reaches it.
  constexpr double kOutlineHalfSize = kCubeSize / 2 + .00075;
  Eigen::Matrix<double, 3, 12> edge_start, edge_end;
  int edge = 0;
  for (int axis = 0; axis < 3; ++axis) {
    for (double u : {-kOutlineHalfSize, kOutlineHalfSize}) {
      for (double v : {-kOutlineHalfSize, kOutlineHalfSize}) {
        Vector3d start, end;
        start[axis] = -kOutlineHalfSize;
        start[(axis + 1) % 3] = u;
        start[(axis + 2) % 3] = v;
        end = start;
        end[axis] = kOutlineHalfSize;
        edge_start.col(edge) = start;
        edge_end.col(edge++) = end;
      }
    }
  }
  if (FLAGS_show_c3_goal) {
    // C3's goal: the rod task, a translucent rod; the legacy cube, its
    // outline; the cube and jack tasks, nothing (the LLM subgoal's triad).
    if (settings.object == "rod")
      set_object_shape(goal_path + "/object", Rgba(1, .74, .24, .3));
    else if (goal_shapes)
      meshcat->SetLineSegments(goal_path, edge_start, edge_end, 3.0,
                               Rgba(1, .74, .24, 1));
    HideByScale(meshcat.get(), goal_path);
  }
  // The table scene: the task's final cube goal (c3_final_target_state) as a
  // triad, 10 cm axes (x red, y green, z blue) at the goal pose.
  const std::string final_goal_path = "c3_final_goal";
  std::unique_ptr<drake::lcm::Subscriber<lcmt_c3_state>> final_goal;
  int64_t final_goal_count = 0;
  if (settings.table || !settings.task.empty()) {
    final_goal = std::make_unique<drake::lcm::Subscriber<lcmt_c3_state>>(
        &bus, settings.channels.c3_final_target_state_channel);
    const std::array<RotationMatrixd, 3> to_axis{RotationMatrixd::MakeYRotation(M_PI / 2),
                                                 RotationMatrixd::MakeXRotation(-M_PI / 2),
                                                 RotationMatrixd()};
    for (int axis = 0; axis < 3; ++axis) {
      const std::string path = final_goal_path + "/" + "xyz"[axis] + "-axis";
      meshcat->SetObject(path, drake::geometry::Cylinder(.004, .1),
                         Rgba(axis == 0, axis == 1, axis == 2, .8));
      meshcat->SetTransform(path, RigidTransformd(to_axis[axis], .05 * Vector3d::Unit(axis)));
    }
    HideByScale(meshcat.get(), final_goal_path);
  }
  struct OverlayMesh {
    drake::multibody::BodyIndex body;
    RigidTransformd X_BG;
    std::string path;
  };
  struct HandOverlay {
    std::string path;
    Rgba color;
    bool wireframe;
    std::vector<OverlayMesh> meshes;
  };
  HandOverlay plan_hand{plan_hand_mesh_path, plan_color, true, {}};
  HandOverlay sample_hand{sample_path + "/hand", Rgba(.1, .8, .3, .3),
                          false, {}};
  std::unique_ptr<drake::systems::Context<double>> overlay_context;
  const auto draw_hand_overlay = [&](const Eigen::Ref<const VectorXd>& q,
                                     HandOverlay& overlay) {
    if (!overlay_context) overlay_context = plant.CreateDefaultContext();
    if (overlay.meshes.empty()) {
      const auto& inspector = scene_graph->model_inspector();
      for (const auto& body : plant.GetBodyIndices(hand)) {
        const auto& link = plant.get_body(body);
        for (const auto id : plant.GetVisualGeometriesForBody(link)) {
          const auto* mesh =
              dynamic_cast<const drake::geometry::Mesh*>(&inspector.GetShape(id));
          if (!mesh) continue;
          const std::string path = overlay.path + "/" + link.name() + "/" +
                                   inspector.GetName(id);
          meshcat->SetObject(path, drake::geometry::ReadObjToTriangleSurfaceMesh(
                                       mesh->source(), mesh->scale3()),
                             overlay.color, overlay.wireframe);
          overlay.meshes.push_back({body, inspector.GetPoseInFrame(id), path});
        }
      }
    }
    plant.SetPositions(overlay_context.get(), hand, q);
    for (const auto& mesh : overlay.meshes) {
      meshcat->SetTransform(
          mesh.path, plant.EvalBodyPoseInWorld(*overlay_context,
                                               plant.get_body(mesh.body)) *
                         mesh.X_BG);
    }
  };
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
  for (const auto& path : {plan_hand_path, plan_cube_path}) {
    meshcat->SetProperty(path, "visible", FLAGS_show_c3_plan);
    HideByScale(meshcat.get(), path);
  }
  // Tip boxes: one translucent box per finger at tip_boxes/<finger>, toggled
  // by its Meshcat button.
  const std::array<Rgba, kFingers> box_colors{
      Rgba(.9, .2, .2, .15), Rgba(.95, .6, .1, .15), Rgba(.2, .7, .2, .15),
      Rgba(.2, .4, .95, .15), Rgba(.6, .3, .85, .15)};
  std::set<std::string> shown_fingers;
  const bool tip_boxes_enabled = FLAGS_show_tip_boxes != "none";
  if (FLAGS_show_tip_boxes == "all") {
    shown_fingers.insert(kFingerNames.begin(), kFingerNames.end());
  } else if (tip_boxes_enabled) {
    std::stringstream list(FLAGS_show_tip_boxes);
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
  if (tip_boxes_enabled) {
    for (int f = 0; f < kFingers; ++f) {
      box_shown[f] = shown_fingers.count(kFingerNames[f]) > 0;
      meshcat->AddButton("Tip box: " + kFingerNames[f]);
    }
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
  const auto poll_tip_boxes = [&] {
    const auto now = std::chrono::steady_clock::now();
    if (now - boxes_checked > std::chrono::seconds(1)) {
      boxes_checked = now;
      load_tip_boxes();
    }
    for (int f = 0; f < kFingers; ++f) {
      const int clicks = meshcat->GetButtonClicks("Tip box: " + kFingerNames[f]);
      if (clicks == box_clicks[f]) continue;
      if ((clicks - box_clicks[f]) % 2) {
        box_shown[f] = !box_shown[f];
        meshcat->SetProperty("tip_boxes/" + kFingerNames[f], "visible",
                             box_shown[f]);
      }
      box_clicks[f] = clicks;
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
  std::unique_ptr<systems::MeshcatFigureControls> figure;
  if (FLAGS_figure_mode) {
    std::string cube_path = vp.prefix + "/" + plant.GetModelInstanceName(cube);
    for (size_t at; (at = cube_path.find("::")) != std::string::npos;)
      cube_path.replace(at, 2, "/");
    figure = std::make_unique<systems::MeshcatFigureControls>(
        meshcat, "wuji_" + settings.hand, std::vector<std::string>{cube_path},
        FLAGS_show_c3_goal ? std::vector<std::string>{goal_path}
                           : std::vector<std::string>{});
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
  // --cube_pose_edit: the sliders' pose goes to wuji_sim whenever it changes
  // (at most every 30 ms while dragging; the sim moves the cube at once).
  const std::array<std::string, 5> kPoseSliders = {
      "cube x (mm)", "cube y (mm)", "cube roll (deg)", "cube pitch (deg)", "cube yaw (deg)"};
  std::array<double, 5> sent_pose = {1e3 * settings.initial_cube[4],
                                     1e3 * settings.initial_cube[5], 0, 0, 0};
  auto pose_sent = std::chrono::steady_clock::now();
  if (FLAGS_cube_pose_edit) {
    meshcat->AddSlider(kPoseSliders[0], -60, 60, .5, sent_pose[0]);
    meshcat->AddSlider(kPoseSliders[1], 0, 160, .5, sent_pose[1]);
    for (int i = 2; i < 5; ++i) meshcat->AddSlider(kPoseSliders[i], -180, 180, 1, 0);
    // As Meshcat rounded them to the step: only a user's change is sent.
    for (int i = 0; i < 5; ++i) sent_pose[i] = meshcat->GetSliderValue(kPoseSliders[i]);
  }
  // The task's start on the sliders: the sim's usual start (no start pose is
  // offered for it).
  const std::array<double, 5> task_sliders = sent_pose;
  // The saved default (if any) replaces it on the sliders at startup.
  const std::string pose_default_file =
      !FLAGS_cube_pose_default_file.empty() ? FLAGS_cube_pose_default_file
      : settings.task.empty()
          ? std::string("examples/wuji/parameters/cube_pose_default.yaml")
          : "examples/wuji/" + settings.task + "/parameters/cube_pose_default.yaml";
  std::array<double, 5> pose_default = task_sliders;
  constexpr char kSaveDefaultButton[] = "save cube pose as default";
  constexpr char kResetDefaultButton[] = "reset cube pose to default";
  int save_clicks = 0, reset_clicks = 0;
  if (FLAGS_cube_pose_edit) {
    if (std::filesystem::exists(pose_default_file)) {
      const auto saved = drake::yaml::LoadYamlFile<CubePoseDefault>(pose_default_file);
      const std::array<double, 5> values = {saved.x_mm, saved.y_mm, saved.roll_deg,
                                            saved.pitch_deg, saved.yaw_deg};
      for (int i = 0; i < 5; ++i) meshcat->SetSliderValue(kPoseSliders[i], values[i]);
      for (int i = 0; i < 5; ++i) pose_default[i] = meshcat->GetSliderValue(kPoseSliders[i]);
      // A running sim is not moved at startup: the default goes to the next one.
      sent_pose = pose_default;
      std::printf("[wuji_visualizer] cube pose default from %s: (%.1f, %.1f) mm, rpy (%.0f, "
                  "%.0f, %.0f) deg\n", pose_default_file.c_str(), pose_default[0],
                  pose_default[1], pose_default[2], pose_default[3], pose_default[4]);
    }
    meshcat->AddButton(kSaveDefaultButton);
    meshcat->AddButton(kResetDefaultButton);
  }
  // The buttons: save the sliders as the default (to pose_default_file), or
  // put the sliders back on it.
  const auto poll_default_buttons = [&] {
    const int save = meshcat->GetButtonClicks(kSaveDefaultButton);
    if (save != save_clicks) {
      save_clicks = save;
      for (int i = 0; i < 5; ++i) pose_default[i] = meshcat->GetSliderValue(kPoseSliders[i]);
      CubePoseDefault saved;
      saved.x_mm = pose_default[0];
      saved.y_mm = pose_default[1];
      saved.roll_deg = pose_default[2];
      saved.pitch_deg = pose_default[3];
      saved.yaw_deg = pose_default[4];
      drake::yaml::SaveYamlFile(pose_default_file, saved);
      std::printf("[wuji_visualizer] saved the cube pose default to %s: (%.1f, %.1f) mm, rpy "
                  "(%.0f, %.0f, %.0f) deg\n", pose_default_file.c_str(), pose_default[0],
                  pose_default[1], pose_default[2], pose_default[3], pose_default[4]);
      std::fflush(stdout);
    }
    const int reset = meshcat->GetButtonClicks(kResetDefaultButton);
    if (reset != reset_clicks) {
      reset_clicks = reset;
      for (int i = 0; i < 5; ++i) meshcat->SetSliderValue(kPoseSliders[i], pose_default[i]);
    }
  };
  const auto poll_pose_edit = [&] {
    std::array<double, 5> pose;
    for (int i = 0; i < 5; ++i) pose[i] = meshcat->GetSliderValue(kPoseSliders[i]);
    const auto now = std::chrono::steady_clock::now();
    if (pose == sent_pose || now - pose_sent < std::chrono::milliseconds(30)) return;
    lcmt_c3_state request{};
    request.utime = std::chrono::duration_cast<std::chrono::microseconds>(
                        std::chrono::system_clock::now().time_since_epoch())
                        .count();
    request.num_states = 5;
    request.state = {static_cast<float>(pose[0] / 1e3), static_cast<float>(pose[1] / 1e3),
                     static_cast<float>(pose[2]), static_cast<float>(pose[3]),
                     static_cast<float>(pose[4])};
    request.state_names = {"cube_x", "cube_y", "cube_roll_degrees", "cube_pitch_degrees",
                           "cube_yaw_degrees"};
    drake::lcm::Publish(&bus, kSimEditRequestChannel, request);
    sent_pose = pose;
    pose_sent = now;
  };
  // --cube_pose_edit while no sim runs (no hand state for 0.3 s): the
  // visualizer places the cube itself (CubePlacer, as wuji_sim does) and
  // moves the fingers clear (IK on a worker thread, 0.2 s after the sliders
  // stop), and draws that. At any time, the sliders' start (once off the
  // task's start) goes out at 10 Hz for the next wuji_sim
  // --start_pose_from_visualizer.
  std::unique_ptr<CubePlacer> placer;
  std::unique_ptr<JointRepositionPlanner> preview_planner;
  if (FLAGS_cube_pose_edit) {
    placer = std::make_unique<CubePlacer>(settings);
    preview_planner = std::make_unique<JointRepositionPlanner>(settings);
  }
  // Offered to the next sim (and drawn here) while off the task's start.
  const std::array<double, 5> start_sliders = task_sliders;
  std::array<double, 5> placed_sliders = start_sliders;
  VectorXd preview_cube = settings.initial_cube, preview_q = settings.initial_q;
  bool preview_valid = true, hand_done = true, preview_dirty = false;
  std::future<JointRepositionPlanner::Clearance> ik_job;
  VectorXd ik_cube;
  auto slider_changed = std::chrono::steady_clock::now();
  auto start_sent = slider_changed;
  int64_t hand_count = 0;
  auto hand_heard = slider_changed - std::chrono::hours(1);
  const auto poll_preview = [&] {
    using Clock = std::chrono::steady_clock;
    const auto now = Clock::now();
    if (state.count() != hand_count) {
      hand_count = state.count();
      hand_heard = now;
    }
    std::array<double, 5> sliders;
    for (int i = 0; i < 5; ++i) sliders[i] = meshcat->GetSliderValue(kPoseSliders[i]);
    if (sliders != placed_sliders) {
      placed_sliders = sliders;
      slider_changed = now;
      preview_dirty = true;
      if (sliders == start_sliders) {
        preview_cube = settings.initial_cube;
        preview_q = settings.initial_q;
        preview_valid = hand_done = true;
      } else {
        const auto placed = placer->Place(1e-3 * sliders[0], 1e-3 * sliders[1], sliders[2],
                                          sliders[3], sliders[4], FLAGS_edit_drop);
        preview_valid = placed.has_value();
        hand_done = false;
        if (placed) preview_cube = *placed;
        else
          std::printf("[wuji_visualizer] cube (%.1f, %.1f) mm is not over the palm\n",
                      sliders[0], sliders[1]);
      }
    }
    if (ik_job.valid() && ik_job.wait_for(std::chrono::seconds(0)) == std::future_status::ready) {
      auto clear = ik_job.get();
      if (!hand_done && preview_valid && ik_cube == preview_cube) {
        preview_q = clear.q;
        hand_done = preview_dirty = true;
      }
    }
    if (!ik_job.valid() && !hand_done && preview_valid &&
        now - slider_changed > std::chrono::milliseconds(200)) {
      ik_cube = preview_cube;
      ik_job = std::async(std::launch::async, [&planner = *preview_planner, &settings,
                                               cube = preview_cube] {
        return planner.ClearOfCube(settings.initial_q, settings.initial_cube, cube, .001, 2.);
      });
    }
    // Draw it while no sim runs.
    if (preview_dirty && preview_valid && now - hand_heard > std::chrono::milliseconds(300)) {
      preview_dirty = false;
      auto& root = simulator.get_mutable_context();
      auto& hand_message = diagram->GetMutableSubsystemContext(*hand_sub, &root)
                               .get_mutable_abstract_state<lcmt_robot_output>(0);
      for (int i = 0; i < 20 && i < int(hand_message.position.size()); ++i)
        hand_message.position[i] = preview_q[i];
      auto& cube_message = diagram->GetMutableSubsystemContext(*cube_sub, &root)
                               .get_mutable_abstract_state<lcmt_object_state>(0);
      cube_message.position.assign(preview_cube.data(), preview_cube.data() + 7);
      std::fill(cube_message.velocity.begin(), cube_message.velocity.end(), 0.);
    }
    if (sliders != start_sliders && preview_valid &&
        now - start_sent > std::chrono::milliseconds(100)) {
      start_sent = now;
      lcmt_c3_state start{};
      start.utime = std::chrono::duration_cast<std::chrono::microseconds>(
                        std::chrono::system_clock::now().time_since_epoch())
                        .count();
      start.state = {static_cast<float>(sliders[0] / 1e3), static_cast<float>(sliders[1] / 1e3),
                     static_cast<float>(sliders[2]), static_cast<float>(sliders[3]),
                     static_cast<float>(sliders[4])};
      start.state_names = {"cube_x", "cube_y", "cube_roll_degrees", "cube_pitch_degrees",
                           "cube_yaw_degrees"};
      if (hand_done) {
        for (int i = 0; i < 7; ++i) {
          start.state.push_back(static_cast<float>(preview_cube[i]));
          start.state_names.push_back("cube_q" + std::to_string(i));
        }
        for (int i = 0; i < 20; ++i) {
          start.state.push_back(static_cast<float>(preview_q[i]));
          start.state_names.push_back("hand_q" + std::to_string(i));
        }
      }
      start.num_states = start.state.size();
      drake::lcm::Publish(&bus, kSimStartPoseChannel, start);
    }
  };
  int64_t subgoal_count = 0, plan_count = 0, object_plan_count = 0,
          c3_goal_count = 0;
  int tip_knots = 0, tip_knots_created = 0;
  int cube_knots = 0, cube_knots_created = 0;
  double hand_plan_time = -1, cube_plan_time = -1;
  bool hand_plan_visible = false, cube_plan_visible = false;
  const auto tip_knot_path = [&](int k) {
    return plan_hand_path + "/knot_" + std::to_string(k);
  };
  const auto poll_hand_plan = [&] {
    if (plan.count() == plan_count) return;
    plan_count = plan.count();
    hand_plan_time = -1;
    const LcmTrajectory actor(plan.message().saved_traj);
    const bool joint = actor.HasTrajectory("joint_position_target");
    const std::string name =
        joint ? "joint_position_target" : "end_effector_position_target";
    if (!actor.HasTrajectory(name)) return;

    const MatrixXd& knots = actor.GetTrajectory(name).datapoints;
    const int n = knots.cols();
    const int expected_rows = joint ? 2 * kJoints : 6 * kFingers;
    if (n == 0 || knots.rows() != expected_rows || !knots.allFinite()) return;
    if (joint) {
      draw_hand_overlay(knots.col(n - 1).head(kJoints), plan_hand);
      meshcat->SetTransform(plan_hand_mesh_path, RigidTransformd());
    } else {
      if (!plan_hand.meshes.empty())
        HideByScale(meshcat.get(), plan_hand_mesh_path);
      for (int k = 0; k < n; ++k) {
        const std::string knot = tip_knot_path(k);
        for (int f = 0; f < kFingers; ++f) {
          const std::string path = knot + "/" + kFingerNames[f];
          if (k >= tip_knots_created)
            meshcat->SetObject(
                path, drake::geometry::Sphere(FLAGS_plan_sphere_radius),
                Rgba(1, .55, 0, .7 - .45 * k / std::max(1, n - 1)));
          meshcat->SetTransform(
              path, RigidTransformd(Vector3d(knots.block<3, 1>(3 * f, k))));
        }
        if (k >= tip_knots && k < tip_knots_created)
          meshcat->SetTransform(knot, RigidTransformd());
      }
      tip_knots_created = std::max(tip_knots_created, n);
    }
    const int visible_knots = joint ? 0 : n;
    for (int k = visible_knots; k < tip_knots; ++k)
      HideByScale(meshcat.get(), tip_knot_path(k));
    tip_knots = visible_knots;
    hand_plan_time = plan.message().utime * 1e-6;
  };
  const auto cube_knot_path = [&](int k) {
    return plan_cube_path + "/knot_" + std::to_string(k);
  };
  const auto poll_cube_plan = [&] {
    if (object_plan.count() == object_plan_count) return;
    object_plan_count = object_plan.count();
    cube_plan_time = -1;
    const LcmTrajectory object(object_plan.message().saved_traj);
    if (!object.HasTrajectory("object_position_target_0") ||
        !object.HasTrajectory("object_orientation_target_0")) return;

    const auto& p = object.GetTrajectory("object_position_target_0");
    const auto& o = object.GetTrajectory("object_orientation_target_0");
    const int n = o.datapoints.cols();
    if (n == 0 || p.datapoints.rows() < 3 || p.datapoints.cols() != n ||
        !p.datapoints.allFinite() || o.datapoints.rows() != 4 ||
        !o.datapoints.allFinite() ||
        (o.datapoints.colwise().norm().array() <= 1e-6).any()) return;

    const auto rotation = [&](int k) {
      return Eigen::Quaterniond(o.datapoints(0, k), o.datapoints(1, k),
                                o.datapoints(2, k), o.datapoints(3, k)).normalized();
    };
    // Fade later poses as in the sampling C3 object trajectory display.
    for (int k = 0; k < n; ++k) {
      const std::string path = cube_knot_path(k);
      const double alpha = .5 - .4 * k / std::max(1, n - 1);
      if (k >= cube_knots_created)
        set_object_shape(path, Rgba(1, .55, 0, alpha));
      else if (n != cube_knots)
        meshcat->SetProperty(path, "opacity", alpha);
      meshcat->SetTransform(
          path, RigidTransformd(rotation(k), p.datapoints.col(k).head<3>()));
    }
    for (int k = n; k < cube_knots; ++k)
      HideByScale(meshcat.get(), cube_knot_path(k));
    cube_knots = n;
    cube_knots_created = std::max(cube_knots_created, n);
    if (FLAGS_omega_arrow_scale > 0 && n >= 2 &&
        o.time_vector.size() == n && o.time_vector(1) > o.time_vector(0)) {
      const double dt = o.time_vector(1) - o.time_vector(0);
      const Eigen::AngleAxisd turn(rotation(1) * rotation(0).inverse());
      draw_arrow(plan_omega_path, p.datapoints.col(0).head<3>(),
                 turn.angle() / dt * turn.axis(), Rgba(1, .45, 0, .9));
    } else if (arrows.count(plan_omega_path)) {
      HideByScale(meshcat.get(), plan_omega_path);
    }
    cube_plan_time = object_plan.message().utime * 1e-6;
  };
  const auto update_plan_visibility = [&](const std::string& path,
                                          double time, bool* visible) {
    // Shrink each overlay independently when its plan expires or the sim
    // resets, leaving the user's Scene checkboxes in place.
    const double age = state.count() ? state.message().utime * 1e-6 - time
                                     : std::numeric_limits<double>::infinity();
    const bool fresh = time >= 0 && age >= -.3 && age < .3;
    if (fresh == *visible) return;
    *visible = fresh;
    if (fresh)
      meshcat->SetTransform(path, RigidTransformd());
    else
      HideByScale(meshcat.get(), path);
  };
  const auto draw_c3_goal = [&](const lcmt_c3_state& message) {
    // The cube pose follows 15 fingertip coordinates or 20 joints.
    const int offset = message.num_states == 43 ? 15 : message.num_states == 53 ? 20 : -1;
    if (offset >= 0 && message.state.size() == size_t(message.num_states)) {
      const Eigen::Quaterniond q(message.state[offset], message.state[offset + 1],
                                 message.state[offset + 2], message.state[offset + 3]);
      const Vector3d position(message.state[offset + 4], message.state[offset + 5],
                              message.state[offset + 6]);
      if (q.coeffs().allFinite() && q.norm() > .5 && position.allFinite()) {
        meshcat->SetTransform(goal_path, RigidTransformd(q.normalized(), position));
        return;
      }
    }
    HideByScale(meshcat.get(), goal_path);
  };
  // C3 inspector (--c3_inspection_channel): every C3 solve's ADMM QPs, C3
  // solution, LCS rollout and mode-fixed QP. The hand at each knot is drawn
  // translucent in the layer's color from decimated copies of its visual
  // meshes (<mesh>_inspector.obj, helpers/make_inspector_meshes.py; else the
  // mesh's convex hull): the full meshes are ~225k triangles a hand, too many
  // to repeat per knot and layer.
  systems::C3Inspector::Config inspector_config;
  inspector_config.lcm_url = FLAGS_lcm_url;
  inspector_config.object_model_files = {object_model};
  // The cube weighs 0.21 N: a 0.1 N contact force draws 4 cm.
  inspector_config.force_scale = .4;
  inspector_config.force_radius = .001;
  if (!FLAGS_c3_inspection_channel.empty()) {
    const auto bodies = plant.GetBodyIndices(hand);
    const auto& geometry = scene_graph->model_inspector();
    for (size_t b = 0; b < bodies.size(); ++b) {
      const auto& body = plant.get_body(bodies[b]);
      for (const auto id : plant.GetVisualGeometriesForBody(body)) {
        const auto* mesh = dynamic_cast<const drake::geometry::Mesh*>(&geometry.GetShape(id));
        if (!mesh) continue;
        systems::C3Inspector::Config::ActorMesh actor;
        actor.body = b;
        actor.X_BG = geometry.GetPoseInFrame(id).GetAsMatrix4();
        const std::string source = mesh->source().path().string();
        const std::string light = source.substr(0, source.size() - 4) + "_inspector.obj";
        if (source.size() > 4 && std::filesystem::exists(light)) {
          actor.mesh = std::make_shared<const drake::geometry::TriangleSurfaceMesh<double>>(
              drake::geometry::ReadObjToTriangleSurfaceMesh(light, mesh->scale3()));
          inspector_config.actor_meshes.push_back(std::move(actor));
          continue;
        }
        const auto& hull = mesh->GetConvexHull();
        std::vector<drake::geometry::SurfaceTriangle> triangles;
        for (int e = 0; e < hull.num_elements(); ++e) {
          const auto polygon = hull.element(e);
          for (int v = 1; v + 1 < polygon.num_vertices(); ++v)
            triangles.emplace_back(polygon.vertex(0), polygon.vertex(v), polygon.vertex(v + 1));
        }
        std::vector<Vector3d> vertices;
        for (int v = 0; v < hull.num_vertices(); ++v) vertices.push_back(hull.vertex(v));
        actor.mesh = std::make_shared<const drake::geometry::TriangleSurfaceMesh<double>>(
            std::move(triangles), std::move(vertices));
        inspector_config.actor_meshes.push_back(std::move(actor));
      }
    }
    auto fk_context = std::shared_ptr<drake::systems::Context<double>>(
        plant.CreateDefaultContext());
    inspector_config.actor_body_poses = [&plant, hand, bodies,
                                         fk_context](const VectorXd& q) {
      std::vector<Eigen::Matrix4d> poses;
      if (q.size() != plant.num_positions(hand)) return poses;
      plant.SetPositions(fk_context.get(), hand, q);
      for (const auto b : bodies)
        poses.push_back(
            plant.EvalBodyPoseInWorld(*fk_context, plant.get_body(b)).GetAsMatrix4());
      return poses;
    };
  }
  const auto inspector =
      systems::MakeC3InspectorFromFlags(meshcat, inspector_config);
  simulator.set_monitor([&](const drake::systems::Context<double>&) {
    if (inspector) inspector->Poll();
    if (figure) figure->Poll();
    if (yaw_edit) poll_yaw_edit();
    if (FLAGS_cube_pose_edit) poll_pose_edit();
    if (tip_boxes_enabled) poll_tip_boxes();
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
    if (final_goal && final_goal->count() != final_goal_count) {
      final_goal_count = final_goal->count();
      const auto& message = final_goal->message();
      const int offset = message.num_states == 43 ? 15 : message.num_states == 53 ? 20 : -1;
      bool drawn = false;
      if (offset >= 0 && message.state.size() == size_t(message.num_states)) {
        const Eigen::Quaterniond q(message.state[offset], message.state[offset + 1],
                                   message.state[offset + 2], message.state[offset + 3]);
        const Vector3d position(message.state[offset + 4], message.state[offset + 5],
                                message.state[offset + 6]);
        if (q.coeffs().allFinite() && q.norm() > .5 && position.allFinite()) {
          meshcat->SetTransform(final_goal_path, RigidTransformd(q.normalized(), position));
          drawn = true;
        }
      }
      if (!drawn) HideByScale(meshcat.get(), final_goal_path);
    }
    if (FLAGS_show_c3_goal && c3_goal.count() != c3_goal_count) {
      c3_goal_count = c3_goal.count();
      draw_c3_goal(c3_goal.message());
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
    if (llm_sample.count() != sample_count) {
      sample_count = llm_sample.count();
      const auto& message = llm_sample.message();
      if (message.num_states == kJoints && message.state.size() == kJoints) {
        const Eigen::Map<const Eigen::VectorXf> q(message.state.data(), kJoints);
        if (q.allFinite() && !q.isZero()) {
          draw_hand_overlay(q.cast<double>().eval(), sample_hand);
        }
      }
    }
    poll_hand_plan();
    poll_cube_plan();
    update_plan_visibility(plan_hand_path, hand_plan_time, &hand_plan_visible);
    update_plan_visibility(plan_cube_path, cube_plan_time, &cube_plan_visible);
    return drake::systems::EventStatus::Succeeded();
  });
  std::cout << meshcat->web_url() << std::endl;
  // In steps, so the cube pose preview can write the drawn state between them.
  while (simulator.get_context().get_time() < FLAGS_duration) {
    simulator.AdvanceTo(std::min(FLAGS_duration, simulator.get_context().get_time() + .01));
    if (FLAGS_cube_pose_edit) {
      poll_default_buttons();
      poll_preview();
    }
  }
  return 0;
}
}  // namespace dairlib::wuji

int main(int argc, char** argv) { return dairlib::wuji::DoMain(argc, argv); }
