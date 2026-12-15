#include <c3/lcmt_contact_forces.hpp>
#include <dairlib/lcmt_c3_state.hpp>
#include <dairlib/lcmt_sample_buffer.hpp>
#include <dairlib/lcmt_timestamped_saved_traj.hpp>
#include <gflags/gflags.h>

#include "common/eigen_utils.h"
#include "common/find_resource.h"
#include "dairlib/lcmt_robot_output.hpp"
#include "examples/sampling_c3/c3_mode_visualizer.h"
#include "examples/sampling_c3/parameter_headers/lcm_channels.h"
#include "examples/sampling_c3/parameter_headers/sampling_c3_controller_params.h"
#include "examples/sampling_c3/parameter_headers/sampling_c3_options.h"
#include "examples/sampling_c3/parameter_headers/sampling_params.h"
#include "examples/sampling_c3/parameter_headers/visualizer_params.h"
#include "examples/sampling_c3/sampling_c3_utils.h"
#include "multibody/com_pose_system.h"
#include "multibody/multibody_utils.h"
#include "multibody/visualization_utils.h"
#include "systems/franka_kinematics.h"
#include "systems/primitives/subvector_pass_through.h"
#include "systems/robot_lcm_systems.h"
#include "systems/primitives/object_pose_noise.h"
#include "systems/visualization/goal_object_ghost.h"
#include "systems/visualization/c3_inspector.h"
#include "systems/visualization/meshcat_hide.h"
#include "systems/visualization/meshcat_figure_controls.h"
#include "systems/visualization/noisy_object_state_visualizer.h"
#include "systems/visualization/object_state_triad.h"
#include "systems/senders/sample_buffer_to_point_cloud.h"
#include "systems/system_utils.h"
#include "systems/trajectory_optimization/lcm_trajectory_systems.h"
#include "systems/visualization/lcm_visualization_systems.h"

#include "drake/common/find_resource.h"
#include "drake/common/text_logging.h"
#include "drake/common/yaml/yaml_io.h"
#include "drake/geometry/drake_visualizer.h"
#include "drake/geometry/meshcat_point_cloud_visualizer.h"
#include "drake/geometry/meshcat_visualizer.h"
#include "drake/geometry/meshcat_visualizer_params.h"
#include "drake/geometry/proximity/obj_to_surface_mesh.h"
#include "drake/multibody/parsing/parser.h"
#include "drake/systems/analysis/simulator.h"
#include "drake/systems/framework/diagram_builder.h"
#include "drake/systems/lcm/lcm_interface_system.h"
#include "drake/systems/lcm/lcm_subscriber_system.h"
#include "drake/systems/primitives/multiplexer.h"
#include "drake/systems/rendering/multibody_position_to_geometry_pose.h"

namespace dairlib {

using Eigen::MatrixXd;
using Eigen::Vector3d;
using Eigen::VectorXd;

using dairlib::systems::ObjectStateReceiver;
using dairlib::systems::RobotOutputReceiver;
using dairlib::systems::SubvectorPassThrough;
using drake::geometry::DrakeVisualizer;
using drake::geometry::MeshcatPointCloudVisualizer;
using drake::geometry::SceneGraph;
using drake::geometry::Sphere;
using drake::math::RigidTransformd;
using drake::multibody::ModelInstanceIndex;
using drake::multibody::MultibodyPlant;
using drake::multibody::RigidBody;
using drake::multibody::SpatialInertia;
using drake::multibody::UnitInertia;
using drake::systems::Simulator;
using drake::systems::lcm::LcmSubscriberSystem;
using drake::systems::rendering::MultibodyPositionToGeometryPose;

using drake::math::RigidTransform;
using drake::multibody::AddMultibodyPlantSceneGraph;
using drake::multibody::Parser;
using drake::systems::DiagramBuilder;

DEFINE_bool(is_simulation, true, "True for simulation, false for hardware");
DEFINE_string(demo_name, "jacktoy",
              "Name for the demo, used when building filepaths for output.");
DEFINE_int32(meshcat_port, 0,
             "Meshcat port (0: Drake's default, the first free port from 7000)");
DEFINE_double(figure_incline_shade, 0.85,
              "Figure mode, block_ramp: the ramp's inclines are drawn in its "
              "color times this factor.");
DEFINE_string(lcm_url, "udpm://239.255.76.67:7667?ttl=0",
              "LCM URL with IP, port, and TTL settings");

namespace {

// Passes the noisy (measured) object state through only while it is fresh:
// within 0.5 s of the true object state's sim time. A run without pose noise
// publishes no noisy state, so the last one from an earlier run would
// otherwise stay drawn; an empty message hides the overlay.
class FreshMeasurementGate : public drake::systems::LeafSystem<double> {
 public:
  FreshMeasurementGate() {
    this->DeclareAbstractInputPort("measured",
                                   drake::Value<dairlib::lcmt_object_state>{});
    this->DeclareAbstractInputPort("reference",
                                   drake::Value<dairlib::lcmt_object_state>{});
    this->DeclareAbstractOutputPort("fresh_measured",
                                    &FreshMeasurementGate::Calc);
  }

 private:
  void Calc(const drake::systems::Context<double>& context,
            dairlib::lcmt_object_state* output) const {
    const auto& measured =
        this->get_input_port(0).Eval<dairlib::lcmt_object_state>(context);
    const auto& reference =
        this->get_input_port(1).Eval<dairlib::lcmt_object_state>(context);
    const bool fresh = measured.utime > 0 && reference.utime > 0 &&
                       std::abs(measured.utime - reference.utime) <= 500000;
    *output = fresh ? measured : dairlib::lcmt_object_state{};
  }
};


// Draws the LLM-selected sample (lcmt_c3_state with 3 entries per end
// effector, published by the LLM query scripts) as a translucent
// end-effector-sized sphere. An all-zero sample is the scripts' "cleared"
// message, so it and an absent message hide the marker.
class LlmSampleDrawer : public drake::systems::LeafSystem<double> {
 public:
  LlmSampleDrawer(std::shared_ptr<drake::geometry::Meshcat> meshcat,
                  double radius, const drake::geometry::Rgba& color,
                  double period, std::string path = "llm_sample")
      : meshcat_(std::move(meshcat)), radius_(radius), color_(color),
        path_(std::move(path)) {
    this->DeclareAbstractInputPort("lcmt_c3_state",
                                   drake::Value<dairlib::lcmt_c3_state>{});
    this->DeclarePeriodicPublishEvent(period, 0, &LlmSampleDrawer::Draw);
  }

 private:
  drake::systems::EventStatus Draw(
      const drake::systems::Context<double>& context) const {
    const auto& msg =
        this->get_input_port(0).Eval<dairlib::lcmt_c3_state>(context);
    const int count =
        msg.utime > 0 ? std::min<int>(msg.num_states, msg.state.size()) / 3
                      : 0;
    for (int i = 0; i < std::max(count, drawn_); ++i) {
      const std::string path = path_ + "/" + std::to_string(i);
      Vector3d position = Vector3d::Zero();
      if (i < count)
        position << msg.state[3 * i], msg.state[3 * i + 1],
            msg.state[3 * i + 2];
      const bool show = i < count && position.allFinite() &&
                        !position.isZero(1e-12);
      if (i >= drawn_) {
        meshcat_->SetObject(path, Sphere(radius_), color_);
        drawn_ = i + 1;
      }
      // Hidden by scale, never by "visible": the checkbox is the user's.
      if (show)
        meshcat_->SetTransform(path, RigidTransformd(position));
      else
        systems::HideByScale(meshcat_.get(), path);
    }
    return drake::systems::EventStatus::Succeeded();
  }

  std::shared_ptr<drake::geometry::Meshcat> meshcat_;
  const double radius_;
  const drake::geometry::Rgba color_;
  const std::string path_;
  mutable int drawn_ = 0;
};

// Draws the sample buffer's point cloud (PointCloudFromSampleBuffer: cost
// colors) as one sphere per point, created once and then only moved, hidden by
// scale and recolored through the "color" property. Drake's
// MeshcatPointCloudVisualizer re-sends the cloud (SetObject) every publish,
// which resets the user's Scene checkbox.
class SampleBufferSpheres : public drake::systems::LeafSystem<double> {
 public:
  SampleBufferSpheres(std::shared_ptr<drake::geometry::Meshcat> meshcat,
                      std::string path, double radius, double period)
      : meshcat_(std::move(meshcat)), path_(std::move(path)), radius_(radius) {
    this->DeclareAbstractInputPort(
        "cloud", drake::Value<drake::perception::PointCloud>());
    this->DeclarePeriodicPublishEvent(period, 0, &SampleBufferSpheres::Draw);
  }

 private:
  drake::systems::EventStatus Draw(
      const drake::systems::Context<double>& context) const {
    const auto& cloud =
        this->get_input_port(0).Eval<drake::perception::PointCloud>(context);
    const int n = cloud.size();
    for (int i = 0; i < std::max(n, created_); ++i) {
      const std::string path = path_ + "/" + std::to_string(i);
      if (i >= created_) {
        meshcat_->SetObject(path, Sphere(radius_),
                            drake::geometry::Rgba(1, 1, 1, 1));
        created_ = i + 1;
      }
      if (i >= n || !cloud.xyz(i).allFinite()) {
        systems::HideByScale(meshcat_.get(), path);
        continue;
      }
      meshcat_->SetTransform(path,
                             RigidTransformd(Vector3d(cloud.xyz(i).cast<double>())));
      if (cloud.has_rgbs()) {
        const auto rgb = cloud.rgb(i);
        meshcat_->SetProperty(path + "/<object>", "color",
                              std::vector<double>{rgb[0] / 255.0, rgb[1] / 255.0,
                                                  rgb[2] / 255.0, 1.0});
      }
    }
    return drake::systems::EventStatus::Succeeded();
  }

  std::shared_ptr<drake::geometry::Meshcat> meshcat_;
  const std::string path_;
  const double radius_;
  mutable int created_ = 0;
};

// Figure mode: replaces the illustration of the mesh visual `visual_name`
// (e.g. the block ramp's single-colored ramp.obj) with a Meshcat drawing at
// `path` in which faces inclined from the mesh's x-y plane by more than ~3 and
// less than ~84 degrees are darkened by `shade`. Visualizer-only: the model
// files (which an LLM prompt may quote) are untouched.
void ShadeInclinedFaces(const MultibodyPlant<double>& plant,
                        SceneGraph<double>* scene_graph,
                        drake::geometry::Meshcat* meshcat,
                        const std::string& visual_name,
                        const std::string& path, double shade) {
  const auto& inspector = scene_graph->model_inspector();
  const auto context = plant.CreateDefaultContext();
  for (drake::multibody::BodyIndex b(0); b < plant.num_bodies(); ++b) {
    for (const auto id : inspector.GetGeometries(
             plant.GetBodyFrameIdOrThrow(b), drake::geometry::Role::kIllustration)) {
      const std::string& name = inspector.GetName(id);
      const auto* mesh_shape =
          dynamic_cast<const drake::geometry::Mesh*>(&inspector.GetShape(id));
      if (!mesh_shape || name.size() < visual_name.size() ||
          name.compare(name.size() - visual_name.size(), visual_name.size(),
                       visual_name) != 0)
        continue;
      const auto mesh = drake::geometry::ReadObjToTriangleSurfaceMesh(
          mesh_shape->source(), mesh_shape->scale3());
      drake::geometry::Rgba color(0.7, 0.7, 0.7, 1);
      if (const auto* props = inspector.GetIllustrationProperties(id))
        color = props->GetPropertyOrDefault("phong", "diffuse", color);
      // One vertex per triangle corner: unshared vertices keep the edges
      // sharp (Meshcat averages normals over shared vertices).
      std::vector<Eigen::Vector3d> vertices[2];
      for (int t = 0; t < mesh.num_triangles(); ++t) {
        const double nz = std::abs(mesh.face_normal(t).z());
        const int inclined = nz > 0.05 && nz < 0.995;
        for (int j = 0; j < 3; ++j)
          vertices[inclined].push_back(mesh.vertex(mesh.element(t).vertex(j)));
      }
      for (const int inclined : {0, 1}) {
        const int n = vertices[inclined].size();
        if (n == 0) continue;
        Eigen::Matrix3Xd v(3, n);
        Eigen::Matrix3Xi f(3, n / 3);
        for (int i = 0; i < n; ++i) v.col(i) = vertices[inclined][i];
        for (int i = 0; i < n / 3; ++i) f.col(i) << 3 * i, 3 * i + 1, 3 * i + 2;
        const double k = inclined ? shade : 1.0;
        meshcat->SetTriangleMesh(
            path + (inclined ? "/inclines" : "/flats"), v, f,
            drake::geometry::Rgba(k * color.r(), k * color.g(), k * color.b(),
                                  color.a()));
      }
      meshcat->SetTransform(path, plant.get_body(b).EvalPoseInWorld(*context) *
                                      inspector.GetPoseInFrame(id));
      scene_graph->RemoveRole(*plant.get_source_id(), id,
                              drake::geometry::Role::kIllustration);
    }
  }
}

}  // namespace

int do_main(int argc, char* argv[]) {
  gflags::ParseCommandLineFlags(&argc, &argv, true);

  // Load parameters.
  std::string controller_params_path =
      "examples/sampling_c3/" + FLAGS_demo_name +
      "/parameters/sampling_c3_controller_params.yaml";
  SamplingC3ControllerParams controller_params =
      drake::yaml::LoadYamlFile<SamplingC3ControllerParams>(
          controller_params_path);
  SamplingC3VisualizerParams vis_params =
      drake::yaml::LoadYamlFile<SamplingC3VisualizerParams>(
          controller_params.vis_params_file);
  // Figure mode draws everything, each behind a GUI show/hide switch that
  // starts off: a figure starts as just the scene, the robot, the object(s)
  // and their goal outline. The current and best force drawers share their
  // Meshcat paths, so those two keep their YAML settings. So do the
  // center-of-mass plan drawers: they read a single "object_position_target"
  // trajectory, but the controller publishes "object_position_target_<i>", and
  // they throw on the first plan they receive.
  if (FLAGS_figure_mode)
    vis_params.visualize_c3_workspace = vis_params.visualize_c3_state =
        vis_params.visualize_is_c3_mode =
            vis_params.visualize_sample_locations =
                vis_params.visualize_sample_buffer =
                    vis_params.visualize_execution_plan =
                        vis_params.visualize_c3_plan_curr =
                            vis_params.visualize_c3_plan_best = true;
  SamplingC3Options sampling_c3_options = controller_params.sampling_c3_options;
  SamplingParams sampling_params = controller_params.sampling_params;
  std::string lcm_channels_file =
      FLAGS_is_simulation ? controller_params.lcm_channels_simulation_file
                          : controller_params.lcm_channels_hardware_file;
  SamplingC3LcmChannels lcm_channel_params =
      drake::yaml::LoadYamlFile<SamplingC3LcmChannels>(lcm_channels_file);

  drake::systems::DiagramBuilder<double> builder;

  SceneGraph<double>& scene_graph = *builder.AddSystem<SceneGraph>();
  scene_graph.set_name("scene_graph");

  // Build the visualizer plant.
  MultibodyPlant<double> plant(0.0);
  const bool is_3d_printer_demo = FLAGS_demo_name == "3d_printer";
  const bool is_block_ramp_demo = FLAGS_demo_name == "block_ramp";
  ModelInstanceIndex franka_index = AddFrankaToPlant(
      &plant, &scene_graph, true, true,
      sampling_c3_options.include_walls && !is_3d_printer_demo &&
          !is_block_ramp_demo);
  if (is_3d_printer_demo) {
    Add3DPrinterRampToFrankaPlant(&plant, &scene_graph);
  }
  if (is_block_ramp_demo) {
    AddBlockRampToFrankaPlant(&plant, &scene_graph);
  }
  if (FLAGS_demo_name == "T_in_hole") {
    AddTInHoleToFrankaPlant(&plant, &scene_graph);
  }

  // Getting vector of object indices for all objects
  std::vector<ModelInstanceIndex> object_indices_plant =
      AddObjectsToPlant(&plant, &scene_graph, vis_params.object_vis_models);
  plant.Finalize();

  // Create a Franka-only plant.
  MultibodyPlant<double> plant_franka(0.0);
  ModelInstanceIndex franka_index0 =
      AddFrankaToPlant(&plant_franka, nullptr, true, false);
  plant_franka.Finalize();
  auto franka_context = plant_franka.CreateDefaultContext();

  std::cout << "Franka index plant: " << franka_index << std::endl;
  std::cout << "Franka index plant_franka: " << franka_index0 << std::endl;

  // Create an object-only plant.
  MultibodyPlant<double> plant_object(0.0);
  std::vector<ModelInstanceIndex> object_indices =
      AddObjectsToPlant(&plant_object, nullptr, vis_params.object_vis_models);
  plant_object.Finalize();
  auto object_context = plant_object.CreateDefaultContext();

  std::cout << std::endl;

  std::cout << "Object_plant num_pos: " << plant_object.num_positions()
            << std::endl;
  std::cout << "Object_plant num_velo: " << plant_object.num_velocities()
            << std::endl;

  // std::this_thread::sleep_for(std::chrono::seconds(15));

  auto lcm =
      builder.AddSystem<drake::systems::lcm::LcmInterfaceSystem>(FLAGS_lcm_url);
  auto franka_state_receiver =
      builder.AddSystem<RobotOutputReceiver>(plant, franka_index);

  // Duplicating object state reciever for each object
  std::vector<ObjectStateReceiver*> object_state_receivers;
  for (ModelInstanceIndex obj_index : object_indices_plant) {
    object_state_receivers.push_back(
        builder.AddSystem<ObjectStateReceiver>(plant, obj_index));
  }

  auto franka_passthrough = builder.AddSystem<SubvectorPassThrough>(
      franka_state_receiver->get_output_port(0).size(), 0,
      plant.num_positions(franka_index));
  auto robot_time_passthrough = builder.AddSystem<SubvectorPassThrough>(
      franka_state_receiver->get_output_port(0).size(),
      franka_state_receiver->get_output_port(0).size() - 1, 1);

  // Duplicating passthrough for each object
  std::vector<SubvectorPassThrough<double>*> tray_passthroughs;
  for (int i = 0; i < object_state_receivers.size(); i++) {
    tray_passthroughs.push_back(builder.AddSystem<SubvectorPassThrough>(
        object_state_receivers.at(i)->get_output_port(0).size(), 0,
        plant.num_positions(object_indices_plant.at(i))));
  }

  std::vector<int> input_sizes = {plant.num_positions(franka_index)};
  for (ModelInstanceIndex obj_index : object_indices_plant) {
    input_sizes.push_back(plant.num_positions(obj_index));
  }

  auto mux =
      builder.AddSystem<drake::systems::Multiplexer<double>>(input_sizes);
  auto reduced_order_model_receiver =
      builder.AddSystem<systems::FrankaKinematics>(
          plant_franka, franka_context.get(), plant_object,
          object_context.get(), kEndEffectorName, controller_params.base_names,
          false);

  builder.Connect(franka_state_receiver->get_output_port(),
                  reduced_order_model_receiver->get_input_port_franka_state());

  std::vector<const drake::systems::InputPort<double>*> ro_model_object_inputs =
      reduced_order_model_receiver->get_input_ports_object_state();
  for (int i = 0; i < object_state_receivers.size(); i++) {
    builder.Connect(object_state_receivers.at(i)->get_output_port(),
                    *(ro_model_object_inputs.at(i)));
  }
  std::cout << "After loop?" << std::endl;

  // LCM subscribers.
  auto franka_state_sub =
      builder.AddSystem(LcmSubscriberSystem::Make<dairlib::lcmt_robot_output>(
          lcm_channel_params.franka_state_channel, lcm));

  std::vector<LcmSubscriberSystem*> object_state_subs;
  for (int i = 0; i < object_state_receivers.size(); i++) {
    object_state_subs.push_back(
        builder.AddSystem(LcmSubscriberSystem::Make<dairlib::lcmt_object_state>(
            lcm_channel_params.object_state_channels.at(i), lcm)));
  }

  auto is_c3_mode_sub = builder.AddSystem(
      LcmSubscriberSystem::Make<dairlib::lcmt_timestamped_saved_traj>(
          lcm_channel_params.is_c3_mode_channel, lcm));

  auto c3_execution_trajectory_sub_actor = builder.AddSystem(
      LcmSubscriberSystem::Make<dairlib::lcmt_timestamped_saved_traj>(
          lcm_channel_params.c3_trajectory_exec_actor_channel, lcm));
  auto repos_execution_trajectory_sub_actor = builder.AddSystem(
      LcmSubscriberSystem::Make<dairlib::lcmt_timestamped_saved_traj>(
          lcm_channel_params.repos_trajectory_exec_actor_channel, lcm));

  auto trajectory_sub_actor_curr = builder.AddSystem(
      LcmSubscriberSystem::Make<dairlib::lcmt_timestamped_saved_traj>(
          lcm_channel_params.c3_actor_curr_plan_channel, lcm));
  auto trajectory_sub_object_curr = builder.AddSystem(
      LcmSubscriberSystem::Make<dairlib::lcmt_timestamped_saved_traj>(
          lcm_channel_params.c3_object_curr_plan_channel, lcm));
  auto trajectory_sub_force_curr =
      builder.AddSystem(LcmSubscriberSystem::Make<c3::lcmt_contact_forces>(
          lcm_channel_params.c3_force_curr_channel, lcm));
  auto dynamically_feasible_trajectory_sub_object_curr = builder.AddSystem(
      LcmSubscriberSystem::Make<dairlib::lcmt_timestamped_saved_traj>(
          lcm_channel_params.dynamically_feasible_curr_plan_channel, lcm));
  auto dynamically_feasible_trajectory_sub_actor_curr = builder.AddSystem(
      LcmSubscriberSystem::Make<dairlib::lcmt_timestamped_saved_traj>(
          lcm_channel_params.dynamically_feasible_curr_actor_plan_channel,
          lcm));

  auto trajectory_sub_actor_best = builder.AddSystem(
      LcmSubscriberSystem::Make<dairlib::lcmt_timestamped_saved_traj>(
          lcm_channel_params.c3_actor_best_plan_channel, lcm));
  auto trajectory_sub_object_best = builder.AddSystem(
      LcmSubscriberSystem::Make<dairlib::lcmt_timestamped_saved_traj>(
          lcm_channel_params.c3_object_best_plan_channel, lcm));
  auto trajectory_sub_force_best =
      builder.AddSystem(LcmSubscriberSystem::Make<c3::lcmt_contact_forces>(
          lcm_channel_params.c3_force_best_channel, lcm));
  auto dynamically_feasible_trajectory_sub_object_best = builder.AddSystem(
      LcmSubscriberSystem::Make<dairlib::lcmt_timestamped_saved_traj>(
          lcm_channel_params.dynamically_feasible_best_plan_channel, lcm));
  auto dynamically_feasible_trajectory_sub_actor_best = builder.AddSystem(
      LcmSubscriberSystem::Make<dairlib::lcmt_timestamped_saved_traj>(
          lcm_channel_params.dynamically_feasible_best_actor_plan_channel,
          lcm));

  auto sample_location_sub = builder.AddSystem(
      LcmSubscriberSystem::Make<dairlib::lcmt_timestamped_saved_traj>(
          lcm_channel_params.sample_locations_channel, lcm));
  auto sample_buffer_sub =
      builder.AddSystem(LcmSubscriberSystem::Make<dairlib::lcmt_sample_buffer>(
          lcm_channel_params.sample_buffer_channel, lcm));
  auto sample_costs_sub = builder.AddSystem(
      LcmSubscriberSystem::Make<dairlib::lcmt_timestamped_saved_traj>(
          lcm_channel_params.sample_costs_channel, lcm));

  auto c3_state_actual_sub =
      builder.AddSystem(LcmSubscriberSystem::Make<dairlib::lcmt_c3_state>(
          lcm_channel_params.c3_actual_state_channel, lcm));
  auto c3_state_target_sub =
      builder.AddSystem(LcmSubscriberSystem::Make<dairlib::lcmt_c3_state>(
          lcm_channel_params.c3_target_state_channel, lcm));
  auto c3_final_state_target_sub =
      builder.AddSystem(LcmSubscriberSystem::Make<dairlib::lcmt_c3_state>(
          lcm_channel_params.c3_final_target_state_channel, lcm));

  auto to_pose =
      builder.AddSystem<MultibodyPositionToGeometryPose<double>>(plant);

  drake::geometry::MeshcatVisualizerParams params;
  params.publish_period = 1.0 / vis_params.visualizer_publish_rate;
  auto meshcat = std::make_shared<drake::geometry::Meshcat>(
      FLAGS_meshcat_port > 0 ? std::optional<int>(FLAGS_meshcat_port)
                             : std::nullopt);
  meshcat->SetCameraPose(vis_params.camera_pose, vis_params.camera_target);
  if (FLAGS_figure_mode && FLAGS_demo_name == "block_ramp")
    ShadeInclinedFaces(plant, &scene_graph, meshcat.get(), "ramp_visual",
                       "ramp_shaded", FLAGS_figure_incline_shade);

  if (vis_params.visualize_c3_workspace) {
    // Note:  There are also robot radius limits which are not visualized.
    double width = sampling_c3_options.workspace_limits[0][4] -
                   sampling_c3_options.workspace_limits[0][3];  // x
    double depth = sampling_c3_options.workspace_limits[1][4] -
                   sampling_c3_options.workspace_limits[1][3];  // y
    double height = sampling_c3_options.workspace_limits[2][4] -
                    sampling_c3_options.workspace_limits[2][3];  // z
    Vector3d workspace_center = {
        0.5 * (sampling_c3_options.workspace_limits[0][4] +
               sampling_c3_options.workspace_limits[0][3]),
        0.5 * (sampling_c3_options.workspace_limits[1][4] +
               sampling_c3_options.workspace_limits[1][3]),
        0.5 * (sampling_c3_options.workspace_limits[2][4] +
               sampling_c3_options.workspace_limits[2][3])};
    meshcat->SetObject("c3_workspace",
                       drake::geometry::Box(width, depth, height),
                       {0, 1, 0, 0.2});
    meshcat->SetTransform("c3_workspace", RigidTransformd(workspace_center));
    // Starts hidden: its Scene checkbox shows it.
    meshcat->SetProperty("c3_workspace", "visible", false);
  }

  if (vis_params.visualize_execution_plan) {
    auto c3_exec_trajectory_drawer_actor =
        builder.AddSystem<systems::LcmTrajectoryDrawer>(
            meshcat, "end_effector_position_target", "c3_exec_");
    auto repos_trajectory_drawer_actor =
        builder.AddSystem<systems::LcmTrajectoryDrawer>(
            meshcat, "end_effector_position_target", "repos_exec_");
    c3_exec_trajectory_drawer_actor->SetLineColor(
        drake::geometry::Rgba({1, 0.75, 0.79, 1}));
    c3_exec_trajectory_drawer_actor->SetLineWidth(10000000);
    repos_trajectory_drawer_actor->SetLineColor(
        drake::geometry::Rgba({0, 0, 1, 1}));
    repos_trajectory_drawer_actor->SetLineWidth(10000000);
    c3_exec_trajectory_drawer_actor->SetNumSamples(sampling_c3_options.N);
    repos_trajectory_drawer_actor->SetNumSamples(sampling_c3_options.N);
    builder.Connect(
        c3_execution_trajectory_sub_actor->get_output_port(),
        c3_exec_trajectory_drawer_actor->get_input_port_trajectory());
    builder.Connect(repos_execution_trajectory_sub_actor->get_output_port(),
                    repos_trajectory_drawer_actor->get_input_port_trajectory());
  }

  if (vis_params.visualize_center_of_mass_plan_curr) {
    auto trajectory_drawer_actor_curr =
        builder.AddSystem<systems::LcmTrajectoryDrawer>(
            meshcat, "end_effector_position_target", "curr_");
    auto trajectory_drawer_object_curr =
        builder.AddSystem<systems::LcmTrajectoryDrawer>(
            meshcat, "object_position_target", "curr_");
    trajectory_drawer_actor_curr->SetLineColor(
        drake::geometry::Rgba({1, 0, 0, 1}));
    trajectory_drawer_object_curr->SetLineColor(
        drake::geometry::Rgba({1, 0, 0, 1}));
    trajectory_drawer_actor_curr->SetNumSamples(sampling_c3_options.N);
    trajectory_drawer_object_curr->SetNumSamples(sampling_c3_options.N);
    builder.Connect(trajectory_sub_actor_curr->get_output_port(),
                    trajectory_drawer_actor_curr->get_input_port_trajectory());
    builder.Connect(trajectory_sub_object_curr->get_output_port(),
                    trajectory_drawer_object_curr->get_input_port_trajectory());
  }

  if (vis_params.visualize_center_of_mass_plan_best) {
    auto trajectory_drawer_actor_best =
        builder.AddSystem<systems::LcmTrajectoryDrawer>(
            meshcat, "end_effector_position_target", "best_");
    auto trajectory_drawer_object_best =
        builder.AddSystem<systems::LcmTrajectoryDrawer>(
            meshcat, "object_position_target", "best_");
    trajectory_drawer_actor_best->SetLineColor(
        drake::geometry::Rgba({0, 1, 0, 1}));
    trajectory_drawer_object_best->SetLineColor(
        drake::geometry::Rgba({0, 1, 0, 1}));
    trajectory_drawer_actor_best->SetNumSamples(sampling_c3_options.N);
    trajectory_drawer_object_best->SetNumSamples(sampling_c3_options.N);
    builder.Connect(trajectory_sub_actor_best->get_output_port(),
                    trajectory_drawer_actor_best->get_input_port_trajectory());
    builder.Connect(trajectory_sub_object_best->get_output_port(),
                    trajectory_drawer_object_best->get_input_port_trajectory());
  }
  std::vector<std::string> position_names;
  std::vector<std::string> orientation_names;

  std::cout << "SIZE: " << object_indices.size() << std::endl;
  for (int i = 0; i < object_indices.size(); i++) {
    position_names.push_back("object_position_target_" + std::to_string(i));
    orientation_names.push_back("object_orientation_target_" +
                                std::to_string(i));
  }

  if (vis_params.visualize_c3_plan_curr) {
    auto object_pose_drawer_curr = builder.AddSystem<systems::LcmPoseDrawer>(
        meshcat, vis_params.object_vis_models, position_names,
        orientation_names, "plans/curr_planned", sampling_c3_options.N, true,
        vis_params.c3_curr_object_color);

    builder.Connect(trajectory_sub_object_curr->get_output_port(),
                    object_pose_drawer_curr->get_input_port_trajectory());

    auto end_effector_pose_drawer_curr =
        builder.AddSystem<systems::LcmPoseDrawer>(
            meshcat, FindResourceOrThrow(vis_params.ee_vis_model),
            "end_effector_position_target", "end_effector_orientation_target",
            "plans/curr_planned", sampling_c3_options.N, false,
            vis_params.c3_curr_ee_color);
    builder.Connect(trajectory_sub_actor_curr->get_output_port(),
                    end_effector_pose_drawer_curr->get_input_port_trajectory());

    auto dynamically_feasible_object_pose_drawer_curr =
        builder.AddSystem<systems::LcmPoseDrawer>(
            meshcat, vis_params.object_vis_models, position_names,
            orientation_names, "plans/dynamically_feasible_curr_plan",
            sampling_c3_options.N + 1, true, vis_params.df_curr_object_color);
    builder.Connect(
        dynamically_feasible_trajectory_sub_object_curr->get_output_port(),
        dynamically_feasible_object_pose_drawer_curr
            ->get_input_port_trajectory());

    auto dynamically_feasible_actor_pose_drawer_curr_actor =
        builder.AddSystem<systems::LcmPoseDrawer>(
            meshcat, FindResourceOrThrow(vis_params.ee_vis_model),
            "ee_position_target", "end_effector_orientation_target",
            "plans/dynamically_feasible_curr_plan", sampling_c3_options.N + 1,
            false, vis_params.df_curr_ee_color);
    builder.Connect(
        dynamically_feasible_trajectory_sub_actor_curr->get_output_port(),
        dynamically_feasible_actor_pose_drawer_curr_actor
            ->get_input_port_trajectory());
  }

  if (vis_params.visualize_c3_plan_best) {
    auto object_pose_drawer_best = builder.AddSystem<systems::LcmPoseDrawer>(
        meshcat, vis_params.object_vis_models, position_names,
        orientation_names, "plans/best_planned", sampling_c3_options.N, true,
        vis_params.c3_best_object_color);
    builder.Connect(trajectory_sub_object_best->get_output_port(),
                    object_pose_drawer_best->get_input_port_trajectory());

    auto end_effector_pose_drawer_best =
        builder.AddSystem<systems::LcmPoseDrawer>(
            meshcat, FindResourceOrThrow(vis_params.ee_vis_model),
            "end_effector_position_target", "end_effector_orientation_target",
            "plans/best_planned", sampling_c3_options.N, false,
            vis_params.c3_best_ee_color);
    builder.Connect(trajectory_sub_actor_best->get_output_port(),
                    end_effector_pose_drawer_best->get_input_port_trajectory());

    auto dynamically_feasible_object_pose_drawer_best =
        builder.AddSystem<systems::LcmPoseDrawer>(
            meshcat, vis_params.object_vis_models, position_names,
            orientation_names, "plans/dynamically_feasible_best_plan",
            sampling_c3_options.N + 1, true, vis_params.df_best_object_color);
    builder.Connect(
        dynamically_feasible_trajectory_sub_object_best->get_output_port(),
        dynamically_feasible_object_pose_drawer_best
            ->get_input_port_trajectory());

    auto dynamically_feasible_actor_pose_drawer_best_actor =
        builder.AddSystem<systems::LcmPoseDrawer>(
            meshcat, FindResourceOrThrow(vis_params.ee_vis_model),
            "ee_position_target", "end_effector_orientation_target",
            "plans/dynamically_feasible_best_plan", sampling_c3_options.N + 1,
            false, vis_params.df_best_ee_color);
    builder.Connect(
        dynamically_feasible_trajectory_sub_actor_best->get_output_port(),
        dynamically_feasible_actor_pose_drawer_best_actor
            ->get_input_port_trajectory());
  }

  if (vis_params.visualize_sample_locations) {
    int from_buffer = 0;
    if (sampling_params.consider_best_buffer_sample_when_leaving_c3) {
      from_buffer = 1;
    }
    auto sample_locations_drawer = builder.AddSystem<systems::LcmPoseDrawer>(
        meshcat, FindResourceOrThrow(vis_params.ee_vis_model),
        "sample_locations", "unused_orientation_name", "samples",
        std::max(sampling_params.num_additional_samples_c3 + from_buffer,
                 sampling_params.num_additional_samples_repos + 1) +
            1,
        false, vis_params.sample_color);

    builder.Connect(sample_location_sub->get_output_port(),
                    sample_locations_drawer->get_input_port_trajectory());
  }

  if (vis_params.visualize_sample_buffer) {
    auto sample_buffer_to_point_cloud_converter =
        builder.AddSystem<systems::PointCloudFromSampleBuffer>();
    auto sample_buffer_point_cloud_visualizer =
        builder.AddSystem<SampleBufferSpheres>(
            meshcat, "sample_buffer", 0.006,
            1.0 / vis_params.visualizer_publish_rate);

    builder.Connect(sample_buffer_sub->get_output_port(),
                    sample_buffer_to_point_cloud_converter
                        ->get_input_port_lcmt_sample_buffer());
    builder.Connect(sample_buffer_to_point_cloud_converter
                        ->get_output_port_sample_buffer_point_cloud(),
                    sample_buffer_point_cloud_visualizer->get_input_port(0));
    builder.Connect(sample_costs_sub->get_output_port(),
                    sample_buffer_to_point_cloud_converter
                        ->get_input_port_new_sample_costs());
  }

  if (vis_params.visualize_c3_state) {
    if (vis_params.object_vis_models.size() == 1) {
      auto c3_target_drawer =
          builder.AddSystem<systems::LcmC3TargetDrawer>(meshcat, true, true);
      c3_target_drawer->set_draw_actual_object(false);
      builder.Connect(c3_state_actual_sub->get_output_port(),
                      c3_target_drawer->get_input_port_c3_state_actual());
      builder.Connect(c3_state_target_sub->get_output_port(),
                      c3_target_drawer->get_input_port_c3_state_target());
      builder.Connect(c3_final_state_target_sub->get_output_port(),
                      c3_target_drawer->get_input_port_c3_state_final_target());
    } else {
      auto c3_target_drawer = builder.AddSystem<systems::LcmC3TargetDrawer>(
          meshcat, vis_params.object_vis_models.size(), true, true);
      c3_target_drawer->set_draw_actual_object(false);
      builder.Connect(c3_state_actual_sub->get_output_port(),
                      c3_target_drawer->get_input_port_c3_state_actual());
      builder.Connect(c3_state_target_sub->get_output_port(),
                      c3_target_drawer->get_input_port_c3_state_target());
      builder.Connect(c3_final_state_target_sub->get_output_port(),
                      c3_target_drawer->get_input_port_c3_state_final_target());
    }
  }

  if (vis_params.visualize_c3_forces_curr) {
    auto end_effector_force_drawer_curr =
        builder.AddSystem<systems::LcmForceDrawer>(
            meshcat, "end_effector_position_target",
            "end_effector_force_target", "lcs_force_trajectory_curr", "curr_");
    builder.Connect(
        trajectory_sub_actor_curr->get_output_port(),
        end_effector_force_drawer_curr->get_input_port_actor_trajectory());
    builder.Connect(
        trajectory_sub_force_curr->get_output_port(),
        end_effector_force_drawer_curr->get_input_port_force_trajectory());
    builder.Connect(
        robot_time_passthrough->get_output_port(),
        end_effector_force_drawer_curr->get_input_port_robot_time());
  }

  if (vis_params.visualize_c3_forces_best) {
    auto end_effector_force_drawer_best =
        builder.AddSystem<systems::LcmForceDrawer>(
            meshcat, "end_effector_position_target",
            "end_effector_force_target", "lcs_force_trajectory_best", "best_");
    builder.Connect(
        trajectory_sub_actor_best->get_output_port(),
        end_effector_force_drawer_best->get_input_port_actor_trajectory());
    builder.Connect(
        trajectory_sub_force_best->get_output_port(),
        end_effector_force_drawer_best->get_input_port_force_trajectory());
    builder.Connect(
        robot_time_passthrough->get_output_port(),
        end_effector_force_drawer_best->get_input_port_robot_time());
  }

  if (vis_params.visualize_is_c3_mode) {
    auto c3_mode_visualizer =
        builder.AddSystem<systems::C3ModeVisualizer>(plant_object);
    builder.Connect(is_c3_mode_sub->get_output_port(),
                    c3_mode_visualizer->get_input_port_is_c3_mode());
    builder.Connect(reduced_order_model_receiver->get_output_port(),
                    c3_mode_visualizer->get_input_port_curr_lcs_state());
    auto is_c3_mode_drawer = builder.AddSystem<systems::LcmPoseDrawer>(
        meshcat, FindResourceOrThrow(vis_params.ee_vis_model),
        "c3_mode_visualization", "end_effector_orientation_target", "c3_mode",
        1, false, vis_params.is_c3_mode_color);
    builder.Connect(
        c3_mode_visualizer->get_output_port_c3_mode_visualization_traj(),
        is_c3_mode_drawer->get_input_port_trajectory());
  }

  // The LLM-selected sample (LLM examples only; other demos never publish it).
  auto llm_sample_sub =
      builder.AddSystem(LcmSubscriberSystem::Make<dairlib::lcmt_c3_state>(
          lcm_channel_params.LLM_sample, lcm));
  DRAKE_THROW_UNLESS(vis_params.sample_color.size() == 3);
  auto llm_sample_drawer = builder.AddSystem<LlmSampleDrawer>(
      meshcat, 0.0198,
      drake::geometry::Rgba(vis_params.sample_color[0],
                            vis_params.sample_color[1],
                            vis_params.sample_color[2], 0.6),
      1.0 / vis_params.visualizer_publish_rate);
  builder.Connect(llm_sample_sub->get_output_port(),
                  llm_sample_drawer->get_input_port(0));

  // The sample franka_sampling_c3_controller is repositioning to (all zeros,
  // hence hidden, in C3 mode); the same marker as the LLM sample.
  auto sampling_sample_sub =
      builder.AddSystem(LcmSubscriberSystem::Make<dairlib::lcmt_c3_state>(
          "SAMPLING_C3_REPOSITION_TARGET", lcm));
  auto sampling_sample_drawer = builder.AddSystem<LlmSampleDrawer>(
      meshcat, 0.0198,
      drake::geometry::Rgba(vis_params.sample_color[0],
                            vis_params.sample_color[1],
                            vis_params.sample_color[2], 0.6),
      1.0 / vis_params.visualizer_publish_rate, "sampling_c3_sample");
  builder.Connect(sampling_sample_sub->get_output_port(),
                  sampling_sample_drawer->get_input_port(0));

  builder.Connect(franka_passthrough->get_output_port(),
                  mux->get_input_port(0));
  for (int i = 1; i <= tray_passthroughs.size(); i++) {
    builder.Connect(tray_passthroughs.at(i - 1)->get_output_port(),
                    mux->get_input_port(i));
  }
  builder.Connect(*mux, *to_pose);
  builder.Connect(
      to_pose->get_output_port(),
      scene_graph.get_source_pose_port(plant.get_source_id().value()));
  builder.Connect(*franka_state_receiver, *franka_passthrough);
  builder.Connect(*franka_state_receiver, *robot_time_passthrough);

  for (int i = 0; i < object_state_receivers.size(); i++) {
    builder.Connect(*(object_state_receivers.at(i)),
                    *(tray_passthroughs.at(i)));
  }
  builder.Connect(*franka_state_sub, *franka_state_receiver);

  for (int i = 0; i < object_state_subs.size(); i++) {
    builder.Connect(*(object_state_subs.at(i)),
                    *(object_state_receivers.at(i)));
  }

  const std::string visualizer_prefix = params.prefix;
  auto visualizer = &drake::geometry::MeshcatVisualizer<double>::AddToBuilder(
      &builder, scene_graph, meshcat, std::move(params));

  for (int i = 0; i < controller_params.num_objects; ++i) {
    const std::string root = controller_params.num_objects == 1
                                 ? "c3_state" : "c3_state_" + std::to_string(i);
    auto* triad = builder.AddSystem<systems::ObjectStateTriad>(
        meshcat, root + "/c3_actual_object", 1.0,
        1.0 / vis_params.visualizer_publish_rate);
    builder.Connect(object_state_subs.at(i)->get_output_port(),
                    triad->get_input_port());
  }
  // Always subscribe: one visualizer may serve runs with and without pose
  // noise (e.g. the benchmark). FreshMeasurementGate shows the noisy pose only
  // while it is fresh.
  {
    for (int i = 0; i < controller_params.num_objects; ++i) {
      auto* sub = builder.AddSystem(
          LcmSubscriberSystem::Make<dairlib::lcmt_object_state>(
              systems::NoisyObjectStateChannel(
                  lcm_channel_params.object_state_channels.at(i)), lcm));
      auto* overlay =
          builder.AddSystem<systems::NoisyObjectStateVisualizer>(
              meshcat, vis_params.object_vis_models.at(i),
              "noisy_object/" + std::to_string(i),
              1.0 / vis_params.visualizer_publish_rate);
      auto* gate = builder.AddSystem<FreshMeasurementGate>();
      builder.Connect(sub->get_output_port(), gate->get_input_port(0));
      builder.Connect(object_state_subs.at(i)->get_output_port(),
                      gate->get_input_port(1));
      builder.Connect(gate->get_output_port(), overlay->get_input_port());
      const std::string root = controller_params.num_objects == 1
                                   ? "c3_state" : "c3_state_" + std::to_string(i);
      auto* triad = builder.AddSystem<systems::ObjectStateTriad>(
          meshcat, root + "/c3_actual_object_noisy", 1.0,
          1.0 / vis_params.visualizer_publish_rate, false);
      builder.Connect(sub->get_output_port(), triad->get_input_port());
    }
  }
  if (FLAGS_figure_mode) {
    // The objects at their final goal pose (opacity: "goal alpha" slider).
    std::vector<std::string> goal_models;
    for (const auto& model : vis_params.object_vis_models)
      goal_models.push_back(FindResourceOrThrow(model));
    auto* goal_ghost = builder.AddSystem<systems::GoalObjectGhost>(
        meshcat, goal_models, "goal_object", 1.0,
        1.0 / vis_params.visualizer_publish_rate);
    builder.Connect(c3_final_state_target_sub->get_output_port(),
                    goal_ghost->get_input_port());
  }
  auto diagram = builder.Build();
  diagram->set_name(("sampling_c3_visualizer_" + FLAGS_demo_name));
  DrawAndSaveDiagramGraph(*diagram);
  auto context = diagram->CreateDefaultContext();

  auto& franka_state_sub_context =
      diagram->GetMutableSubsystemContext(*franka_state_sub, context.get());

  std::vector<drake::systems::Context<double>*> object_state_sub_contexts;
  for (int i = 0; i < object_state_receivers.size(); i++) {
    object_state_sub_contexts.push_back(&diagram->GetMutableSubsystemContext(
        *(object_state_subs.at(i)), context.get()));
  }

  franka_state_receiver->InitializeSubscriberPositions(
      plant, franka_state_sub_context);
  for (int i = 0; i < object_state_receivers.size(); i++) {
    object_state_receivers.at(i)->InitializeSubscriberPositions(
        plant, *object_state_sub_contexts.at(i));
  }

  /// Use the simulator to drive at a fixed rate
  /// If set_publish_every_time_step is true, this publishes twice
  auto simulator =
      std::make_unique<Simulator<double>>(*diagram, std::move(context));
  simulator->set_publish_every_time_step(false);
  simulator->set_publish_at_initialization(false);
  simulator->set_target_realtime_rate(1.0);
  simulator->Initialize();

  drake::log()->info("visualizer started");
  std::cout << "Before simulator" << std::endl;

  // C3 inspector (--c3_inspection_channel): every C3 solve's ADMM QPs, C3
  // solution, LCS rollout and mode-fixed QP. Polled between simulator steps
  // (Meshcat's thread).
  systems::C3Inspector::Config inspector_config;
  inspector_config.lcm_url = FLAGS_lcm_url;
  for (const auto& model : vis_params.object_vis_models)
    inspector_config.object_model_files.push_back(FindResourceOrThrow(model));
  inspector_config.actor_radius = .01;
  inspector_config.force_scale = .01;
  inspector_config.force_radius = .002;
  const auto inspector =
      systems::MakeC3InspectorFromFlags(meshcat, inspector_config);

  if (!FLAGS_figure_mode) {
    if (!inspector) {
      simulator->AdvanceTo(std::numeric_limits<double>::infinity());
      return 0;
    }
    while (true) {
      simulator->AdvanceTo(simulator->get_context().get_time() + 0.05);
      inspector->Poll();
    }
  }

  std::vector<std::string> c3_state_paths, object_paths;
  for (int i = 0; i < controller_params.num_objects; ++i)
    c3_state_paths.push_back(controller_params.num_objects == 1
                                 ? "c3_state"
                                 : "c3_state_" + std::to_string(i));
  for (ModelInstanceIndex index : object_indices_plant) {
    std::string path = visualizer_prefix + "/" + plant.GetModelInstanceName(index);
    for (size_t at; (at = path.find("::")) != std::string::npos;)
      path.replace(at, 2, "/");
    object_paths.push_back(path);
  }
  // Figures start as the scene, the Franka, the object(s) and their goal;
  // every other drawing starts hidden (the figure window's Scene checkboxes
  // show it). Where the drawers put things: LcmTrajectoryDrawer lines at the
  // absolute /trajectories/<system><name>; LcmPoseDrawer models
  // (MultiposeVisualizer) at visualizer/<system>_pose_trace.
  std::vector<std::string> hidden = c3_state_paths;
  for (const std::string path :
       {"c3_workspace", "sample_buffer", "llm_sample", "sampling_c3_sample",
        "noisy_object", "c3_forces"})
    hidden.push_back(path);
  for (const std::string system :
       {"c3_mode", "samples", "plans/curr_planned",
        "plans/dynamically_feasible_curr_plan", "plans/best_planned",
        "plans/dynamically_feasible_best_plan"})
    hidden.push_back("visualizer/" + system + "_pose_trace");
  for (const std::string line :
       {"c3_exec_end_effector_position_target",
        "repos_exec_end_effector_position_target",
        "curr_end_effector_position_target", "curr_object_position_target",
        "best_end_effector_position_target", "best_object_position_target"})
    hidden.push_back("/trajectories/" + line);
  systems::MeshcatFigureControls figure(meshcat, FLAGS_demo_name, object_paths,
                                        {"goal_object"}, hidden);
  while (true) {
    simulator->AdvanceTo(simulator->get_context().get_time() + 0.05);
    figure.Poll();
    if (inspector) inspector->Poll();
  }
}

}  // namespace dairlib

int main(int argc, char* argv[]) { return dairlib::do_main(argc, argv); }
