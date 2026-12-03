#include <chrono>
#include <math.h>

#include <vector>

#include <drake/common/find_resource.h>
#include <drake/common/yaml/yaml_io.h>
#include <drake/geometry/drake_visualizer.h>
#include <drake/geometry/meshcat_visualizer.h>
#include <drake/lcm/drake_lcm.h>
#include <drake/math/rigid_transform.h>
#include <drake/multibody/parsing/parser.h>
#include <drake/systems/analysis/simulator.h>
#include <drake/systems/framework/diagram_builder.h>
#include <drake/systems/lcm/lcm_interface_system.h>
#include <drake/systems/lcm/lcm_publisher_system.h>
#include <drake/systems/lcm/lcm_subscriber_system.h>
#include <drake/systems/primitives/multiplexer.h>
#include <drake/visualization/visualization_config_functions.h>
#include <gflags/gflags.h>

#include "common/eigen_utils.h"
#include "common/find_resource.h"
#include "examples/sampling_c3/parameter_headers/franka_sim_params.h"
#include "examples/sampling_c3/parameter_headers/lcm_channels.h"
#include "examples/sampling_c3/parameter_headers/sampling_c3_controller_params.h"
#include "examples/sampling_c3/parameter_headers/sampling_c3_options.h"
#include "examples/sampling_c3/sampling_c3_utils.h"
#include "multibody/multibody_utils.h"
#include "systems/robot_lcm_systems.h"

namespace dairlib {

using dairlib::systems::SubvectorPassThrough;
using drake::geometry::GeometrySet;
using drake::geometry::SceneGraph;
using drake::math::RigidTransform;
using drake::multibody::AddMultibodyPlantSceneGraph;
using drake::multibody::ModelInstanceIndex;
using drake::multibody::MultibodyPlant;
using drake::multibody::Parser;
using drake::systems::Context;
using drake::systems::DiagramBuilder;
using drake::systems::lcm::LcmPublisherSystem;
using drake::systems::lcm::LcmSubscriberSystem;
using drake::trajectories::PiecewisePolynomial;
using multibody::MakeNameToPositionsMap;
using multibody::MakeNameToVelocitiesMap;
using systems::AddActuationRecieverAndStateSenderLcm;

using Eigen::MatrixXd;
using Eigen::Vector3d;
using Eigen::VectorXd;

DEFINE_string(lcm_url, "udpm://239.255.76.67:7667?ttl=0",
              "LCM URL with IP, port, and TTL settings");
DEFINE_string(demo_name, "jacktoy",
              "Name for the demo, used when building filepaths for output.");
DEFINE_string(controller_params_file, "",
              "Override for <demo>/parameters/sampling_c3_controller_params.yaml "
              "(test harnesses point it at per-trial copies).");

int DoMain(int argc, char* argv[]) {
  gflags::ParseCommandLineFlags(&argc, &argv, true);

  // Load parameters.
  std::string controller_params_path =
      FLAGS_controller_params_file.empty()
          ? "examples/sampling_c3/" + FLAGS_demo_name +
                "/parameters/sampling_c3_controller_params.yaml"
          : FLAGS_controller_params_file;
  SamplingC3ControllerParams controller_params =
      drake::yaml::LoadYamlFile<SamplingC3ControllerParams>(
          controller_params_path);
  std::string lcm_channels_file =
      controller_params.lcm_channels_simulation_file;
  SamplingC3LcmChannels lcm_channel_params =
      drake::yaml::LoadYamlFile<SamplingC3LcmChannels>(lcm_channels_file);
  FrankaSimParams sim_params = drake::yaml::LoadYamlFile<FrankaSimParams>(
      controller_params.sim_params_file);
  SamplingC3Options sampling_c3_options =
      drake::yaml::LoadYamlFile<SamplingC3Options>(
          controller_params.sampling_c3_options_file);

  // Build the simulation plant.
  DiagramBuilder<double> builder;
  double sim_dt = sim_params.dt;
  auto [plant, scene_graph] = AddMultibodyPlantSceneGraph(&builder, sim_dt);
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

  int num_objects = sim_params.object_models.size();
  std::vector<ModelInstanceIndex> object_indices =
      AddObjectsToPlant(&plant, &scene_graph, sim_params.object_models);

  // ModelInstanceIndex object_index = AddObjectToPlant(&plant, &scene_graph,
  //                                                    sim_params.object_model);

  // std::vector<ModelInstanceIndex> balls;
  //   int num_balls = 1;
  //   for (int i = 0; i < num_balls; i++) {
  //     ModelInstanceIndex object_index1 = AddObjectToPlant(&plant,
  //     &scene_graph,
  //                                                      "examples/sampling_c3/urdf/ball.urdf");
  //     balls.push_back(object_index1);
  //   }
  plant.Finalize();
  /* -------------------------------------------------------------------------------------------*/

  drake::lcm::DrakeLcm drake_lcm(FLAGS_lcm_url);
  auto lcm =
      builder.AddSystem<drake::systems::lcm::LcmInterfaceSystem>(&drake_lcm);
  AddActuationRecieverAndStateSenderLcm(
      &builder, plant, lcm, lcm_channel_params.franka_input_channel,
      lcm_channel_params.franka_state_channel, sim_params.franka_publish_rate,
      franka_index, sim_params.publish_efforts, sim_params.actuator_delay);

  std::vector<systems::ObjectStateSender*> object_state_senders;
  std::vector<LcmPublisherSystem*> object_state_pubs;
  for (int i = 0; i < num_objects; i++) {
    std::cout << "Object index " << i << ": " << object_indices.at(i)
              << std::endl;
    object_state_senders.push_back(
        builder.AddSystem<systems::ObjectStateSender>(plant, false,
                                                      object_indices.at(i)));
    object_state_pubs.push_back(
        builder.AddSystem(LcmPublisherSystem::Make<dairlib::lcmt_object_state>(
            lcm_channel_params.object_state_channels.at(i), lcm,
            1.0 / sim_params.object_publish_rate)));
  }
  for (int i = 0; i < num_objects; i++) {
    builder.Connect(plant.get_state_output_port(object_indices[i]),
                    object_state_senders.at(i)->get_input_port_state());
    builder.Connect(object_state_senders.at(i)->get_output_port(),
                    object_state_pubs.at(i)->get_input_port());
  }
  int nq = plant.num_positions();
  int nv = plant.num_velocities();

  if (sim_params.visualize_drake_sim) {
    drake::visualization::AddDefaultVisualization(&builder);
  }

  auto diagram = builder.Build();

  drake::systems::Simulator<double> simulator(*diagram);

  simulator.set_publish_every_time_step(false);
  simulator.set_publish_at_initialization(false);
  simulator.set_target_realtime_rate(sim_params.realtime_rate);

  auto& plant_context = diagram->GetMutableSubsystemContext(
      plant, &simulator.get_mutable_context());

  VectorXd q = VectorXd::Zero(nq);

  q.head(plant.num_positions(franka_index)) = sim_params.q_init_franka;
  for (int i = 0; i < num_objects; i++) {
    q.segment(7 * (i + 1), 7) = sim_params.q_init_objects.at(i);
  }
  q.tail(7) = sim_params.q_init_objects.at(num_objects - 1);

  std::cout << "q: " << q.transpose() << std::endl;

  plant.SetPositions(&plant_context, q);

  VectorXd v = VectorXd::Zero(nv);
  plant.SetVelocities(&plant_context, v);

  // A frozen experiment (SIGSTOP from the figure pmds' freeze_experiment.py)
  // must resume in real time, not fast-forward to catch up with the wall
  // clock: re-baseline the real-time pacing after a wall-clock gap.
  auto last_step_wall_time = std::chrono::steady_clock::now();
  simulator.set_monitor([&](const drake::systems::Context<double>&) {
    const auto now = std::chrono::steady_clock::now();
    if (now - last_step_wall_time > std::chrono::milliseconds(250))
      simulator.ResetStatistics();
    last_step_wall_time = now;
    return drake::systems::EventStatus::Succeeded();
  });
  simulator.Initialize();
  simulator.AdvanceTo(std::numeric_limits<double>::infinity());

  return 0;
}

}  // namespace dairlib

int main(int argc, char* argv[]) { dairlib::DoMain(argc, argv); }
