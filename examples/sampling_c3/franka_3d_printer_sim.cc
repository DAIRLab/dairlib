#include <limits>
#include <stdexcept>
#include <string>
#include <vector>

#include <drake/common/yaml/yaml_io.h>
#include <drake/lcm/drake_lcm.h>
#include <drake/multibody/plant/multibody_plant.h>
#include <drake/systems/analysis/simulator.h>
#include <drake/systems/framework/diagram_builder.h>
#include <drake/systems/lcm/lcm_interface_system.h>
#include <drake/systems/lcm/lcm_publisher_system.h>
#include <drake/visualization/visualization_config_functions.h>
#include <gflags/gflags.h>

#include "examples/sampling_c3/parameter_headers/franka_sim_params.h"
#include "examples/sampling_c3/parameter_headers/lcm_channels.h"
#include "examples/sampling_c3/parameter_headers/sampling_c3_controller_params.h"
#include "examples/sampling_c3/sampling_c3_utils.h"
#include "systems/robot_lcm_systems.h"

namespace dairlib {
namespace {

using drake::multibody::AddMultibodyPlantSceneGraph;
using drake::multibody::ModelInstanceIndex;
using drake::systems::DiagramBuilder;
using drake::systems::lcm::LcmPublisherSystem;
using Eigen::VectorXd;

constexpr char kControllerParamsPath[] =
    "examples/sampling_c3/3d_printer/parameters/"
    "sampling_c3_controller_params.yaml";

DEFINE_string(lcm_url, "udpm://239.255.76.67:7667?ttl=0",
              "LCM URL with IP, port, and TTL settings");

int DoMain(int argc, char* argv[]) {
  gflags::ParseCommandLineFlags(&argc, &argv, true);

  const SamplingC3ControllerParams controller_params =
      drake::yaml::LoadYamlFile<SamplingC3ControllerParams>(
          kControllerParamsPath);
  const SamplingC3LcmChannels lcm_channels =
      drake::yaml::LoadYamlFile<SamplingC3LcmChannels>(
          controller_params.lcm_channels_simulation_file);
  const FrankaSimParams sim_params = drake::yaml::LoadYamlFile<FrankaSimParams>(
      controller_params.sim_params_file);

  const int num_objects = sim_params.object_models.size();
  if (num_objects == 0) {
    throw std::runtime_error("The 3d_printer simulation requires an object.");
  }
  if (sim_params.q_init_objects.size() != sim_params.object_models.size()) {
    throw std::runtime_error(
        "q_init_objects and object_models must have the same size.");
  }
  if (lcm_channels.object_state_channels.size() !=
      sim_params.object_models.size()) {
    throw std::runtime_error(
        "object_state_channels and object_models must have the same size.");
  }

  DiagramBuilder<double> builder;
  auto [plant, scene_graph] =
      AddMultibodyPlantSceneGraph(&builder, sim_params.dt);

  // This is the Franka analogue of three_d_printer_sim.cc: retain the cone
  // and fixed ramp, but replace the custom Cartesian printer with the Franka
  // robot, its end effector, table, and standard torque-command LCM bridge.
  const ModelInstanceIndex franka_index =
      AddFrankaToPlant(&plant, &scene_graph, true, true, false);
  Add3DPrinterRampToFrankaPlant(&plant, &scene_graph);
  const std::vector<ModelInstanceIndex> object_indices =
      AddObjectsToPlant(&plant, &scene_graph, sim_params.object_models);
  plant.Finalize();

  drake::lcm::DrakeLcm drake_lcm(FLAGS_lcm_url);
  auto* lcm =
      builder.AddSystem<drake::systems::lcm::LcmInterfaceSystem>(&drake_lcm);
  systems::AddActuationRecieverAndStateSenderLcm(
      &builder, plant, lcm, lcm_channels.franka_input_channel,
      lcm_channels.franka_state_channel, sim_params.franka_publish_rate,
      franka_index, sim_params.publish_efforts, sim_params.actuator_delay);

  for (int i = 0; i < num_objects; ++i) {
    auto* state_sender = builder.AddSystem<systems::ObjectStateSender>(
        plant, false, object_indices.at(i));
    auto* state_publisher =
        builder.AddSystem(LcmPublisherSystem::Make<dairlib::lcmt_object_state>(
            lcm_channels.object_state_channels.at(i), lcm,
            1.0 / sim_params.object_publish_rate));
    builder.Connect(plant.get_state_output_port(object_indices.at(i)),
                    state_sender->get_input_port_state());
    builder.Connect(state_sender->get_output_port(),
                    state_publisher->get_input_port());
  }

  if (sim_params.visualize_drake_sim) {
    drake::visualization::AddDefaultVisualization(&builder);
  }

  auto diagram = builder.Build();
  diagram->set_name("franka_3d_printer_sim");
  drake::systems::Simulator<double> simulator(*diagram);
  simulator.set_publish_every_time_step(false);
  simulator.set_publish_at_initialization(false);
  simulator.set_target_realtime_rate(sim_params.realtime_rate);

  auto& plant_context = diagram->GetMutableSubsystemContext(
      plant, &simulator.get_mutable_context());
  plant.SetPositions(&plant_context, franka_index, sim_params.q_init_franka);
  for (int i = 0; i < num_objects; ++i) {
    plant.SetPositions(&plant_context, object_indices.at(i),
                       sim_params.q_init_objects.at(i));
  }
  plant.SetVelocities(&plant_context, VectorXd::Zero(plant.num_velocities()));

  simulator.Initialize();
  simulator.AdvanceTo(std::numeric_limits<double>::infinity());
  return 0;
}

}  // namespace
}  // namespace dairlib

int main(int argc, char* argv[]) { return dairlib::DoMain(argc, argv); }
