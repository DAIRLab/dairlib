
#include <dairlib/lcmt_c3_state.hpp>
#include <dairlib/lcmt_radio_out.hpp>
#include <drake/common/find_resource.h>
#include <drake/common/yaml/yaml_io.h>
#include <drake/multibody/parsing/parser.h>
#include <drake/systems/framework/diagram_builder.h>
#include <drake/systems/framework/leaf_system.h>
#include <drake/systems/lcm/lcm_publisher_system.h>
#include <drake/systems/lcm/lcm_subscriber_system.h>
#include <drake/systems/primitives/constant_vector_source.h>
#include <drake/systems/primitives/multiplexer.h>
#include <gflags/gflags.h>

#include "c3/multibody/lcs_factory.h"
#include "c3/systems/lcmt_generators/c3_output_generator.h"
#include "c3/systems/lcmt_generators/contact_force_generator.h"
#include "common/eigen_utils.h"
#include "examples/sampling_c3/parameter_headers/lcm_channels.h"
#include "examples/sampling_c3/parameter_headers/sampling_c3_controller_params.h"
#include "examples/sampling_c3/sampling_c3_utils.h"
#include "goal_generator.h"
#include "multibody/multibody_utils.h"
#include "systems/controllers/LLM_c3_controller.h"
#include "systems/controllers/hybrid_lqr_flags.h"
#include "systems/controllers/c3_inspection_publisher.h"
#include "systems/framework/lcm_driven_loop.h"
#include "systems/franka_kinematics.h"
#include "systems/primitives/object_pose_noise.h"
#include "systems/robot_lcm_systems.h"
#include "systems/senders/c3_state_sender.h"
#include "systems/system_utils.h"

namespace dairlib {

using c3::multibody::LCSFactory;
using c3::systems::lcmt_generators::C3OutputGenerator;
using c3::systems::lcmt_generators::ContactForceGenerator;
using drake::SortedPair;
using drake::geometry::GeometryId;
using drake::math::RigidTransform;
using drake::multibody::AddMultibodyPlantSceneGraph;
using drake::multibody::ModelInstanceIndex;
using drake::multibody::MultibodyPlant;
using drake::multibody::Parser;
using drake::systems::BasicVector;
using drake::systems::Context;
using drake::systems::Diagram;
using drake::systems::DiagramBuilder;
using drake::systems::InputPort;
using drake::systems::InputPortIndex;
using drake::systems::OutputPort;
using drake::systems::OutputPortIndex;
using drake::systems::TriggerType;
using drake::systems::TriggerTypeSet;
using drake::systems::lcm::LcmPublisherSystem;
using drake::systems::lcm::LcmSubscriberSystem;
using Eigen::MatrixXd;

using Eigen::Vector3d;
using Eigen::VectorXd;
using multibody::MakeNameToPositionsMap;
using multibody::MakeNameToVelocitiesMap;
using std::vector;

DEFINE_bool(is_simulation, true, "True for simulation, false for hardware");
DEFINE_string(lcm_url, "udpm://239.255.76.67:7667?ttl=0",
              "LCM URL with IP, port, and TTL settings");
DEFINE_string(demo_name, "jacktoy",
              "Demo within sampling_c3; used to find controller params file");
DEFINE_string(do_final_rollout, "",
              "Override C3Options::do_final_rollout (final LCS rollout + "
              "mode-fixed QP): true or false; empty keeps the YAML's");
DEFINE_double(rollout_lambda_slack_cost, 0,
              "Override rollout_lambda_slack_costs (mode-fixed QP lambda-slack "
              "cost) with this one value for every contact variable (<= 0 "
              "keeps the YAML's)");
DEFINE_double(rollout_eta_slack_cost, 0,
              "Override rollout_eta_slack_costs (mode-fixed QP eta-slack "
              "cost) with this one value for every contact variable (<= 0 "
              "keeps the YAML's)");
DEFINE_string(c3_inspection_channel, "",
              "Publish every C3 solve's ADMM QPs, LCS rollout and mode-fixed "
              "QP (lcmt_c3_inspection) on this channel for the C3 inspector "
              "(franka_visualizer --c3_inspection_channel); empty: off");
DEFINE_string(controller_params_file, "",
              "Override for <demo>/parameters/sampling_c3_controller_params.yaml "
              "(test harnesses point it at per-trial copies).");

/// Receives the output of an LcmSubscriberSystem that subscribes to an LCM
/// channel with type lcmt_c3_state, and outputs the state as a BasicVector.
class C3StateReceiver : public drake::systems::LeafSystem<double> {
 public:
  explicit C3StateReceiver(int size, bool has_default_port = false)
      : size_(size), has_default_port_(has_default_port) {
    this->DeclareAbstractInputPort("lcmt_c3_state",
                                   drake::Value<dairlib::lcmt_c3_state>{});
    if (has_default_port_) {
      this->DeclareVectorInputPort("default_state", BasicVector<double>(size));
    }
    this->DeclareVectorOutputPort("state", BasicVector<double>(size),
                                  &C3StateReceiver::CopyOutput);
  }

 private:
  void CopyOutput(const Context<double>& context,
                  BasicVector<double>* output) const {
    const auto* input =
        this->EvalInputValue<dairlib::lcmt_c3_state>(context, 0);
    VectorXd val = VectorXd::Zero(size_);
    if (input != nullptr && input->num_states > 0 && input->utime > 0) {
      int n = std::min(size_, input->num_states);
      for (int i = 0; i < n; i++) {
        val(i) = input->state[i];
      }
    } else if (has_default_port_) {
      const auto* default_input =
          this->EvalVectorInput<BasicVector>(context, 1);
      if (default_input != nullptr) {
        val = default_input->get_value();
      }
    }
    output->SetFromVector(val);
  }

  int size_;
  bool has_default_port_;
};

int DoMain(int argc, char* argv[]) {
  gflags::ParseCommandLineFlags(&argc, &argv, true);
  drake::lcm::DrakeLcm lcm(FLAGS_lcm_url);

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
      FLAGS_is_simulation ? controller_params.lcm_channels_simulation_file
                          : controller_params.lcm_channels_hardware_file;
  SamplingC3LcmChannels lcm_channel_params =
      drake::yaml::LoadYamlFile<SamplingC3LcmChannels>(lcm_channels_file);
  controller_params.sampling_c3_options.OverrideFinalRollout(
      FLAGS_do_final_rollout, FLAGS_rollout_lambda_slack_cost,
      FLAGS_rollout_eta_slack_cost);
  SamplingC3Options sampling_c3_options = controller_params.sampling_c3_options;

  // Create a Franka-only plant (no need to add walls to this).
  MultibodyPlant<double> plant_franka(0.0);
  AddFrankaToPlant(&plant_franka, nullptr, true, true, false);
  plant_franka.Finalize();
  auto franka_context = plant_franka.CreateDefaultContext();

  // Create an object-only plant.
  MultibodyPlant<double> plant_object(0.0);
  std::vector<ModelInstanceIndex> object_indices = AddObjectsToPlant(
      &plant_object, nullptr, controller_params.object_models);

  plant_object.Finalize();
  auto object_context = plant_object.CreateDefaultContext();

  // Create the LCS plant containing a floating EE, object, and ground.
  DiagramBuilder<double> plant_lcs_builder;
  auto [plant_lcs, scene_graph] =
      AddMultibodyPlantSceneGraph(&plant_lcs_builder, 0.0);
  const bool is_3d_printer_demo = FLAGS_demo_name == "3d_printer";
  const bool is_t_in_hole_demo = FLAGS_demo_name == "T_in_hole";
  const bool is_block_ramp_demo = FLAGS_demo_name == "block_ramp";
  std::vector<ModelInstanceIndex> object_indices_lcs = AddLCSModelsToPlant(
      &plant_lcs, &scene_graph, controller_params.object_models,
      controller_params.include_end_effector_orientation,
      sampling_c3_options.include_walls && !is_3d_printer_demo &&
          !is_block_ramp_demo);
  if (is_3d_printer_demo) {
    Add3DPrinterRampToFrankaPlant(&plant_lcs, &scene_graph);
  }
  if (is_t_in_hole_demo) {
    AddTInHoleToFrankaPlant(&plant_lcs, &scene_graph);
  }
  if (is_block_ramp_demo) {
    AddBlockRampToFrankaPlant(&plant_lcs, &scene_graph);
  }
  plant_lcs.Finalize();

  std::unique_ptr<MultibodyPlant<drake::AutoDiffXd>> plant_lcs_autodiff =
      drake::systems::System<double>::ToAutoDiffXd(plant_lcs);

  auto plant_lcs_diagram = plant_lcs_builder.Build();
  std::unique_ptr<drake::systems::Context<double>> diagram_context =
      plant_lcs_diagram->CreateDefaultContext();
  auto& plant_lcs_context = plant_lcs_diagram->GetMutableSubsystemContext(
      plant_lcs, diagram_context.get());
  auto plant_lcs_context_ad = plant_lcs_autodiff->CreateDefaultContext();

  auto context = plant_lcs.CreateDefaultContext();
  Eigen::VectorXd x_pos = plant_lcs.GetPositionsAndVelocities(*context);

  // Build the contact pairs based on the demo.
  std::vector<std::vector<SortedPair<GeometryId>>> contact_pairs;
  std::vector<SortedPair<GeometryId>> ee_contact_pairs;
  std::vector<SortedPair<GeometryId>> ground_object_contact_pairs;
  std::unordered_map<std::string, drake::geometry::GeometryId> contact_geoms;

  if (is_3d_printer_demo) {
    contact_pairs =
        Build3DPrinterConeContactPairs(plant_lcs, controller_params.base_names);
  }
  if (is_t_in_hole_demo) {
    contact_pairs = BuildTInHoleContactPairs(plant_lcs, controller_params.base_names);
  }
  if (is_block_ramp_demo) {
    contact_pairs =
        BuildBlockRampContactPairs(plant_lcs, controller_params.base_names);
  }

  // All other demos include the end effector and ground.
  drake::geometry::GeometryId ee_contact_points =
      plant_lcs.GetCollisionGeometriesForBody(
          plant_lcs.GetBodyByName("end_effector_simple"))[0];
  drake::geometry::GeometryId ground_geoms =
      plant_lcs.GetCollisionGeometriesForBody(
          plant_lcs.GetBodyByName("ground"))[0];
  contact_geoms["EE"] = ee_contact_points;
  contact_geoms["GROUND"] = ground_geoms;
  std::vector<SortedPair<GeometryId>> ee_ground_contact{
      SortedPair(contact_geoms["EE"], contact_geoms["GROUND"])};

  // For each pair of object-object or wall-object, we store the contact pairs
  // between their convex pieces
  std::vector<std::vector<SortedPair<GeometryId>>> object_object_contact_pairs;
  std::vector<std::vector<SortedPair<GeometryId>>> wall_object_contact_pairs;

  if (is_3d_printer_demo || is_t_in_hole_demo || is_block_ramp_demo) {
    // Contact groups were constructed above because this demo replaces the
    // generic bin walls with the fixed ramp environment.
  } else if (FLAGS_demo_name == "jacktoy") {
    drake::geometry::GeometryId capsule1_geoms =
        plant_lcs.GetCollisionGeometriesForBody(
            plant_lcs.GetBodyByName("capsule_1"))[0];
    drake::geometry::GeometryId capsule2_geoms =
        plant_lcs.GetCollisionGeometriesForBody(
            plant_lcs.GetBodyByName("capsule_2"))[0];
    drake::geometry::GeometryId capsule3_geoms =
        plant_lcs.GetCollisionGeometriesForBody(
            plant_lcs.GetBodyByName("capsule_3"))[0];

    drake::geometry::GeometryId capsule1_sphere1_geoms =
        plant_lcs.GetCollisionGeometriesForBody(
            plant_lcs.GetBodyByName("capsule_1"))[1];
    drake::geometry::GeometryId capsule1_sphere2_geoms =
        plant_lcs.GetCollisionGeometriesForBody(
            plant_lcs.GetBodyByName("capsule_1"))[2];
    drake::geometry::GeometryId capsule2_sphere1_geoms =
        plant_lcs.GetCollisionGeometriesForBody(
            plant_lcs.GetBodyByName("capsule_2"))[1];
    drake::geometry::GeometryId capsule2_sphere2_geoms =
        plant_lcs.GetCollisionGeometriesForBody(
            plant_lcs.GetBodyByName("capsule_2"))[2];
    drake::geometry::GeometryId capsule3_sphere1_geoms =
        plant_lcs.GetCollisionGeometriesForBody(
            plant_lcs.GetBodyByName("capsule_3"))[1];
    drake::geometry::GeometryId capsule3_sphere2_geoms =
        plant_lcs.GetCollisionGeometriesForBody(
            plant_lcs.GetBodyByName("capsule_3"))[2];

    contact_geoms["CAPSULE_1"] = capsule1_geoms;
    contact_geoms["CAPSULE_2"] = capsule2_geoms;
    contact_geoms["CAPSULE_3"] = capsule3_geoms;
    contact_geoms["CAPSULE_1_SPHERE_1"] = capsule1_sphere1_geoms;
    contact_geoms["CAPSULE_1_SPHERE_2"] = capsule1_sphere2_geoms;
    contact_geoms["CAPSULE_2_SPHERE_1"] = capsule2_sphere1_geoms;
    contact_geoms["CAPSULE_2_SPHERE_2"] = capsule2_sphere2_geoms;
    contact_geoms["CAPSULE_3_SPHERE_1"] = capsule3_sphere1_geoms;
    contact_geoms["CAPSULE_3_SPHERE_2"] = capsule3_sphere2_geoms;

    ee_contact_pairs.push_back(
        SortedPair(contact_geoms["EE"], contact_geoms["CAPSULE_1"]));
    ee_contact_pairs.push_back(
        SortedPair(contact_geoms["EE"], contact_geoms["CAPSULE_2"]));
    ee_contact_pairs.push_back(
        SortedPair(contact_geoms["EE"], contact_geoms["CAPSULE_3"]));

    ground_object_contact_pairs.push_back(SortedPair(
        contact_geoms["CAPSULE_1_SPHERE_1"], contact_geoms["GROUND"]));
    ground_object_contact_pairs.push_back(SortedPair(
        contact_geoms["CAPSULE_1_SPHERE_2"], contact_geoms["GROUND"]));
    ground_object_contact_pairs.push_back(SortedPair(
        contact_geoms["CAPSULE_2_SPHERE_1"], contact_geoms["GROUND"]));
    ground_object_contact_pairs.push_back(SortedPair(
        contact_geoms["CAPSULE_2_SPHERE_2"], contact_geoms["GROUND"]));
    ground_object_contact_pairs.push_back(SortedPair(
        contact_geoms["CAPSULE_3_SPHERE_1"], contact_geoms["GROUND"]));
    ground_object_contact_pairs.push_back(SortedPair(
        contact_geoms["CAPSULE_3_SPHERE_2"], contact_geoms["GROUND"]));
  } else if (FLAGS_demo_name == "push_t") {
    drake::geometry::GeometryId vertical_geoms =
        plant_lcs.GetCollisionGeometriesForBody(
            plant_lcs.GetBodyByName("vertical_link"))[0];
    drake::geometry::GeometryId horizontal_geoms =
        plant_lcs.GetCollisionGeometriesForBody(
            plant_lcs.GetBodyByName("horizontal_link"))[0];

    drake::geometry::GeometryId top_left_sphere_geoms =
        plant_lcs.GetCollisionGeometriesForBody(
            plant_lcs.GetBodyByName("vertical_link"))[1];
    drake::geometry::GeometryId top_right_sphere_geoms =
        plant_lcs.GetCollisionGeometriesForBody(
            plant_lcs.GetBodyByName("vertical_link"))[2];
    drake::geometry::GeometryId bottom_sphere_geoms =
        plant_lcs.GetCollisionGeometriesForBody(
            plant_lcs.GetBodyByName("vertical_link"))[3];

    contact_geoms["VERTICAL_LINK"] = vertical_geoms;
    contact_geoms["HORIZONTAL_LINK"] = horizontal_geoms;
    contact_geoms["TOP_LEFT_SPHERE"] = top_left_sphere_geoms;
    contact_geoms["TOP_RIGHT_SPHERE"] = top_right_sphere_geoms;
    contact_geoms["BOTTOM_SPHERE"] = bottom_sphere_geoms;

    ee_contact_pairs.push_back(
        SortedPair(contact_geoms["EE"], contact_geoms["HORIZONTAL_LINK"]));
    ee_contact_pairs.push_back(
        SortedPair(contact_geoms["EE"], contact_geoms["VERTICAL_LINK"]));

    ground_object_contact_pairs.push_back(
        SortedPair(contact_geoms["TOP_LEFT_SPHERE"], contact_geoms["GROUND"]));
    ground_object_contact_pairs.push_back(
        SortedPair(contact_geoms["TOP_RIGHT_SPHERE"], contact_geoms["GROUND"]));
    ground_object_contact_pairs.push_back(
        SortedPair(contact_geoms["BOTTOM_SPHERE"], contact_geoms["GROUND"]));
  } else if (FLAGS_demo_name == "anything") {
    if (sampling_c3_options.include_walls) {
      drake::geometry::GeometryId left_wall_geoms =
          plant_lcs.GetCollisionGeometriesForBody(
              plant_lcs.GetBodyByName("left_wall"))[0];
      drake::geometry::GeometryId right_wall_geoms =
          plant_lcs.GetCollisionGeometriesForBody(
              plant_lcs.GetBodyByName("right_wall"))[0];
      drake::geometry::GeometryId front_wall_geoms =
          plant_lcs.GetCollisionGeometriesForBody(
              plant_lcs.GetBodyByName("front_wall"))[0];
      drake::geometry::GeometryId back_wall_geoms =
          plant_lcs.GetCollisionGeometriesForBody(
              plant_lcs.GetBodyByName("back_wall"))[0];

      contact_geoms["LEFT_WALL"] = left_wall_geoms;
      contact_geoms["RIGHT_WALL"] = right_wall_geoms;
      contact_geoms["FRONT_WALL"] = front_wall_geoms;
      contact_geoms["BACK_WALL"] = back_wall_geoms;
    }

    std::vector<std::vector<GeometryId>> all_object_geoms;
    for (int i = 0; i < controller_params.base_names.size();
         i++) {  // exclude ee/ground
      std::string body_name = controller_params.base_names.at(i);
      const std::vector<drake::geometry::GeometryId>& object_geoms =
          plant_lcs.GetCollisionGeometriesForBody(
              plant_lcs.GetBodyByName(body_name));

      // Each object must contain at least 4 collision geometries:
      // 1. The main body: it can be a single mesh or decomposed into multiple
      // convex pieces
      // 2. 3 spheres on the top left, top right, and bottom of the object
      DRAKE_DEMAND(object_geoms.size() >= 4);
      const auto& top_left_sphere_geoms =
          plant_lcs.GetCollisionGeometriesForBody(
              plant_lcs.GetBodyByName(body_name))[object_geoms.size() - 3];
      const auto& top_right_sphere_geoms =
          plant_lcs.GetCollisionGeometriesForBody(
              plant_lcs.GetBodyByName(body_name))[object_geoms.size() - 2];
      const auto& bottom_sphere_geoms = plant_lcs.GetCollisionGeometriesForBody(
          plant_lcs.GetBodyByName(body_name))[object_geoms.size() - 1];
      contact_geoms["TOP_LEFT_SPHERE_" + std::to_string(i)] =
          top_left_sphere_geoms;
      contact_geoms["TOP_RIGHT_SPHERE_" + std::to_string(i)] =
          top_right_sphere_geoms;
      contact_geoms["BOTTOM_SPHERE_" + std::to_string(i)] = bottom_sphere_geoms;

      const std::vector<drake::geometry::GeometryId>
          object_geoms_without_spheres =
              std::vector<drake::geometry::GeometryId>(object_geoms.begin(),
                                                       object_geoms.end() - 3);

      if (sampling_c3_options.include_walls) {
        std::vector<GeometryId> wall_geoms{
            contact_geoms["LEFT_WALL"],
            contact_geoms["RIGHT_WALL"],
            contact_geoms["FRONT_WALL"],
        };
        if (sampling_c3_options.include_back_wall) {
          wall_geoms.push_back(contact_geoms["BACK_WALL"]);
        }
        std::vector<SortedPair<GeometryId>> convex_piece_pairs;
        for (const auto& wall_geom : wall_geoms) {
          for (const auto& object_geom : object_geoms_without_spheres) {
            convex_piece_pairs.emplace_back(wall_geom, object_geom);
          }
        }
        wall_object_contact_pairs.push_back(std::move(convex_piece_pairs));
      }

      for (int j = 0; j < object_geoms.size() - 3; j++) {
        ee_contact_pairs.push_back(
            SortedPair(contact_geoms["EE"], object_geoms[j]));
      }
      all_object_geoms.push_back(object_geoms_without_spheres);

      ground_object_contact_pairs.push_back(
          SortedPair(contact_geoms["TOP_LEFT_SPHERE_" + std::to_string(i)],
                     contact_geoms["GROUND"]));
      ground_object_contact_pairs.push_back(
          SortedPair(contact_geoms["TOP_RIGHT_SPHERE_" + std::to_string(i)],
                     contact_geoms["GROUND"]));
      ground_object_contact_pairs.push_back(
          SortedPair(contact_geoms["BOTTOM_SPHERE_" + std::to_string(i)],
                     contact_geoms["GROUND"]));
    }

    // Object-object contact pairs (excluding end effector), each pair of
    // convex pieces for each pair of objects
    for (int i = 0; i + 1 < controller_params.num_objects; i++) {
      for (int j = i + 1; j < controller_params.num_objects; j++) {
        std::vector<SortedPair<GeometryId>> convex_piece_pairs;
        const std::vector<GeometryId>& object_1_geoms = all_object_geoms.at(i);
        const std::vector<GeometryId>& object_2_geoms = all_object_geoms.at(j);

        for (const auto& g1 : object_1_geoms) {
          for (const auto& g2 : object_2_geoms) {
            convex_piece_pairs.emplace_back(g1, g2);
          }
        }
        object_object_contact_pairs.push_back(std::move(convex_piece_pairs));
      }
    }
  } else {
    throw std::runtime_error("Unknown --demo_name value: " + FLAGS_demo_name);
  }
  if (!is_3d_printer_demo && !is_t_in_hole_demo && !is_block_ramp_demo) {
    // Order: EE-ground, EE-object, object-ground, object-object, object-wall.
    contact_pairs.push_back(ee_ground_contact);
    contact_pairs.push_back(ee_contact_pairs);
    contact_pairs.push_back(ground_object_contact_pairs);
    for (const auto& obj_obj_pair : object_object_contact_pairs) {
      contact_pairs.push_back(obj_obj_pair);
    }
    for (const auto& wall_obj_pair : wall_object_contact_pairs) {
      contact_pairs.push_back(wall_obj_pair);
    }
  }

  // Piece together the diagram.
  DiagramBuilder<double> builder;

  assert(lcm_channel_params.object_state_channels.size() ==
         controller_params.num_objects);
  std::vector<LcmSubscriberSystem*> object_state_subs;
  for (int i = 0; i < controller_params.num_objects; ++i) {
    object_state_subs.push_back(
        builder.AddSystem(LcmSubscriberSystem::Make<dairlib::lcmt_object_state>(
            lcm_channel_params.object_state_channels.at(i), &lcm)));
  }
  auto franka_state_receiver =
      builder.AddSystem<systems::RobotOutputReceiver>(plant_franka);

  std::vector<systems::ObjectStateReceiver*> object_state_receivers;
  for (int i = 0; i < object_indices.size(); ++i) {
    object_state_receivers.push_back(
        builder.AddSystem<systems::ObjectStateReceiver>(
            plant_lcs, object_indices_lcs.at(i)));
  }

  auto radio_sub =
      builder.AddSystem(LcmSubscriberSystem::Make<dairlib::lcmt_radio_out>(
          lcm_channel_params.radio_channel, &lcm));

  auto reduced_order_model_receiver =
      builder.AddSystem<systems::FrankaKinematics>(
          plant_franka, franka_context.get(), plant_object,
          object_context.get(), kEndEffectorName, controller_params.base_names,
          controller_params.include_end_effector_orientation);

  std::cout << "Before target generator" << std::endl;
  // Select the target generator based on the demo.
  std::unique_ptr<systems::SamplingC3GoalGenerator> target_generator;
  if (FLAGS_demo_name == "jacktoy") {
    target_generator =
        std::make_unique<systems::SamplingC3GoalGeneratorJacktoy>(
            plant_object, controller_params.goal_params, object_indices);
  } else if (FLAGS_demo_name == "push_t") {
    target_generator = std::make_unique<systems::SamplingC3GoalGeneratorPlanar>(
        plant_object, controller_params.goal_params, object_indices);
  } else if (FLAGS_demo_name == "anything" || is_t_in_hole_demo) {
    target_generator = std::make_unique<systems::SamplingC3GoalGeneratorPlanar>(
        plant_object, controller_params.goal_params, object_indices);
  } else if (is_3d_printer_demo || is_block_ramp_demo) {
    const Eigen::Vector4d& quat =
        controller_params.goal_params.fixed_target_orientations.at(0);
    std::vector<std::vector<Eigen::Quaterniond>> nominal_orientations{
        {Eigen::Quaterniond(quat[0], quat[1], quat[2], quat[3])}};
    target_generator = std::make_unique<systems::SamplingC3GoalGenerator>(
        plant_object, controller_params.goal_params, nominal_orientations,
        object_indices);
  } else {
    throw std::runtime_error("Unknown --demo_name value: " + FLAGS_demo_name);
  }
  auto* control_target = builder.AddSystem(std::move(target_generator));

  // Input sizes are EE position (3), object pose (7), EE velocity (3), object
  // velocities (6).
  std::vector<int> input_sizes = {3};                        // ee position
  for (int i = 0; i < controller_params.num_objects; i++) {  // object pose
    input_sizes.push_back(7);
  }
  input_sizes.push_back(3);  // ee velocity
  for (int i = 0; i < controller_params.num_objects;
       i++) {  // object velocities
    input_sizes.push_back(6);
  }

  // Final target state mux (target_state_mux removed).
  auto final_target_state_mux =
      builder.AddSystem<drake::systems::Multiplexer>(input_sizes);
  auto end_effector_zero_velocity_source =
      builder.AddSystem<drake::systems::ConstantVectorSource>(
          VectorXd::Zero(3));
  auto object_zero_velocity_source =
      builder.AddSystem<drake::systems::ConstantVectorSource>(
          VectorXd::Zero(6));
  auto target_gen_info_publisher = builder.AddSystem(
      LcmPublisherSystem::Make<dairlib::lcmt_timestamped_saved_traj>(
          lcm_channel_params.target_generator_info_channel, &lcm,
          TriggerTypeSet({TriggerType::kForced})));

  std::cout << "Before muxes" << std::endl;

  builder.Connect(control_target->get_output_port_target_gen_info(),
                  target_gen_info_publisher->get_input_port());

  // Connect goal_generator to final_target_state_mux only.
  // Port 0 ee target
  builder.Connect(control_target->get_output_port_end_effector_target(),
                  final_target_state_mux->get_input_port(0));

  // Ports 1 to n object targets
  std::vector<const OutputPort<double>*> output_ports_object_final_target =
      control_target->get_output_ports_object_final_target();
  for (int i = 0; i < controller_params.num_objects; i++) {
    builder.Connect(*(output_ports_object_final_target.at(i)),
                    final_target_state_mux->get_input_port(i + 1));
  }

  // Port n+1 ee velo target
  builder.Connect(end_effector_zero_velocity_source->get_output_port(),
                  final_target_state_mux->get_input_port(
                      controller_params.num_objects + 1));

  // Ports (n+2) to (2n+1) constant vector
  for (int i = 0; i < controller_params.num_objects; i++) {
    builder.Connect(object_zero_velocity_source->get_output_port(),
                    final_target_state_mux->get_input_port(
                        i + controller_params.num_objects + 2));
  }

  // Subscribers for LLM_sample and LLM_subgoal
  auto llm_sample_sub =
      builder.AddSystem(LcmSubscriberSystem::Make<dairlib::lcmt_c3_state>(
          lcm_channel_params.LLM_sample, &lcm));
  auto llm_sample_receiver = builder.AddSystem<C3StateReceiver>(3);
  builder.Connect(llm_sample_sub->get_output_port(),
                  llm_sample_receiver->get_input_port(0));

  auto llm_subgoal_sub =
      builder.AddSystem(LcmSubscriberSystem::Make<dairlib::lcmt_c3_state>(
          lcm_channel_params.LLM_subgoal, &lcm));
  auto llm_subgoal_receiver = builder.AddSystem<C3StateReceiver>(
      plant_lcs.num_positions() + plant_lcs.num_velocities(), true);
  builder.Connect(llm_subgoal_sub->get_output_port(),
                  llm_subgoal_receiver->get_input_port(0));
  builder.Connect(final_target_state_mux->get_output_port(),
                  llm_subgoal_receiver->get_input_port(1));

  // LLM C3 controller.
  auto controller = builder.AddSystem<systems::LLMC3Controller>(
      plant_lcs, &plant_lcs_context, *plant_lcs_autodiff,
      plant_lcs_context_ad.get(), contact_pairs, controller_params, true);
  // The OSC (sim) or Franka driver (hardware) compensates the arm's gravity;
  // do not also send the LCS end effector's weight as a force target.
  controller->set_remove_actor_gravity_from_force_target(true);
  if (sampling_c3_options.ee_acceleration_cost.value_or(0) > 0) {
    // The LCS velocity block starts with the end effector's 3 velocities.
    controller->set_acceleration_cost(
        sampling_c3_options.ee_acceleration_cost.value(), 3);
  }
  if (is_3d_printer_demo || is_block_ramp_demo) {
    // Object-ramp (group 3) pairs every corner sphere with every convex ramp
    // piece; resolve each sphere at most once.
    controller->set_one_contact_per_object_geometry_groups({3});
  }
  if (is_block_ramp_demo) {
    controller->set_tilt_footprint(BlockRampTiltFootprint());
  }
  if (FLAGS_hybrid_lqr) {
    // Hybrid LQR about the LLM's predicted states (query_LLM_lqr.py).
    controller->set_hybrid_lqr(systems::HybridLQROptionsFromFlags());
    auto reference_sub =
        builder.AddSystem(LcmSubscriberSystem::Make<dairlib::lcmt_saved_traj>(
            FLAGS_lqr_reference_channel, &lcm));
    builder.Connect(reference_sub->get_output_port(),
                    controller->get_input_port_lqr_reference());
  }
  if (!FLAGS_c3_inspection_channel.empty()) {
    controller->set_c3_inspection(true);
    auto inspection_publisher =
        builder.AddSystem<systems::C3InspectionPublisher>(
            FLAGS_c3_inspection_channel, &lcm);
    builder.Connect(controller->get_output_port_c3_inspection(),
                    inspection_publisher->get_input_port(0));
  }

  // Systems for publishing the current planned trajectories.
  auto actor_trajectory_sender_curr_plan = builder.AddSystem(
      LcmPublisherSystem::Make<dairlib::lcmt_timestamped_saved_traj>(
          lcm_channel_params.c3_actor_curr_plan_channel, &lcm,
          TriggerTypeSet({TriggerType::kForced})));
  auto object_trajectory_sender_curr_plan = builder.AddSystem(
      LcmPublisherSystem::Make<dairlib::lcmt_timestamped_saved_traj>(
          lcm_channel_params.c3_object_curr_plan_channel, &lcm,
          TriggerTypeSet({TriggerType::kForced})));

  // Systems for publishing the tracking output.
  auto actor_c3_execution_trajectory_sender = builder.AddSystem(
      LcmPublisherSystem::Make<dairlib::lcmt_timestamped_saved_traj>(
          lcm_channel_params.c3_trajectory_exec_actor_channel, &lcm,
          TriggerTypeSet({TriggerType::kForced})));
  auto actor_repos_execution_trajectory_sender = builder.AddSystem(
      LcmPublisherSystem::Make<dairlib::lcmt_timestamped_saved_traj>(
          lcm_channel_params.repos_trajectory_exec_actor_channel, &lcm,
          TriggerTypeSet({TriggerType::kForced})));
  auto actor_tracking_trajectory_sender = builder.AddSystem(
      LcmPublisherSystem::Make<dairlib::lcmt_timestamped_saved_traj>(
          lcm_channel_params.tracking_trajectory_actor_channel, &lcm,
          TriggerTypeSet({TriggerType::kForced})));

  // Debugging publishers.
  auto controller_debug_publisher = builder.AddSystem(
      LcmPublisherSystem::Make<dairlib::lcmt_sampling_c3_debug>(
          lcm_channel_params.sampling_c3_debug_channel, &lcm,
          TriggerTypeSet({TriggerType::kForced})));
  auto is_c3_mode_publisher = builder.AddSystem(
      LcmPublisherSystem::Make<dairlib::lcmt_timestamped_saved_traj>(
          lcm_channel_params.is_c3_mode_channel, &lcm,
          TriggerTypeSet({TriggerType::kForced})));

  // Dynamically feasible plan publishers (current plan).
  auto dynamically_feasible_curr_plan_actor_publisher = builder.AddSystem(
      LcmPublisherSystem::Make<dairlib::lcmt_timestamped_saved_traj>(
          lcm_channel_params.dynamically_feasible_curr_actor_plan_channel, &lcm,
          TriggerTypeSet({TriggerType::kForced})));
  auto dynamically_feasible_curr_plan_object_publisher = builder.AddSystem(
      LcmPublisherSystem::Make<dairlib::lcmt_timestamped_saved_traj>(
          lcm_channel_params.dynamically_feasible_curr_plan_channel, &lcm,
          TriggerTypeSet({TriggerType::kForced})));

  std::vector<std::string> state_names = {"end_effector_x", "end_effector_y",
                                          "end_effector_z"};

  std::vector<std::string> object_pose_names = {
      "object_qw", "object_qx", "object_qy", "object_qz",
      "object_x",  "object_y",  "object_z"};
  std::vector<std::string> object_velo_names = {"object_wx", "object_wy",
                                                "object_wz", "object_vx",
                                                "object_vy", "object_vz"};
  for (int i = 0; i < controller_params.num_objects; i++) {
    for (int j = 0; j < object_pose_names.size(); j++) {
      std::string item = object_pose_names.at(j) + "_" + std::to_string(i);
      state_names.push_back(item);
    }
  }
  state_names.push_back("end_effector_vx");
  state_names.push_back("end_effector_vy");
  state_names.push_back("end_effector_vz");

  for (int i = 0; i < controller_params.num_objects; i++) {
    for (int j = 0; j < object_velo_names.size(); j++) {
      std::string item = object_velo_names.at(j) + "_" + std::to_string(i);
      state_names.push_back(item);
    }
  }

  // C3 state senders: actual, target, and final target.
  auto c3_state_sender = builder.AddSystem<systems::C3StateSender>(
      plant_lcs.num_positions() + plant_lcs.num_velocities(), state_names);
  auto c3_target_state_publisher =
      builder.AddSystem(LcmPublisherSystem::Make<dairlib::lcmt_c3_state>(
          lcm_channel_params.c3_target_state_channel, &lcm,
          TriggerTypeSet({TriggerType::kForced})));
  auto c3_actual_state_publisher =
      builder.AddSystem(LcmPublisherSystem::Make<dairlib::lcmt_c3_state>(
          lcm_channel_params.c3_actual_state_channel, &lcm,
          TriggerTypeSet({TriggerType::kForced})));
  auto c3_final_target_state_publisher =
      builder.AddSystem(LcmPublisherSystem::Make<dairlib::lcmt_c3_state>(
          lcm_channel_params.c3_final_target_state_channel, &lcm,
          TriggerTypeSet({TriggerType::kForced})));

  builder.Connect(franka_state_receiver->get_output_port(),
                  reduced_order_model_receiver->get_input_port_franka_state());
  for (int i = 0; i < controller_params.num_objects; i++) {
    auto* noise = builder.AddSystem(systems::ObjectPoseNoise::FromStd(
        controller_params.enable_object_pose_noise.value_or(false),
        controller_params.object_pose_noise_position_std,
        controller_params.object_pose_noise_orientation_std_deg));
    builder.Connect(object_state_subs.at(i)->get_output_port(),
                    noise->get_input_port());
    builder.Connect(noise->get_output_port(),
                    object_state_receivers.at(i)->get_input_port());
    if (controller_params.enable_object_pose_noise.value_or(false)) {
      auto* noisy_publisher = builder.AddSystem(
          LcmPublisherSystem::Make<dairlib::lcmt_object_state>(
              systems::NoisyObjectStateChannel(
                  lcm_channel_params.object_state_channels.at(i)),
              &lcm, TriggerTypeSet({TriggerType::kForced})));
      builder.Connect(noise->get_output_port(), noisy_publisher->get_input_port());
    }
  }

  std::vector<const drake::systems::InputPort<double>*>
      reduced_order_model_receivers =
          reduced_order_model_receiver->get_input_ports_object_state();
  for (int i = 0; i < controller_params.num_objects; i++) {
    builder.Connect(object_state_receivers.at(i)->get_output_port(),
                    *(reduced_order_model_receivers.at(i)));
  }

  builder.Connect(reduced_order_model_receiver->get_output_port_lcs_state(),
                  controller->get_input_port_lcs_state());

  std::vector<const drake::systems::InputPort<double>*>
      input_ports_object_state = control_target->get_input_ports_object_state();
  for (int i = 0; i < controller_params.num_objects; i++) {
    builder.Connect(object_state_receivers.at(i)->get_output_port(),
                    *(input_ports_object_state.at(i)));
  }

  // LLM inputs feed directly into the controller
  builder.Connect(llm_sample_receiver->get_output_port(0),
                  controller->get_input_port_sample());
  builder.Connect(llm_subgoal_receiver->get_output_port(0),
                  controller->get_input_port_target());
  builder.Connect(final_target_state_mux->get_output_port(),
                  controller->get_input_port_final_target());
  builder.Connect(radio_sub->get_output_port(),
                  controller->get_input_port_radio());
  builder.Connect(radio_sub->get_output_port(),
                  control_target->get_input_port_radio());

  builder.Connect(controller->get_output_port_c3_solution_curr_plan_actor(),
                  actor_trajectory_sender_curr_plan->get_input_port());
  builder.Connect(controller->get_output_port_c3_solution_curr_plan_object(),
                  object_trajectory_sender_curr_plan->get_input_port());

  C3OutputGenerator::AddLcmPublisherToBuilder(
      builder, controller->get_output_port_c3_solution_curr_plan(),
      controller->get_output_port_c3_intermediates_curr_plan(),
      lcm_channel_params.c3_debug_output_curr_channel, &lcm,
      TriggerTypeSet({TriggerType::kForced}));
  ContactForceGenerator::AddLcmPublisherToBuilder(
      builder, controller->get_output_port_c3_solution_curr_plan(),
      controller->get_output_port_lcs_contact_jacobian_curr_plan(),
      lcm_channel_params.c3_force_curr_channel, &lcm,
      TriggerTypeSet({TriggerType::kForced}));

  builder.Connect(
      controller->get_output_port_dynamically_feasible_curr_plan_actor(),
      dynamically_feasible_curr_plan_actor_publisher->get_input_port());
  builder.Connect(
      controller->get_output_port_dynamically_feasible_curr_plan_object(),
      dynamically_feasible_curr_plan_object_publisher->get_input_port());

  builder.Connect(llm_subgoal_receiver->get_output_port(0),
                  c3_state_sender->get_input_port_target_state());
  builder.Connect(final_target_state_mux->get_output_port(),
                  c3_state_sender->get_input_port_final_target_state());
  builder.Connect(reduced_order_model_receiver->get_output_port_lcs_state(),
                  c3_state_sender->get_input_port_actual_state());
  builder.Connect(c3_state_sender->get_output_port_target_c3_state(),
                  c3_target_state_publisher->get_input_port());
  builder.Connect(c3_state_sender->get_output_port_final_target_c3_state(),
                  c3_final_target_state_publisher->get_input_port());
  builder.Connect(c3_state_sender->get_output_port_actual_c3_state(),
                  c3_actual_state_publisher->get_input_port());

  builder.Connect(controller->get_output_port_c3_traj_execute_actor(),
                  actor_c3_execution_trajectory_sender->get_input_port());
  builder.Connect(controller->get_output_port_repos_traj_execute_actor(),
                  actor_repos_execution_trajectory_sender->get_input_port());
  builder.Connect(controller->get_output_port_traj_execute_actor(),
                  actor_tracking_trajectory_sender->get_input_port());
  builder.Connect(controller->get_output_port_is_c3_mode(),
                  is_c3_mode_publisher->get_input_port());
  builder.Connect(controller->get_output_port_debug(),
                  controller_debug_publisher->get_input_port());

  std::cout << "Before drawandsave" << std::endl;
  auto owned_diagram = builder.Build();
  owned_diagram->set_name(("LLM_c3_controller_" + FLAGS_demo_name));
  plant_lcs_diagram->set_name(("LLM_c3_lcs_plant" + FLAGS_demo_name));
  DrawAndSaveDiagramGraph(*owned_diagram);
  DrawAndSaveDiagramGraph(*plant_lcs_diagram);

  // Run lcm-driven simulation.  The buffer size argument is needed to ensure
  // the latest messages are used in the control loop.  See
  // https://github.com/DAIRLab/dairlib/pull/366 for more details.
  int lcm_buffer_size = 200;
  std::shared_ptr<Diagram<double>> shared_diagram = std::move(owned_diagram);
  systems::LcmDrivenLoop<dairlib::lcmt_robot_output> loop(
      &lcm, shared_diagram, franka_state_receiver,
      lcm_channel_params.franka_state_channel, true, lcm_buffer_size);
  std::cout << "constructed loop" << std::endl;

  LcmHandleSubscriptionsUntil(&lcm, [&]() {
    int total_count = 0;
    for (const auto& sub : object_state_subs) {
      if (sub->GetInternalMessageCount() <= 1) {
        return false;
      }
    }
    return true;
  });
  std::cout << "After LcmHandleSubscriptionsUntil" << std::endl;
  loop.Simulate();
  return 0;
}

}  // namespace dairlib

int main(int argc, char* argv[]) { return dairlib::DoMain(argc, argv); }
