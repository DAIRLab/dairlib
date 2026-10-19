#include <iostream>
#include <stdexcept>

#include <gflags/gflags.h>
#include <drake/multibody/plant/multibody_plant.h>
#include <drake/systems/framework/diagram_builder.h>

#include "dairlib/lcmt_radio_out.hpp"
#include "examples/sampling_c3/parameter_headers/sampling_c3_controller_params.h"
#include "examples/sampling_c3/sampling_c3_utils.h"
#include "lcm/lcm_trajectory.h"
#include "systems/controllers/LLM_c3_controller.h"
#include "systems/controllers/osc/end_effector_position.h"
#include "systems/trajectory_optimization/lcm_trajectory_systems.h"

DEFINE_string(options_file, "", "Optional C3 options YAML for controlled tuning comparisons");
DEFINE_double(sample_x, 0.6083, "Measured end-effector/sample world x");
DEFINE_double(sample_y, 0.1878, "Measured end-effector/sample world y");
DEFINE_double(goal_x, 0.47, "LLM peg subgoal x");
DEFINE_double(goal_y, 0.12, "LLM peg subgoal y");
DEFINE_double(goal_yaw, 0, "LLM peg subgoal yaw");
DEFINE_double(peg_yaw, M_PI / 4, "Current peg yaw");
DEFINE_string(peg_model, "", "Optional controller peg SDF for model comparisons");
DEFINE_int32(steps, 1, "Number of replans with the measured state held constant");
DEFINE_bool(verify, true, "Assert planar motion and C3-to-OSC reference delivery");
DEFINE_bool(check_direction, false, "Check translation follows the peg subgoal");
DEFINE_bool(direction_cases, false, "Run opposing and perpendicular push regressions");

void RunDiagnostic() {
  auto params = drake::yaml::LoadYamlFile<SamplingC3ControllerParams>(
      "examples/sampling_c3/T_in_hole/parameters/sampling_c3_controller_params.yaml");
  if (!FLAGS_options_file.empty()) {
    params.sampling_c3_options = drake::yaml::LoadYamlFile<SamplingC3Options>(FLAGS_options_file);
  }
  if (!FLAGS_peg_model.empty()) params.object_models = {FLAGS_peg_model};
  const auto& options = params.sampling_c3_options;
  drake::systems::DiagramBuilder<double> builder;
  auto [plant, scene_graph] = drake::multibody::AddMultibodyPlantSceneGraph(&builder, 0.0);
  dairlib::AddLCSModelsToPlant(&plant, &scene_graph, params.object_models, false, false);
  dairlib::AddTInHoleToFrankaPlant(&plant, &scene_graph);
  plant.Finalize();
  auto plant_ad = drake::systems::System<double>::ToAutoDiffXd(plant);
  auto diagram = builder.Build();
  auto diagram_context = diagram->CreateDefaultContext();
  auto& plant_context = plant.GetMyMutableContextFromRoot(diagram_context.get());
  auto context_ad = plant_ad->CreateDefaultContext();
  auto pairs = dairlib::BuildTInHoleContactPairs(plant, params.base_names);
  dairlib::systems::LLMC3Controller controller(
      plant, &plant_context, *plant_ad, context_ad.get(), pairs, params, false);
  auto context = controller.CreateDefaultContext();
  Eigen::VectorXd measured = Eigen::VectorXd::Zero(plant.num_positions() + plant.num_velocities());
  measured.head<3>() << FLAGS_sample_x, FLAGS_sample_y, params.sampling_params.z_height;
  measured.segment<7>(3) << std::cos(FLAGS_peg_yaw / 2), 0, 0, std::sin(FLAGS_peg_yaw / 2), 0.5, 0.15, -0.009;
  Eigen::VectorXd desired = measured;
  desired.segment<7>(3) << std::cos(FLAGS_goal_yaw / 2), 0, 0, std::sin(FLAGS_goal_yaw / 2), FLAGS_goal_x, FLAGS_goal_y, -0.009;
  Eigen::VectorXd final = desired;
  final.segment<4>(3) = params.goal_params.fixed_target_orientations[0];
  final.segment<3>(7) = params.goal_params.fixed_target_positions[0];
  controller.get_input_port_target().FixValue(context.get(), desired);
  controller.get_input_port_final_target().FixValue(context.get(), final);
  controller.get_input_port_sample().FixValue(context.get(), measured.head<3>().eval());
  dairlib::lcmt_radio_out radio{};
  radio.channel[12] = 1;  // Force C3 to isolate planning from mode switching.
  controller.get_input_port_radio().FixValue(context.get(), radio);
  for (int step = 0; step < FLAGS_steps; ++step) {
    const double time = 10 + step * 0.05;
    context->SetTime(time);
    dairlib::systems::TimestampedVector<double> state(measured);
    state.set_timestamp(time);
    controller.get_input_port_lcs_state().FixValue(context.get(), state);
    auto discrete = controller.AllocateDiscreteVariables();
    controller.CalcForcedDiscreteVariableUpdate(*context, discrete.get());
    context->get_mutable_discrete_state().SetFrom(*discrete);
  }
  const auto& message = controller.get_output_port_traj_execute_actor()
      .Eval<dairlib::lcmt_timestamped_saved_traj>(*context);
  // Exercise the same wire format and receiver used by franka_osc_controller.
  const int message_size = message.getEncodedSize();
  std::vector<uint8_t> bytes(message_size);
  if (message.encode(bytes.data(), 0, message_size) != message_size) {
    throw std::runtime_error("Failed to encode the C3 execution trajectory");
  }
  dairlib::lcmt_timestamped_saved_traj decoded;
  if (decoded.decode(bytes.data(), 0, message_size) != message_size) {
    throw std::runtime_error("Failed to decode the C3 execution trajectory");
  }
  dairlib::LcmTrajectory trajectory(decoded.saved_traj);
  const auto& position = trajectory.GetTrajectory("end_effector_position_target");
  const auto& force = trajectory.GetTrajectory("end_effector_force_target");
  dairlib::systems::LcmTrajectoryReceiver receiver("end_effector_position_target");
  auto receiver_context = receiver.CreateDefaultContext();
  receiver.get_input_port_trajectory().FixValue(receiver_context.get(), decoded);
  const auto& received = receiver.get_output_port_trajectory()
      .Eval<drake::trajectories::Trajectory<double>>(*receiver_context);
  dairlib::EndEffectorPositionTrajectoryGenerator generator(
      plant, &plant_context, measured.head<3>(), true, "end_effector_simple");
  auto generator_context = generator.CreateDefaultContext();
  generator.get_input_port_trajectory().FixValue(generator_context.get(), received);
  radio.channel[14] = 0;
  generator.get_input_port_radio().FixValue(generator_context.get(), radio);
  const auto& osc_trajectory = generator.get_output_port(0)
      .Eval<drake::trajectories::Trajectory<double>>(*generator_context);
  const double start = position.time_vector[0];
  const double end = position.time_vector[position.time_vector.size() - 1];
  std::cout << "horizon=" << options.N << " dt=" << options.planning_dt_pose
            << " iterations=" << options.admm_iter << "\n"
            << "C3 position knots:\n" << position.datapoints << "\n"
            << "C3 force knots:\n" << force.datapoints << "\n"
            << "OSC reference start: " << osc_trajectory.value(start).transpose()
            << "\nOSC reference end: " << osc_trajectory.value(end).transpose() << "\n";
  const auto& actor = controller.get_output_port_c3_solution_curr_plan_actor()
      .Eval<dairlib::lcmt_timestamped_saved_traj>(*context);
  const auto raw = dairlib::LcmTrajectory(actor.saved_traj)
      .GetTrajectory("end_effector_position_target").datapoints;
  std::cout << "Raw C3 position/velocity:\n" << raw << "\n";
  const auto& objects = controller.get_output_port_c3_solution_curr_plan_object()
      .Eval<dairlib::lcmt_timestamped_saved_traj>(*context);
  const auto object = dairlib::LcmTrajectory(objects.saved_traj)
      .GetTrajectory("object_position_target_0").datapoints;
  std::cout << "Planned peg position/velocity:\n" << object << "\n";
  if (FLAGS_verify) {
    const double height = params.sampling_params.z_height;
    if (!position.datapoints.allFinite() || !force.datapoints.allFinite() ||
        !raw.allFinite() ||
        (raw.row(2).array() - height).abs().maxCoeff() > 1e-6 ||
        raw.row(5).cwiseAbs().maxCoeff() > 1e-6) {
      throw std::runtime_error("C3 optimized motion must remain in the execution plane");
    }
    const Eigen::Vector2d displacement = position.datapoints.topRows<2>().rightCols<1>() -
        position.datapoints.topRows<2>().leftCols<1>();
    if (displacement.norm() < 0.01) {
      throw std::runtime_error("Expected a nonstationary approach for this sample/subgoal");
    }
    if (FLAGS_check_direction) {
      const Eigen::Vector2d goal_direction = desired.segment<2>(7) - measured.segment<2>(7);
      const Eigen::Vector2d peg_displacement = object.topRows<2>().rightCols<1>() -
          object.topRows<2>().leftCols<1>();
      if (displacement.dot(goal_direction.normalized()) < 0.01 ||
          peg_displacement.dot(goal_direction.normalized()) < 0.001 ||
          std::abs(displacement.x() * goal_direction.y() -
                   displacement.y() * goal_direction.x()) >
              0.5 * displacement.norm() * goal_direction.norm()) {
        throw std::runtime_error("C3 motion does not follow the requested goal direction");
      }
    }
    dairlib::systems::LcmTrajectoryReceiver force_receiver("end_effector_force_target");
    auto force_context = force_receiver.CreateDefaultContext();
    force_receiver.get_input_port_trajectory().FixValue(force_context.get(), decoded);
    const auto& received_force = force_receiver.get_output_port_trajectory()
        .Eval<drake::trajectories::Trajectory<double>>(*force_context);
    for (int i = 0; i < position.time_vector.size(); ++i) {
      const double t = position.time_vector[i];
      if (!osc_trajectory.value(t).isApprox(position.datapoints.col(i), 1e-10) ||
          !received_force.value(t).isApprox(force.datapoints.col(i), 1e-10)) {
        throw std::runtime_error("OSC receiver changed a C3 position or force command");
      }
    }
    const double t = start + 0.25 * (position.time_vector[1] - start);
    const auto expected_velocity = (position.datapoints.col(1) - position.datapoints.col(0)) /
        (position.time_vector[1] - start);
    if (!osc_trajectory.EvalDerivative(t).isApprox(expected_velocity, 1e-10)) {
      throw std::runtime_error("OSC velocity reference does not follow the C3 trajectory");
    }
    std::cout << "PASS: moving planar C3 position/velocity and force reach the OSC receivers\n";
  }
}

int main(int argc, char** argv) {
  gflags::ParseCommandLineFlags(&argc, &argv, true);
  RunDiagnostic();
  if (FLAGS_direction_cases) {
    FLAGS_check_direction = true;
    FLAGS_peg_yaw = FLAGS_goal_yaw = 0;
    // Sample on the pushing side for each unilateral contact. Checking only
    // nonzero motion misses a controller that always travels southwest.
    const Eigen::Matrix<double, 4, 4> cases = (Eigen::Matrix<double, 4, 4>() <<
        0.60, 0.15, 0.46, 0.15,
        0.34, 0.15, 0.54, 0.15,
        0.55, 0.26, 0.50, 0.11,
        0.55, 0.04, 0.50, 0.19).finished();
    for (int i = 0; i < cases.rows(); ++i) {
      FLAGS_sample_x = cases(i, 0);
      FLAGS_sample_y = cases(i, 1);
      FLAGS_goal_x = cases(i, 2);
      FLAGS_goal_y = cases(i, 3);
      RunDiagnostic();
    }
  }
  return 0;
}
