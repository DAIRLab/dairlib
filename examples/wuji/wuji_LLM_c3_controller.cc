#include <chrono>
#include <iostream>
#include <thread>

#include <gflags/gflags.h>

#include "dairlib/lcmt_c3_state.hpp"
#include "dairlib/lcmt_radio_out.hpp"
#include "examples/sampling_c3/parameter_headers/lcm_channels.h"
#include "examples/wuji/wuji_planner.h"

#include "drake/common/yaml/yaml_io.h"
#include "drake/geometry/shape_specification.h"
#include "drake/lcm/drake_lcm.h"
#include "drake/multibody/plant/multibody_plant.h"
#include "drake/multibody/tree/prismatic_joint.h"
#include "drake/systems/framework/diagram_builder.h"

DEFINE_string(hand, "right", "left or right hand");
DEFINE_string(lcm_url, "udpm://239.255.76.67:7667?ttl=0", "LCM URL");
DEFINE_int32(steps, 0,
             "Run this many synthetic planning steps, then exit (0: live LCM)");

namespace {
using dairlib::lcmt_c3_state;
using drake::math::RigidTransformd;
using drake::multibody::SpatialInertia;
using drake::multibody::UnitInertia;
using Eigen::Vector3d;
using Eigen::VectorXd;
constexpr int kActors = 5;
constexpr int kActorDofs = 15;
constexpr int kStateSize = 43;

VectorXd ReadState(const lcmt_c3_state& message, int size) {
  if (message.num_states != size ||
      message.state.size() != static_cast<size_t>(size)) {
    throw std::runtime_error("Incorrect Wuji state message dimensions");
  }
  VectorXd value = Eigen::Map<const Eigen::VectorXf>(message.state.data(), size)
                       .cast<double>();
  if (!value.allFinite()) throw std::runtime_error("Non-finite Wuji state");
  return value;
}

void PublishState(drake::lcm::DrakeLcm* lcm, const std::string& channel,
                  const VectorXd& state, int64_t utime) {
  lcmt_c3_state msg{};
  msg.utime = utime;
  msg.num_states = state.size();
  msg.state.assign(state.data(), state.data() + state.size());
  msg.state_names.resize(state.size());
  for (int i = 0; i < state.size(); ++i)
    msg.state_names[i] = "x_" + std::to_string(i);
  drake::lcm::Publish(lcm, channel, msg);
}

int Main(int argc, char** argv) {
  gflags::ParseCommandLineFlags(&argc, &argv, true);
  DRAKE_THROW_UNLESS(FLAGS_hand == "left" || FLAGS_hand == "right");
  const dairlib::wuji::Settings settings(FLAGS_hand);
  const auto& config = settings.geometry;
  const auto& params = settings.controller;
  const auto& channels = settings.channels;
  dairlib::wuji::WujiPlanner planner(settings);
  auto& controller = planner.controller();
  const auto* context = &planner.context();
  VectorXd measured = VectorXd::Zero(kStateSize);
  for (int i = 0; i < kActors; ++i)
    measured.segment<3>(3 * i) = config.initial_positions[i];
  measured.segment<7>(15) = settings.initial_cube;
  VectorXd final = measured;
  final.segment<4>(15) = params.goal_params.fixed_target_orientations.at(0);
  final.segment<3>(19) = params.goal_params.fixed_target_positions.at(0);
  if (FLAGS_hand == "left") final[19] *= -1;
  final.tail(21).setZero();
  VectorXd subgoal = final, sample = VectorXd::Zero(kActorDofs);
  bool have_state = FLAGS_steps > 0, ready = false;
  bool have_sample = false;
  int64_t state_time = 0, last_state_time = -1;
  drake::lcm::DrakeLcm lcm(FLAGS_lcm_url);
  drake::lcm::Subscribe<lcmt_c3_state>(&lcm, channels.lcs_state_channel,
                                       [&](const auto& msg) {
                                         measured = ReadState(msg, kStateSize);
                                         state_time = msg.utime;
                                         have_state = true;
                                       });
  drake::lcm::Subscribe<lcmt_c3_state>(&lcm, channels.LLM_sample,
                                       [&](const auto& msg) {
                                         sample = ReadState(msg, kActorDofs);
                                         have_sample = !sample.isZero(1e-8);
                                       });
  drake::lcm::Subscribe<lcmt_c3_state>(
      &lcm, channels.LLM_subgoal,
      [&](const auto& msg) { subgoal = ReadState(msg, kStateSize); });
  drake::lcm::Subscribe<lcmt_c3_state>(
      &lcm, channels.reposition_ready_channel,
      [&](const auto& msg) { ready = ReadState(msg, 1)[0] > 0.5; });
  int steps = 0;
  while (FLAGS_steps == 0 || steps < FLAGS_steps) {
    if (FLAGS_steps == 0) {
      lcm.HandleSubscriptions(10);
      if (!have_state || state_time == last_state_time) continue;
    } else {
      state_time = static_cast<int64_t>((1 + steps * 0.05) * 1e6);
    }
    last_state_time = state_time;
    const double t = state_time * 1e-6;
    planner.Update(measured, sample, subgoal, final, ready && have_sample, t,
                   FLAGS_steps > 0);
    drake::lcm::Publish(
        &lcm, channels.tracking_trajectory_actor_channel,
        controller.get_output_port_traj_execute_actor()
            .Eval<dairlib::lcmt_timestamped_saved_traj>(*context));
    drake::lcm::Publish(&lcm, channels.sampling_c3_debug_channel,
                        controller.get_output_port_debug()
                            .Eval<dairlib::lcmt_sampling_c3_debug>(*context));
    PublishState(&lcm, channels.c3_actual_state_channel, measured, state_time);
    PublishState(&lcm, channels.c3_final_target_state_channel, final,
                 state_time);
    PublishState(&lcm, channels.c3_target_state_channel, subgoal, state_time);
    const auto publish_trajectory =
        [&](const std::string& channel,
            const drake::systems::OutputPort<double>& port) {
          if (!channel.empty()) {
            drake::lcm::Publish(
                &lcm, channel,
                port.Eval<dairlib::lcmt_timestamped_saved_traj>(*context));
          }
        };
    publish_trajectory(
        channels.c3_actor_curr_plan_channel,
        controller.get_output_port_c3_solution_curr_plan_actor());
    publish_trajectory(
        channels.c3_object_curr_plan_channel,
        controller.get_output_port_c3_solution_curr_plan_object());
    publish_trajectory(channels.c3_trajectory_exec_actor_channel,
                       controller.get_output_port_c3_traj_execute_actor());
    publish_trajectory(channels.repos_trajectory_exec_actor_channel,
                       controller.get_output_port_repos_traj_execute_actor());
    publish_trajectory(
        channels.dynamically_feasible_curr_actor_plan_channel,
        controller.get_output_port_dynamically_feasible_curr_plan_actor());
    publish_trajectory(
        channels.dynamically_feasible_curr_plan_channel,
        controller.get_output_port_dynamically_feasible_curr_plan_object());
    publish_trajectory(channels.is_c3_mode_channel,
                       controller.get_output_port_is_c3_mode());
    if (FLAGS_steps > 0) {
      const auto& solution =
          controller.get_output_port_c3_solution_curr_plan()
              .Eval<c3::systems::C3Output::C3Solution>(*context);
      DRAKE_THROW_UNLESS(solution.x_sol_.rows() == kStateSize);
      DRAKE_THROW_UNLESS(solution.u_sol_.rows() == kActorDofs);
      DRAKE_THROW_UNLESS(solution.x_sol_.allFinite() &&
                         solution.u_sol_.allFinite());
      // Unsupported sphere actors need gravity-compensating input; a zero-input
      // fallback is not a successful reduced-model solve.
      DRAKE_THROW_UNLESS(solution.u_sol_.cwiseAbs().maxCoeff() > 0.05);
      const auto& actor_plan =
          controller.get_output_port_c3_solution_curr_plan_actor()
              .Eval<dairlib::lcmt_timestamped_saved_traj>(*context);
      DRAKE_THROW_UNLESS(dairlib::LcmTrajectory(actor_plan.saved_traj)
                             .GetTrajectory("end_effector_position_target")
                             .datapoints.rows() == 30);
      controller.get_output_port_c3_solution_curr_plan_object()
          .Eval<dairlib::lcmt_timestamped_saved_traj>(*context);
      controller.get_output_port_dynamically_feasible_curr_plan_actor()
          .Eval<dairlib::lcmt_timestamped_saved_traj>(*context);
      controller.get_output_port_dynamically_feasible_curr_plan_object()
          .Eval<dairlib::lcmt_timestamped_saved_traj>(*context);
      controller.get_output_port_c3_traj_execute_actor()
          .Eval<dairlib::lcmt_timestamped_saved_traj>(*context);
      controller.get_output_port_repos_traj_execute_actor()
          .Eval<dairlib::lcmt_timestamped_saved_traj>(*context);
    }
    ++steps;
  }
  std::cout << "Wuji " << FLAGS_hand << ": " << steps
            << " planning steps; 5 actors, 43 states, "
            << params.sampling_c3_options.num_contacts.value() << " contacts"
            << std::endl;
  return 0;
}
}  // namespace
int main(int argc, char** argv) { return Main(argc, argv); }
