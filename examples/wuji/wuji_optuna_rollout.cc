#include <algorithm>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>

#include <filesystem>
#include <gflags/gflags.h>

#include "dairlib/lcmt_c3_state.hpp"
#include "dairlib/lcmt_object_state.hpp"
#include "dairlib/lcmt_robot_output.hpp"
#include "examples/wuji/wuji_control.h"
#include "examples/wuji/wuji_optuna_experiment.h"
#include "examples/wuji/wuji_planner.h"
#include "examples/wuji/wuji_sim_systems.h"

#include "drake/lcm/drake_lcm.h"
#include "drake/multibody/parsing/parser.h"
#include "drake/systems/analysis/simulator.h"
#include "drake/systems/framework/diagram_builder.h"

DEFINE_string(hand, "right", "left or right hand");
DEFINE_string(lcm_url, "udpm://239.255.76.67:7667?ttl=0", "LCM URL");
DEFINE_string(c3_options_file, "",
              "Trial-specific C3 options; empty uses baseline");
DEFINE_string(result_file, "", "Required output JSON path");
DEFINE_double(duration_for_testing, 0,
              "Short smoke test only; zero uses the fixed 20 seconds");

namespace dairlib::wuji {
namespace {
void PublishState(drake::lcm::DrakeLcm* bus, const std::string& channel,
                  const VectorXd& value, int64_t utime) {
  lcmt_c3_state message{};
  message.utime = utime;
  message.num_states = value.size();
  message.state.assign(value.data(), value.data() + value.size());
  message.state_names.resize(value.size(), "state");
  drake::lcm::Publish(bus, channel, message);
}

int Run() {
  DRAKE_THROW_UNLESS(!FLAGS_result_file.empty());
  const auto scenario =
      Load<OptunaScenario>("examples/wuji/optuna_scenario.yaml");
  const Settings s =
      OptunaSettings(FLAGS_hand, scenario, FLAGS_c3_options_file);
  const double duration = FLAGS_duration_for_testing == 0
                              ? scenario.duration
                              : FLAGS_duration_for_testing;
  DRAKE_THROW_UNLESS(std::isfinite(duration) && duration > 0);
  const double dt = 1 / s.osc.controller_frequency;
  const double plan_period = s.controller.sampling_c3_options.planning_dt_pose;
  DRAKE_THROW_UNLESS(plan_period >= dt);

  // Identical physics and torque actuation to wuji_sim. Planning pauses
  // simulated time, so varying solver runtimes cannot change a trial's physical
  // duration.
  drake::systems::DiagramBuilder<double> builder;
  auto [plant, sg] =
      drake::multibody::AddMultibodyPlantSceneGraph(&builder, s.sim.dt);
  const auto hand = AddHand(&plant, &sg, s.hand);
  const auto cube = drake::multibody::Parser(&plant)
                        .AddModels(s.sim.object_models.at(0))
                        .at(0);
  plant.Finalize();
  auto* actuation = builder.AddSystem<Actuation>(s);
  builder.Connect(plant.get_state_output_port(hand),
                  actuation->get_input_port());
  builder.Connect(actuation->get_output_port(),
                  plant.get_actuation_input_port(hand));
  auto diagram = builder.Build();
  drake::systems::Simulator<double> sim(*diagram);
  auto& pc = plant.GetMyMutableContextFromRoot(&sim.get_mutable_context());
  plant.SetPositions(&pc, hand, s.initial_q);
  plant.SetPositions(&pc, cube, s.initial_cube);
  sim.Initialize();
  WujiControl osc(s, s.osc.force_tracking);
  osc.SetMode(true);
  WujiPlanner planner(s);
  drake::lcm::DrakeLcm bus(FLAGS_lcm_url);
  std::vector<std::string> q_names(20), v_names(20);
  for (auto ji : plant.GetJointIndices(hand)) {
    const auto& joint = plant.get_joint(ji);
    if (joint.num_positions()) {
      q_names[joint.position_start()] = joint.name();
      v_names[joint.velocity_start()] = joint.name() + "dot";
    }
  }

  VectorXd q(20), v(20), object(13), measured(43), goal(43);
  VectorXd force = VectorXd::Zero(15);
  auto read = [&] {
    q = plant.GetPositions(pc, hand);
    v = plant.GetVelocities(pc, hand);
    object << plant.GetPositions(pc, cube), plant.GetVelocities(pc, cube);
    DRAKE_THROW_UNLESS(q.allFinite() && v.allFinite() && object.allFinite());
    measured = osc.model.ReducedState(q, v, object);
  };
  auto publish = [&](double t, bool tracking) {
    const int64_t stamp = std::llround(t * 1e6);
    lcmt_robot_output robot{};
    robot.utime = stamp;
    robot.num_positions = robot.num_velocities = 20;
    robot.position_names = q_names;
    robot.velocity_names = v_names;
    robot.position.assign(q.data(), q.data() + q.size());
    robot.velocity.assign(v.data(), v.data() + v.size());
    drake::lcm::Publish(&bus, s.channels.wuji_state_channel, robot);
    lcmt_object_state cube_state{};
    cube_state.utime = stamp;
    cube_state.object_name = "cube";
    cube_state.num_positions = 7;
    cube_state.num_velocities = 6;
    cube_state.position_names = {"qw", "qx", "qy", "qz", "x", "y", "z"};
    cube_state.velocity_names = {"wx", "wy", "wz", "vx", "vy", "vz"};
    cube_state.position.assign(object.data(), object.data() + 7);
    cube_state.velocity.assign(object.data() + 7, object.data() + 13);
    drake::lcm::Publish(&bus, s.channels.object_state_channels.at(0),
                        cube_state);
    PublishState(&bus, s.channels.lcs_state_channel, measured, stamp);
    PublishState(&bus, s.channels.fingertip_contact_forces_channel, force,
                 stamp);
    if (tracking) {
      drake::lcm::Publish(&bus, s.channels.osc_debug_channel, osc.debug());
      PublishState(&bus, s.channels.c3_actual_state_channel, measured, stamp);
      PublishState(&bus, s.channels.c3_target_state_channel, goal, stamp);
      PublishState(&bus, s.channels.c3_final_target_state_channel, goal, stamp);
    }
  };

  double t = 0, min_margin = std::numeric_limits<double>::infinity();
  double max_speed = 0;
  bool fell = false;
  // OSC runs during settling as well, without sampling or flattening.
  auto advance = [&](double until) {
    read();
    osc.SetMeasuredForces(force, t);
    const VectorXd tau = osc.Compute(q, v, object, t);
    DRAKE_THROW_UNLESS(tau.allFinite() && osc.mode_c3());
    lcmt_robot_input command{};
    command.utime = std::llround(t * 1e6);
    command.num_efforts = 20;
    command.effort_names = q_names;
    command.efforts.assign(tau.data(), tau.data() + tau.size());
    actuation->Receive(command);
    const double previous = t;
    force.setZero();
    for (double sub = t; sub < until - 1e-12;) {
      const double next = std::min(sub + s.sim.dt, until);
      sim.AdvanceTo(next);
      force += (next - sub) * FingertipContactForces(plant, pc, hand, s.hand);
      read();
      min_margin =
          std::min(min_margin, std::min((q - osc.model.lower).minCoeff(),
                                        (osc.model.upper - q).minCoeff()));
      max_speed = std::max(max_speed, v.cwiseAbs().maxCoeff());
      fell |= CubeHasFallen(s, scenario, object.segment<3>(4));
      sub = next;
      if (fell) {
        t = next;
        break;
      }
    }
    if (!fell) t = until;
    force /= (t - previous);
  };
  while (t < scenario.settling_duration - 1e-12 && !fell) {
    advance(std::min(t + dt, scenario.settling_duration));
    publish(t, false);
  }
  DRAKE_THROW_UNLESS(
      !fell);  // Settling failure invalidates the fixed experiment.
  const double start = t, end = start + duration;
  const Eigen::Vector4d initial_quaternion = object.head<4>();
  goal = measured;
  goal.segment<4>(15) = YawGoal(initial_quaternion, scenario.goal_yaw);
  goal.segment<3>(19) = s.initial_cube.tail<3>();
  goal.tail(21).setZero();
  double next_plan = start;
  int plans = 0;
  while (t < end - 1e-12 && !fell) {
    read();
    if (t >= next_plan - 1e-10) {
      // Radio override forces continuous C3; no samples or reposition targets.
      planner.Update(measured, VectorXd::Zero(15), goal, goal, false, t, true);
      auto& controller = planner.controller();
      const auto& context = planner.context();
      const auto& solution =
          controller.get_output_port_c3_solution_curr_plan()
              .Eval<c3::systems::C3Output::C3Solution>(context);
      DRAKE_THROW_UNLESS(solution.x_sol_.rows() == 43 &&
                         solution.u_sol_.rows() == 15);
      DRAKE_THROW_UNLESS(solution.x_sol_.allFinite() &&
                         solution.u_sol_.allFinite());
      const auto& debug =
          controller.get_output_port_debug().Eval<lcmt_sampling_c3_debug>(
              context);
      DRAKE_THROW_UNLESS(debug.is_c3_mode);
      const auto& trajectory = controller.get_output_port_traj_execute_actor()
                                   .Eval<lcmt_timestamped_saved_traj>(context);
      DRAKE_THROW_UNLESS(osc.SetTrajectory(trajectory));
      drake::lcm::Publish(&bus, s.channels.tracking_trajectory_actor_channel,
                          trajectory);
      drake::lcm::Publish(&bus, s.channels.sampling_c3_debug_channel, debug);
      drake::lcm::Publish(
          &bus, s.channels.c3_actor_curr_plan_channel,
          controller.get_output_port_c3_solution_curr_plan_actor()
              .Eval<lcmt_timestamped_saved_traj>(context));
      drake::lcm::Publish(
          &bus, s.channels.c3_object_curr_plan_channel,
          controller.get_output_port_c3_solution_curr_plan_object()
              .Eval<lcmt_timestamped_saved_traj>(context));
      drake::lcm::Publish(&bus, s.channels.is_c3_mode_channel,
                          controller.get_output_port_is_c3_mode()
                              .Eval<lcmt_timestamped_saved_traj>(context));
      ++plans;
      next_plan += plan_period;
    }
    advance(std::min({t + dt, next_plan, end}));
    publish(t, true);
  }
  read();
  DRAKE_THROW_UNLESS(plans > 0);
  const double error = QuaternionError(goal.segment<4>(15), object.head<4>());
  // Write the final snapshot, not the last pre-integration LCM state. Rename
  // atomically so Python never mistakes a partial write for a completed trial.
  const std::filesystem::path path(FLAGS_result_file),
      temporary(path.string() + ".tmp");
  std::ofstream result(temporary);
  DRAKE_THROW_UNLESS(result.is_open());
  result << std::setprecision(17);
  const auto quaternion = [&](const auto& value) {
    result << '[' << value[0] << ',' << value[1] << ',' << value[2] << ','
           << value[3] << ']';
  };
  result << "{\n  \"goal_quaternion\": ";
  quaternion(goal.segment<4>(15));
  result << ",\n  \"initial_quaternion\": ";
  quaternion(initial_quaternion);
  result << ",\n  \"final_quaternion\": ";
  quaternion(object.head<4>());
  result << ",\n  \"duration\": " << t - start
         << ",\n  \"fell\": " << (fell ? "true" : "false")
         << ",\n  \"fall_penalty\": " << scenario.fall_penalty
         << ",\n  \"angle_error_radians\": " << error
         << ",\n  \"score\": " << error + (fell ? scenario.fall_penalty : 0)
         << ",\n  \"mpc_plans\": " << plans
         << ",\n  \"osc_failures\": " << osc.failures()
         << ",\n  \"rejected_plans\": " << osc.rejected_plans()
         << ",\n  \"minimum_joint_limit_margin\": " << min_margin
         << ",\n  \"max_joint_speed\": " << max_speed << "\n}\n";
  result.close();
  DRAKE_THROW_UNLESS(result.good());
  std::filesystem::rename(temporary, path);
  std::cout << "Wuji " << s.hand << ": " << t - start << " s MPC, " << plans
            << " plans, angular error " << error << ", fell=" << fell
            << ", OSC failures=" << osc.failures() << std::endl;
  return 0;
}
}  // namespace
}  // namespace dairlib::wuji

int main(int argc, char** argv) {
  gflags::ParseCommandLineFlags(&argc, &argv, true);
  try {
    return dairlib::wuji::Run();
  } catch (const std::exception& error) {
    std::cerr << "Wuji rollout failed: " << error.what() << std::endl;
    return 1;
  }
}
