#include <gflags/gflags.h>

#include "dairlib/lcmt_c3_state.hpp"
#include "dairlib/lcmt_object_state.hpp"
#include "dairlib/lcmt_robot_input.hpp"
#include "dairlib/lcmt_robot_output.hpp"
#include "dairlib/lcmt_sampling_c3_debug.hpp"
#include "examples/wuji/wuji_control.h"

#include "drake/lcm/drake_lcm.h"
DEFINE_string(hand, "right", "left or right hand");
DEFINE_string(lcm_url, "udpm://239.255.76.67:7667?ttl=0", "LCM URL");
DEFINE_bool(force_tracking, false,
            "Enable fingertip force tracking (also enabled by YAML)");
int main(int argc, char** argv) {
  gflags::ParseCommandLineFlags(&argc, &argv, true);
  using namespace dairlib;
  using namespace dairlib::wuji;
  const Settings s(FLAGS_hand);
  const bool force_tracking =
      gflags::GetCommandLineFlagInfoOrDie("force_tracking").is_default
          ? s.osc.force_tracking
          : FLAGS_force_tracking;
  WujiControl control(s, force_tracking);
  drake::lcm::DrakeLcm bus(FLAGS_lcm_url);
  VectorXd q = s.initial_q, v = VectorXd::Zero(20), cube = VectorXd::Zero(13);
  cube.head(7) = s.initial_cube;
  int64_t stamp = -1, last_stamp = -1;
  std::vector<std::string> effort_names;
  drake::lcm::Subscribe<lcmt_robot_output>(
      &bus, s.channels.wuji_state_channel, [&](const auto& m) {
        if (m.num_positions == 20 && m.num_velocities == 20 &&
            m.utime > stamp) {
          q = Eigen::Map<const VectorXd>(m.position.data(), 20);
          v = Eigen::Map<const VectorXd>(m.velocity.data(), 20);
          stamp = m.utime;
          effort_names = m.position_names;
        }
      });
  drake::lcm::Subscribe<lcmt_object_state>(
      &bus, s.channels.object_state_channels.at(0), [&](const auto& m) {
        if (m.num_positions == 7 && m.num_velocities == 6) {
          cube.head(7) = Eigen::Map<const VectorXd>(m.position.data(), 7);
          cube.tail(6) = Eigen::Map<const VectorXd>(m.velocity.data(), 6);
        }
      });
  drake::lcm::Subscribe<lcmt_sampling_c3_debug>(
      &bus, s.channels.sampling_c3_debug_channel,
      [&](const auto& m) { control.SetMode(m.is_c3_mode); });
  drake::lcm::Subscribe<lcmt_c3_state>(
      &bus, s.channels.fingertip_contact_forces_channel, [&](const auto& m) {
        if (m.num_states == 15 && m.state.size() == 15)
          control.SetMeasuredForces(
              Eigen::Map<const Eigen::VectorXf>(m.state.data(), 15)
                  .cast<double>(),
              m.utime * 1e-6);
      });
  drake::lcm::Subscribe<lcmt_c3_state>(
      &bus, s.channels.LLM_sample, [&](const auto& m) {
        if (m.num_states == 15)
          control.SetSample(
              Eigen::Map<const Eigen::VectorXf>(m.state.data(), 15)
                  .cast<double>());
      });
  drake::lcm::Subscribe<lcmt_timestamped_saved_traj>(
      &bus, s.channels.tracking_trajectory_actor_channel,
      [&](const auto& m) { control.SetTrajectory(m); });
  std::cout << "Wuji " << s.hand
            << " C++ OSC; five fingertip tasks; native OSC tracking debug on "
            << s.channels.osc_debug_channel << std::endl;
  while (true) {
    bus.HandleSubscriptions(5);
    if (stamp < 0 ||
        stamp - last_stamp <
            static_cast<int64_t>(1e6 / s.osc.controller_frequency) - 1)
      continue;
    last_stamp = stamp;
    const auto tau = control.Compute(q, v, cube, stamp * 1e-6);
    lcmt_robot_input input{};
    input.utime = stamp;
    input.num_efforts = 20;
    input.effort_names = effort_names;
    input.efforts.assign(tau.data(), tau.data() + 20);
    drake::lcm::Publish(&bus, s.channels.wuji_input_channel, input);
    lcmt_c3_state ready{};
    ready.utime = stamp;
    ready.num_states = 1;
    ready.state = {control.ready() ? 1.f : 0.f};
    ready.state_names = {"reposition_ready"};
    drake::lcm::Publish(&bus, s.channels.reposition_ready_channel, ready);
    if (s.osc.publish_debug_info)
      drake::lcm::Publish(&bus, s.channels.osc_debug_channel, control.debug());
  }
}
