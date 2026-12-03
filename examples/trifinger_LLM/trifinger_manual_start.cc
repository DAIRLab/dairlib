// Stands in for query_LLM: Meshcat sliders set the three fingertip sample
// positions, previewed live in trifinger_visualizer, "Move fingertips" sends them to the C3 controller (which
// repositions the fingers there), and "Start C3" starts C3 from them. Run the
// C3 controller with --manual. Goal sliders and the orientation button update
// the controller's initial single-topple goal.
#include <chrono>
#include <iostream>
#include <thread>

#include <gflags/gflags.h>

#include "dairlib/lcmt_c3_state.hpp"
#include "dairlib/lcmt_object_state.hpp"
#include "dairlib/lcmt_radio_out.hpp"
#include "examples/trifinger_LLM/trifinger_utils.h"

#include "drake/geometry/meshcat.h"
#include "drake/lcm/drake_lcm.h"

DEFINE_string(task, "jack", "Trifinger task: yaw_180, pivot, jack or anything");
DEFINE_string(lcm_url, "udpm://239.255.76.67:7667?ttl=0", "LCM URL");

namespace dairlib::trifinger_llm {
namespace {
constexpr char kMove[] = "Move fingertips (M)";
constexpr char kStart[] = "Start C3 (S)";
constexpr char kGoalX[] = "Goal X (m)";
constexpr char kGoalY[] = "Goal Y (m)";
constexpr char kMatchOrientation[] = "Match object orientation";
constexpr char kReset[] = "Reset sliders (R)";
std::string Slider(int finger, int axis) {
  return kTips[finger] + " " + "xyz"[axis];
}
void PublishState(drake::lcm::DrakeLcm* bus, const std::string& channel,
                   const VectorXd& p) {
  lcmt_c3_state message{};
  message.utime = std::chrono::duration_cast<std::chrono::microseconds>(
                      std::chrono::system_clock::now().time_since_epoch())
                      .count();
  message.num_states = p.size();
  message.state.assign(p.data(), p.data() + p.size());
  for (int i = 0; i < p.size(); ++i)
    message.state_names.push_back(i < 9 ? Slider(i / 3, i % 3)
                                       : "x" + std::to_string(i));
  drake::lcm::Publish(bus, channel, message);
}
int Run() {
  const Settings settings("", FLAGS_task);
  drake::lcm::DrakeLcm bus(FLAGS_lcm_url);
  drake::lcm::Subscriber<lcmt_c3_state> final_goal(
      &bus, settings.channels.c3_final_target_state_channel);
  drake::lcm::Subscriber<lcmt_object_state> object(
      &bus, settings.channels.object_state_channels.at(0));
  drake::geometry::Meshcat meshcat;
  // Sliders cover the OSC workspace; the controller clamps references to it.
  const auto set_sliders = [&](const VectorXd& p) {
    for (int j = 0; j < 9; ++j) meshcat.SetSliderValue(Slider(j / 3, j % 3), p[j]);
  };
  for (int j = 0; j < 9; ++j)
    meshcat.AddSlider(Slider(j / 3, j % 3), settings.lower[j],
                      settings.upper[j], .001, settings.initial_tips[j]);
  meshcat.AddButton(kMove, "KeyM");
  meshcat.AddButton(kStart, "KeyS");
  meshcat.AddButton(kReset, "KeyR");
  meshcat.AddSlider(kGoalX, -.10, .10, .001, settings.final[13]);
  meshcat.AddSlider(kGoalY, -.10, .10, .001, settings.final[14]);
  meshcat.AddButton(kMatchOrientation);
  std::cout << "Manual TriFinger controls: " << meshcat.web_url() << "\n"
            << "Start the C3 controller with --manual. 'Move fingertips' "
               "repositions the fingers to the sliders; 'Start C3' runs C3 "
               "once they settle there (Xbox Y also starts C3)."
            << std::endl;
  const auto sliders = [&] {
    VectorXd p(9);
    for (int j = 0; j < 9; ++j) p[j] = meshcat.GetSliderValue(Slider(j / 3, j % 3));
    return p;
  };
  int moves = 0, starts = 0, resets = 0, orientation_clicks = 0;
  VectorXd goal;
  Eigen::Vector2d last_goal_xy = Eigen::Vector2d::Zero();
  const auto goal_sliders = [&]() {
    return Eigen::Vector2d(meshcat.GetSliderValue(kGoalX),
                           meshcat.GetSliderValue(kGoalY));
  };
  auto start_until = std::chrono::steady_clock::time_point::min();
  while (true) {
    bus.HandleSubscriptions(0);
    if (goal.size() == 0 && final_goal.count() &&
        final_goal.message().state.size() == 31) {
      const auto& state = final_goal.message().state;
      goal = Eigen::Map<const Eigen::VectorXf>(state.data(), state.size()).cast<double>();
      meshcat.SetSliderValue(kGoalX, goal[13]);
      meshcat.SetSliderValue(kGoalY, goal[14]);
      last_goal_xy = goal_sliders();
    }
    const int clicks = meshcat.GetButtonClicks(kMatchOrientation);
    const bool match_orientation = clicks != orientation_clicks;
    orientation_clicks = clicks;
    if (match_orientation &&
        (goal.size() == 0 || !object.count() || object.message().position.size() != 7))
      std::cout << "Waiting for the controller goal and object pose." << std::endl;
    if (goal.size() != 0) {
      const Eigen::Vector2d xy = goal_sliders();
      bool changed = xy != last_goal_xy;
      if (changed) goal.segment<2>(13) = xy;
      last_goal_xy = xy;
      if (match_orientation && object.count() &&
          object.message().position.size() == 7) {
        const Eigen::Map<const Eigen::Vector4d> orientation(
            object.message().position.data());
        if (orientation.allFinite() && orientation.norm() > 1e-9) {
          goal.segment<4>(9) = orientation.normalized();
          changed = true;
        }
      }
      if (changed) {
        PublishState(&bus, settings.channels.LLM_subgoal, goal);
        std::cout << "Goal XY: " << goal.segment<2>(13).transpose()
                  << " WXYZ: " << goal.segment<4>(9).transpose() << std::endl;
      }
    }
    if (const int n = meshcat.GetButtonClicks(kReset); n != resets) {
      resets = n;
      set_sliders(settings.initial_tips);
    }
    const bool move = meshcat.GetButtonClicks(kMove) != moves;
    const bool start = meshcat.GetButtonClicks(kStart) != starts;
    moves = meshcat.GetButtonClicks(kMove);
    starts = meshcat.GetButtonClicks(kStart);
    if (move || start) {
      // Starting also sends the sliders: an unchanged sample is ignored, a
      // changed one is approached first.
      const VectorXd p = sliders();
      PublishState(&bus, settings.channels.LLM_sample, p);
      std::cout << "Sample: [" << p.transpose() << "]" << std::endl;
    }
    const auto now = std::chrono::steady_clock::now();
    if (start) {
      start_until = now + std::chrono::milliseconds(500);
      std::cout << "Start C3" << std::endl;
    }
    // Hold the start for longer than a C3 solve so the controller sees it.
    if (now < start_until || start) {
      lcmt_radio_out radio{};
      radio.channel[12] = 1;
      drake::lcm::Publish(&bus, settings.channels.radio_channel, radio);
    } else if (start_until != std::chrono::steady_clock::time_point::min()) {
      // Release once, so the next start is a new rising edge.
      drake::lcm::Publish(&bus, settings.channels.radio_channel,
                          lcmt_radio_out{});
      start_until = std::chrono::steady_clock::time_point::min();
    }
    // Live preview of the sliders in the visualizer.
    PublishState(&bus, kManualPreviewChannel, sliders());
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
  }
}
}  // namespace
}  // namespace dairlib::trifinger_llm

int main(int argc, char** argv) {
  gflags::ParseCommandLineFlags(&argc, &argv, true);
  return dairlib::trifinger_llm::Run();
}
