#include <random>

#include <gflags/gflags.h>

#include "examples/trifinger_LLM/trifinger_utils.h"

DEFINE_string(task, "yaw_180", "Trifinger task: yaw_180, pivot, jack or anything");
DEFINE_string(lcm_url, "udpm://239.255.76.67:7667?ttl=0", "LCM URL");
DEFINE_string(
    controller_parameters,
    "",
    "Controller parameter file");
DEFINE_int32(steps, 0,
             "Stop after this many measured controller updates (0: forever)");
DEFINE_bool(spline, false,
            "Treat LLM trajectory knots as a cubic Hermite spline (positions with MuJoCo MPC finite-difference slopes; pair with query --spline) and resample it for the OSC, instead of first-order holds");
DEFINE_double(goal_height, -1, "Jack goal model-origin world z (m); negative keeps the resting height");
DEFINE_bool(goal_initial_orientation, false, "Keep the jack's initial orientation while retaining the generated XY goal");
DEFINE_string(goal_xy, "",
              "Replace the generated goal's world XY with \"x,y\" (m), "
              "keeping its orientation and height (e.g. to lay out figures)");
DEFINE_int32(goal_seed, -1,
             "Seed for a kRandom final goal (negative: nondeterministic)");
int main(int argc, char** argv) {
  gflags::ParseCommandLineFlags(&argc, &argv, true);
  dairlib::trifinger_llm::Settings settings(FLAGS_controller_parameters, FLAGS_task);
  dairlib::trifinger_llm::RandomizeFinalGoal(
      &settings, FLAGS_goal_seed < 0 ? std::random_device{}() : FLAGS_goal_seed);
  dairlib::trifinger_llm::OverrideFinalGoal(
      &settings, FLAGS_goal_height, FLAGS_goal_initial_orientation);
  dairlib::trifinger_llm::OverrideFinalGoalXY(&settings, FLAGS_goal_xy);
  return dairlib::trifinger_llm::RunController(settings, FLAGS_lcm_url,
                                               FLAGS_steps, true, false,
                                               FLAGS_spline);
}
