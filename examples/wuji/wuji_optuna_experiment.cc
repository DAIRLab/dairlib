#include "examples/wuji/wuji_optuna_experiment.h"

#include <algorithm>
#include <cmath>

namespace dairlib::wuji {
Settings OptunaSettings(const std::string& side, const OptunaScenario& scenario,
                        const std::string& c3_options_file) {
  Settings settings(side);
  DRAKE_THROW_UNLESS(scenario.duration == 20 && scenario.settling_duration > 0);
  DRAKE_THROW_UNLESS(scenario.fall_penalty > M_PI &&
                     scenario.fall_drop_below_palm > 0 &&
                     scenario.max_cube_distance > kCubeSize);
  if (!c3_options_file.empty())
    settings.controller.sampling_c3_options =
        Load<SamplingC3Options>(c3_options_file);
  settings.initial_q =
      side == "right" ? scenario.q_init_right : scenario.q_init_left;
  settings.initial_cube.resize(7);
  settings.initial_cube << 1, 0, 0, 0,
      (side == "right" ? scenario.cube_center_right
                       : scenario.cube_center_left);
  DRAKE_THROW_UNLESS(settings.initial_q.size() == 20 &&
                     settings.initial_q.allFinite() &&
                     settings.initial_cube.allFinite());
  HandModel model(settings);
  DRAKE_THROW_UNLESS(model.Safe(settings.initial_q));
  const MatrixXd tips = model.Positions(settings.initial_q);
  for (int i = 0; i < 5; ++i)
    settings.geometry.initial_positions[i] = tips.row(i).transpose();
  return settings;
}

double QuaternionError(const Eigen::Vector4d& goal,
                       const Eigen::Vector4d& actual) {
  DRAKE_THROW_UNLESS(goal.allFinite() && actual.allFinite() &&
                     goal.norm() > 1e-12 && actual.norm() > 1e-12);
  return 2 *
         std::acos(std::clamp(
             std::abs(goal.normalized().dot(actual.normalized())), 0.0, 1.0));
}
Eigen::Vector4d YawGoal(const Eigen::Vector4d& initial, double yaw) {
  DRAKE_THROW_UNLESS(initial.allFinite() && initial.norm() > 1e-12);
  const Eigen::Quaterniond q(initial[0], initial[1], initial[2], initial[3]);
  const Eigen::Quaterniond goal =
      Eigen::Quaterniond(Eigen::AngleAxisd(yaw, Vector3d::UnitZ())) *
      q.normalized();
  return {goal.w(), goal.x(), goal.y(), goal.z()};
}
bool CubeHasFallen(const Settings& settings, const OptunaScenario& scenario,
                   const Vector3d& position) {
  return !position.allFinite() ||
         position.z() <
             settings.geometry.palm_top - scenario.fall_drop_below_palm ||
         (position - settings.initial_cube.tail<3>()).norm() >
             scenario.max_cube_distance;
}
}  // namespace dairlib::wuji
