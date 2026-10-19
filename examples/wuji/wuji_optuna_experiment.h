#pragma once

#include "examples/wuji/wuji_common.h"

namespace dairlib::wuji {
struct OptunaScenario {
  double duration, settling_duration, goal_yaw, fall_penalty,
      fall_drop_below_palm, max_cube_distance;
  Vector3d cube_center_right, cube_center_left;
  VectorXd q_init_right, q_init_left;
  template <class A>
  void Serialize(A* a) {
#define WUJI_OPTUNA_VISIT(x) a->Visit(DRAKE_NVP(x))
    WUJI_OPTUNA_VISIT(duration);
    WUJI_OPTUNA_VISIT(settling_duration);
    WUJI_OPTUNA_VISIT(goal_yaw);
    WUJI_OPTUNA_VISIT(fall_penalty);
    WUJI_OPTUNA_VISIT(fall_drop_below_palm);
    WUJI_OPTUNA_VISIT(max_cube_distance);
    WUJI_OPTUNA_VISIT(cube_center_right);
    WUJI_OPTUNA_VISIT(cube_center_left);
    WUJI_OPTUNA_VISIT(q_init_right);
    WUJI_OPTUNA_VISIT(q_init_left);
#undef WUJI_OPTUNA_VISIT
  }
};

Settings OptunaSettings(const std::string& side, const OptunaScenario& scenario,
                        const std::string& c3_options_file = "");
double QuaternionError(const Eigen::Vector4d& goal,
                       const Eigen::Vector4d& actual);
Eigen::Vector4d YawGoal(const Eigen::Vector4d& initial, double yaw);
bool CubeHasFallen(const Settings& settings, const OptunaScenario& scenario,
                   const Vector3d& position);
}  // namespace dairlib::wuji
