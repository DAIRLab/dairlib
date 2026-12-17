#include "examples/wuji/wuji_task.h"

#include <iostream>
#include <random>

#include "examples/sampling_c3/goal_generator.h"

#include "drake/math/roll_pitch_yaw.h"

namespace dairlib::wuji {
std::string TaskRoot(const std::string& task) {
  return "examples/wuji/" + task + "/";
}
TaskParams LoadTaskParams(const std::string& task) {
  const auto params = Load<TaskParams>(TaskRoot(task) + "parameters/task_params.yaml");
  DRAKE_THROW_UNLESS(params.object == "cube" || params.object == "jack" ||
                     params.object == "rod");
  DRAKE_THROW_UNLESS(params.scene == "palm_up" || params.scene == "palm_down");
  DRAKE_THROW_UNLESS(task == params.object + "/" + params.scene);
  return params;
}
void UseTask(const std::string& task, Settings* settings) {
  DRAKE_THROW_UNLESS(settings->hand == "right");
  const auto params = LoadTaskParams(task);
  const Settings fresh(settings->hand, TaskRoot(task) + "parameters/");
  settings->controller = fresh.controller;
  settings->channels = fresh.channels;
  settings->sim = fresh.sim;
  settings->osc = fresh.osc;
  settings->reduced_c3_options_file = fresh.reduced_c3_options_file;
  settings->reduced_llm_params_file = fresh.reduced_llm_params_file;
  settings->initial_q = fresh.initial_q;
  settings->initial_cube = fresh.initial_cube;
  settings->task = task;
  settings->object = params.object;
  const std::string model = ObjectModelPath(params.object);
  DRAKE_THROW_UNLESS(settings->sim.object_models.size() == 1 &&
                     settings->sim.object_models[0] == model &&
                     settings->controller.object_models.size() == 1 &&
                     settings->controller.object_models[0] == model);
  settings->table = params.scene == "palm_down";
  DRAKE_THROW_UNLESS(params.lcs_object_palm == "spheres" ||
                     (params.object == "cube" && params.lcs_object_palm == "mesh"));
  DRAKE_THROW_UNLESS(settings->table == (params.lcs_palm == "table"));
  settings->lcs_palm = params.lcs_palm;
  settings->lcs_cube_palm = params.lcs_object_palm;
  settings->lcs_cube_edge_spheres = params.lcs_cube_edge_spheres;
  settings->cube_max_dx = params.cube_max_dx;
  settings->cube_max_dy = params.cube_max_dy.value_or(-1);
  settings->cube_min_y =
      params.cube_min_y.value_or(std::numeric_limits<double>::quiet_NaN());
  settings->palm_contact_spread_distance = params.palm_contact_spread_distance;
  settings->palm_skirt_inset = params.palm_skirt_inset.value_or(-1);
  if (params.palm_skirt_angle_deg) settings->palm_skirt_angle_deg = *params.palm_skirt_angle_deg;
  SetHandWorldPose(settings->table
                       ? drake::math::RigidTransformd(
                             drake::math::RollPitchYawd(params.hand_rpy), params.hand_xyz)
                       : drake::math::RigidTransformd());
  settings->controller.goal_params.fixed_target_positions.at(0) =
      settings->initial_cube.tail<3>();
}
namespace {
// The 24 rotations taking each axis to a signed world axis.
std::vector<Eigen::Quaterniond> AxisAlignedOrientations() {
  std::vector<Eigen::Quaterniond> result;
  const std::array<std::array<int, 3>, 6> permutations{
      {{0, 1, 2}, {0, 2, 1}, {1, 0, 2}, {1, 2, 0}, {2, 0, 1}, {2, 1, 0}}};
  for (const auto& p : permutations)
    for (int signs = 0; signs < 8; ++signs) {
      Eigen::Matrix3d R = Eigen::Matrix3d::Zero();
      for (int i = 0; i < 3; ++i) R(p[i], i) = (signs >> i & 1) ? -1 : 1;
      if (R.determinant() > 0) result.emplace_back(R);
    }
  DRAKE_THROW_UNLESS(result.size() == 24);
  return result;
}
Eigen::Vector4d Wxyz(const Eigen::Quaterniond& q) {
  const Eigen::Quaterniond n = q.normalized();
  return {n.w(), n.x(), n.y(), n.z()};
}
}  // namespace
void SetTaskFinalGoal(Settings* settings, int seed) {
  DRAKE_THROW_UNLESS(!settings->task.empty());
  const auto params = LoadTaskParams(settings->task);
  const unsigned used_seed = seed >= 0 ? seed : std::random_device{}();
  std::mt19937 rng(used_seed);
  const auto uniform = [&rng](double low, double high) {
    return std::uniform_real_distribution<double>(low, high)(rng);
  };
  const VectorXd& start = settings->initial_cube;
  const Eigen::Quaterniond initial =
      Eigen::Quaterniond(start[0], start[1], start[2], start[3]).normalized();
  Eigen::Quaterniond goal = initial;
  Vector3d center = start.tail<3>();
  if (params.object == "cube" && params.cube_goal_yaw_deg) {
    goal = Eigen::Quaterniond(Eigen::AngleAxisd(*params.cube_goal_yaw_deg * M_PI / 180,
                                                Vector3d::UnitZ())) *
           initial;
  } else if (params.object == "cube") {
    std::vector<Eigen::Quaterniond> candidates;
    for (const auto& q : AxisAlignedOrientations())
      if (QuaternionError(Wxyz(q), Wxyz(initial)) > .1) candidates.push_back(q);
    DRAKE_THROW_UNLESS(candidates.size() >= 23);
    goal = candidates.at(
        std::uniform_int_distribution<int>(0, candidates.size() - 1)(rng));
  } else if (params.object == "jack") {
    // As trifinger_LLM's RandomizeFinalGoal: world yaw leaves row 2 of the
    // body rotation unchanged; exclude the start's support (0.1 rad).
    const auto initial_up = initial.toRotationMatrix().row(2).eval();
    std::vector<Eigen::Quaterniond> candidates;
    for (const auto& q : kNominalOrientationsJack)
      if ((q.toRotationMatrix().row(2) - initial_up).norm() >= 2 * std::sin(.1 / 2))
        candidates.push_back(q);
    DRAKE_THROW_UNLESS(!candidates.empty());
    const Eigen::Quaterniond nominal = candidates.at(
        std::uniform_int_distribution<int>(0, candidates.size() - 1)(rng));
    goal = Eigen::Quaterniond(Eigen::AngleAxisd(uniform(0, 2 * M_PI), Vector3d::UnitZ())) *
           nominal;
    if (params.goal_xy) center.head<2>() = *params.goal_xy;
  } else {
    const Eigen::Vector2d offset(params.rod_goal_dx, params.rod_goal_dy.value_or(0));
    DRAKE_THROW_UNLESS(params.object == "rod" && offset.squaredNorm() > 0);
    center.head<2>() += offset;
  }
  settings->controller.goal_params.fixed_target_orientations.at(0) = Wxyz(goal);
  settings->controller.goal_params.fixed_target_positions.at(0) = center;
  std::cout << "Task " << settings->task << " final goal (seed " << used_seed
            << "): WXYZ [" << Wxyz(goal).transpose() << "], XYZ ["
            << center.transpose() << "]" << std::endl;
}
}  // namespace dairlib::wuji
