#include "examples/trifinger_LLM/trifinger_utils.h"

#include <algorithm>
#include <iostream>
#include <limits>
#include <random>
#include <set>
#include <stdexcept>

#include "examples/sampling_c3/goal_generator.h"

#include "drake/multibody/parsing/parser.h"
#include "drake/systems/framework/diagram_builder.h"

namespace dairlib::trifinger_llm {
using drake::math::RigidTransformd;
using drake::multibody::Parser;
drake::multibody::ModelInstanceIndex AddRobot(
    Plant* plant, drake::geometry::SceneGraph<double>* scene_graph,
    const std::string& fingertips_file) {
  Parser parser(plant, scene_graph);
  parser.package_map().Add("robot_properties_fingers",
                           "examples/trifinger/robot_properties_fingers");
  const auto robot =
      parser.AddModels(std::string(kRoot) + "urdf/trifinger.urdf")[0];
  parser.AddModels(fingertips_file.empty()
                       ? std::string(kRoot) + "urdf/fingertips.sdf"
                       : fingertips_file);
  plant->WeldFrames(plant->world_frame(), plant->GetFrameByName("base_link"));
  const std::array<std::string, 3> links{
      "finger_tip_link_0", "finger_tip_link_120", "finger_tip_link_240"};
  for (int i = 0; i < 3; ++i)
    plant->WeldFrames(plant->GetFrameByName(links[i]),
                      plant->GetFrameByName(kTips[i]));
  return robot;
}
drake::multibody::ModelInstanceIndex AddCubeAndGround(
    Plant* plant, bool reduced, const std::string& cube_file) {
  Parser parser(plant);
  const auto cube = parser.AddModels(
      cube_file.empty()
          ? std::string(kRoot) +
                (reduced ? "urdf/cube_for_lcs.sdf" : "urdf/cube.sdf")
          : cube_file)[0];
  parser.AddModels(std::string(kRoot) + "urdf/ground.urdf");
  plant->WeldFrames(plant->world_frame(), plant->GetFrameByName("ground"));
  return cube;
}
RobotModel::RobotModel() {
  AddRobot(&plant);
  plant.Finalize();
  context = plant.CreateDefaultContext();
}
VectorXd RobotModel::Positions(const VectorXd& q) {
  plant.SetPositions(context.get(), q);
  VectorXd p(9);
  for (int i = 0; i < 3; ++i)
    p.segment<3>(3 * i) =
        plant.EvalBodyPoseInWorld(*context, plant.GetBodyByName(kTips[i]))
            .translation();
  return p;
}
VectorXd RobotModel::State(const VectorXd& q, const VectorXd& v,
                           const VectorXd& cube) {
  DRAKE_THROW_UNLESS(q.size() == 9 && v.size() == 9 && cube.size() == 13);
  VectorXd state(31);
  state.head(9) = Positions(q);
  plant.SetVelocities(context.get(), v);
  state.segment<7>(9) = cube.head<7>();
  for (int i = 0; i < 3; ++i)
    state.segment<3>(16 + 3 * i) =
        plant
            .EvalBodySpatialVelocityInWorld(*context,
                                            plant.GetBodyByName(kTips[i]))
            .translational();
  state.tail<6>() = cube.tail<6>();
  return state;
}
ReducedModel::ReducedModel(const std::string& cube_file, int ground_contacts) {
  drake::systems::DiagramBuilder<double> builder;
  auto [p, scene] =
      drake::multibody::AddMultibodyPlantSceneGraph(&builder, 0.0);
  plant = &p;
  Parser(plant).AddModels(std::string(kRoot) + "urdf/fingertips_lcs.sdf");
  for (int i = 1; i <= 3; ++i)
    plant->WeldFrames(plant->world_frame(),
                      plant->GetFrameByName("base_link_" + std::to_string(i)));
  const auto object = AddCubeAndGround(plant, true, cube_file);
  plant->Finalize();
  DRAKE_THROW_UNLESS(plant->num_positions() == 16 &&
                     plant->num_velocities() == 15 &&
                     plant->num_actuators() == 9);
  const auto ground =
      plant->GetCollisionGeometriesForBody(plant->GetBodyByName("ground"))[0];
  const auto tip_geometry = [&](const std::string& tip) {
    return plant->GetCollisionGeometriesForBody(plant->GetBodyByName(tip))[0];
  };
  if (plant->HasBodyNamed("capsule_1")) {
    // Jack groups follow sampling_c3's jacktoy controller: each fingertip may
    // touch any capsule, and the six capsule-end spheres may touch the ground.
    // C3 resolves each group to its closest pairs.
    std::vector<drake::geometry::GeometryId> capsules, ends;
    for (const auto* name : {"capsule_1", "capsule_2", "capsule_3"})
      for (const auto& id :
           plant->GetCollisionGeometriesForBody(plant->GetBodyByName(name)))
        (dynamic_cast<const drake::geometry::Sphere*>(
             &scene.model_inspector().GetShape(id))
             ? ends
             : capsules)
            .push_back(id);
    DRAKE_THROW_UNLESS(capsules.size() == 3 && ends.size() == 6 &&
                       ground_contacts > 0 && ground_contacts <= 6);
    for (const auto& tip : kTips) {
      pairs.emplace_back();
      for (const auto& capsule : capsules)
        pairs.back().emplace_back(capsule, tip_geometry(tip));
    }
    pairs.emplace_back();
    for (const auto& end : ends) pairs.back().emplace_back(end, ground);
  } else if (!plant->HasBodyNamed("cube")) {
    // Any generated object (anything/object_rewrite.py): each fingertip may
    // touch any convex piece, and the ground-contact spheres may touch the
    // ground. C3 resolves each group to its closest pairs.
    const auto& body = plant->get_body(plant->GetBodyIndices(object).at(0));
    std::vector<drake::geometry::GeometryId> pieces, spheres;
    for (const auto& id : plant->GetCollisionGeometriesForBody(body))
      (dynamic_cast<const drake::geometry::Sphere*>(
           &scene.model_inspector().GetShape(id))
           ? spheres
           : pieces)
          .push_back(id);
    DRAKE_THROW_UNLESS(!pieces.empty() && ground_contacts > 0 &&
                       ground_contacts <= static_cast<int>(spheres.size()));
    for (const auto& tip : kTips) {
      pairs.emplace_back();
      for (const auto& piece : pieces)
        pairs.back().emplace_back(piece, tip_geometry(tip));
    }
    pairs.emplace_back();
    for (const auto& sphere : spheres) pairs.back().emplace_back(sphere, ground);
  } else {
    const auto& cube =
        plant->GetCollisionGeometriesForBody(plant->GetBodyByName("cube"));
    // Pivot needs the top corners too, as the cube rolls onto another face.
    for (const auto& tip : kTips)
      pairs.push_back({drake::SortedPair(cube[0], tip_geometry(tip))});
    pairs.emplace_back();
    DRAKE_THROW_UNLESS(ground_contacts == 4 || ground_contacts == 8);
    for (int i = 1; i <= ground_contacts; ++i)
      pairs.back().emplace_back(cube.at(i), ground);
  }
  autodiff = drake::systems::System<double>::ToAutoDiffXd(*plant);
  ad_context = autodiff->CreateDefaultContext();
  diagram = builder.Build();
  root_context = diagram->CreateDefaultContext();
  context = &plant->GetMyMutableContextFromRoot(root_context.get());
}
std::string TaskRoot(const std::string& task) {
  if (task != "yaw_180" && task != "pivot" && task != "jack" &&
      task != "anything")
    throw std::invalid_argument("Unknown Trifinger task: " + task);
  return std::string(kRoot) + task + "/";
}
Settings::Settings(const std::string& path, const std::string& task_name)
    : task_name(task_name),
      task(Load<TaskParams>(TaskRoot(task_name) + "parameters/task_params.yaml")),
      controller(Load<SamplingC3ControllerParams>(
          path.empty() ? TaskRoot(task_name) +
                             "parameters/sampling_c3_controller_params.yaml"
                       : path)),
      sim(Load<SimParams>(controller.sim_params_file)),
      osc(Load<OscParams>(controller.osc_params_file)),
      execution(Load<ExecutionParams>(TaskRoot(task_name) +
                                      "parameters/execution_params.yaml")),
      reposition(Load<RepositionParams>(
          TaskRoot(task_name) + "parameters/radial_reposition_params.yaml")),
      channels(Load<Channels>(controller.lcm_channels_simulation_file)) {
  RobotModel model;
  initial_tips = model.Positions(sim.q_init_franka);
  DRAKE_THROW_UNLESS((initial_tips - osc.neutral_position).norm() < 1e-6);
  DRAKE_THROW_UNLESS(task.lower_offsets.size() == 9 &&
                     task.upper_offsets.size() == 9);
  lower = initial_tips + task.lower_offsets;
  upper = initial_tips + task.upper_offsets;
  DRAKE_THROW_UNLESS((lower.array() < upper.array()).all());
  DRAKE_THROW_UNLESS(task.c3_workspace_expansion.size() == 3 &&
                     (task.c3_workspace_expansion.array() >= 0).all());
  const VectorXd expansion = task.c3_workspace_expansion.replicate(3, 1);
  c3_lower = lower - expansion;
  c3_upper = upper + expansion;
  controller.sampling_c3_options.end_effector_workspace_limits.clear();
  for (int i = 0; i < 3; ++i) {
    std::vector<VectorXd> limits;
    for (int axis = 0; axis < 3; ++axis) {
      const int j = 3 * i + axis;
      VectorXd limit = VectorXd::Zero(5);
      limit[axis] = 1;
      limit[3] = c3_lower[j];
      limit[4] = c3_upper[j];
      limits.push_back(limit);
    }
    controller.sampling_c3_options.end_effector_workspace_limits.push_back(
        limits);
  }
  final = VectorXd::Zero(31);
  final.head(9) = initial_tips;
  final.segment<4>(9) = controller.goal_params.fixed_target_orientations.at(0);
  final.segment<3>(13) = controller.goal_params.fixed_target_positions.at(0);
  DRAKE_THROW_UNLESS(
      sim.dt > 0 && sim.franka_publish_rate > 0 &&
      sim.object_publish_rate > 0 && sim.actuator_delay >= 0 &&
      sim.q_init_franka.size() == 9 && sim.q_init_objects.size() == 1 &&
      sim.q_init_objects[0].size() == 7 && osc.controller_frequency > 0 &&
      osc.W_acceleration.rows() == 9 &&
      osc.W_input_regularization.rows() == 9 &&
      osc.neutral_position.size() == 9 && !osc.track_end_effector_orientation &&
      !osc.cancel_gravity_compensation && osc.end_effector_acceleration > 0 &&
      execution.max_plan_age > 0 && execution.workspace_horizon > 0 &&
      execution.force_contact_distance >= 0 &&
      controller.sampling_c3_options.q_vector.size() == 31 &&
      controller.sampling_c3_options.r_vector.size() == 9 &&
      controller.sampling_c3_options.resolve_contacts_to ==
          std::vector<int>({task.tip_contacts, task.tip_contacts,
                            task.tip_contacts, task.ground_contacts}));
}
void RandomizeFinalGoal(Settings* settings, unsigned seed) {
  const auto& goal = settings->controller.goal_params;
  if (goal.goal_mode != GoalMode::kRandom) return;
  std::mt19937 rng(seed);
  const auto uniform = [&rng](double low, double high) {
    return std::uniform_real_distribution<double>(low, high)(rng);
  };
  std::vector<Eigen::Quaterniond> nominals = kNominalOrientationsJack;
  std::vector<double> heights(nominals.size(), goal.resting_object_heights.at(0));
  if (settings->task_name == "anything") {
    const auto poses = Load<StablePoses>(TaskRoot(settings->task_name) +
                                         "parameters/stable_poses.yaml");
    DRAKE_THROW_UNLESS(!poses.orientations.empty() &&
                       poses.heights.size() == poses.orientations.size());
    nominals.clear();
    for (const auto& q : poses.orientations)
      nominals.push_back(Eigen::Quaterniond(q[0], q[1], q[2], q[3]).normalized());
    heights = poses.heights;
  }
  settings->final_orientation_index =
      std::uniform_int_distribution<int>(0, nominals.size() - 1)(rng);
  Eigen::Quaterniond nominal = nominals.at(settings->final_orientation_index);
  const VectorXd& start = settings->sim.q_init_objects.at(0);
  const Eigen::Quaterniond initial =
      Eigen::Quaterniond(start[0], start[1], start[2], start[3]).normalized();
  // As the goal generator does for a repeated nominal orientation, a goal on
  // the initial support arms is yawed at least 90 degrees from the start.
  double min_yaw = 0, max_yaw = 2 * M_PI;
  if ((nominal.toRotationMatrix().row(2) - initial.toRotationMatrix().row(2))
          .norm() < 1e-3) {
    nominal = initial;
    min_yaw = M_PI / 2;
    max_yaw = 3 * M_PI / 2;
  }
  const Eigen::Quaterniond orientation =
      Eigen::Quaterniond(
          Eigen::AngleAxisd(uniform(min_yaw, max_yaw), Vector3d::UnitZ())) *
      nominal;
  settings->final.segment<4>(9) << orientation.w(), orientation.x(),
      orientation.y(), orientation.z();
  settings->final.segment<3>(13)
      << uniform(goal.random_goal_x_limits[0], goal.random_goal_x_limits[1]),
      uniform(goal.random_goal_y_limits[0], goal.random_goal_y_limits[1]),
      heights.at(settings->final_orientation_index);
  std::cout << "Random final goal (seed " << seed << "): WXYZ ["
            << settings->final.segment<4>(9).transpose() << "], XYZ ["
            << settings->final.segment<3>(13).transpose() << "]" << std::endl;
}
double JackClearance(const Eigen::Matrix<double, 7, 1>& pose,
                     const Vector3d& tip) {
  // urdf/jack.sdf: three capsules along the body axes, cylinder half-length
  // 0.0417 and radius 0.0167; fingertips_lcs.sdf: tip spheres of radius 0.01.
  constexpr double kHalfLength = .0625 * 2 / 3, kRadius = .025 * 2 / 3,
                   kTipRadius = .01;
  const Vector3d p =
      Eigen::Quaterniond(pose[0], pose[1], pose[2], pose[3]).normalized()
          .conjugate() * (tip - pose.tail<3>());
  double distance = std::numeric_limits<double>::infinity();
  for (int axis = 0; axis < 3; ++axis) {
    Vector3d offset = p;
    offset[axis] -= std::clamp(p[axis], -kHalfLength, kHalfLength);
    distance = std::min(distance, offset.norm());
  }
  return distance - kRadius - kTipRadius;
}
Eigen::Matrix<double, 7, 1> ToppleJack(const Eigen::Matrix<double, 7, 1>& start,
                                       int arm) {
  DRAKE_THROW_UNLESS(arm >= 0 && arm < 3);
  // urdf/jack.sdf: capsule_1, 2, 3 lie along the body's z, x, y axes; each arm
  // ends in a hemisphere centered kHalfLength from the jack's center.
  constexpr double kHalfLength = .0625 * 2 / 3;
  const Eigen::Quaterniond q0 =
      Eigen::Quaterniond(start[0], start[1], start[2], start[3]).normalized();
  const Eigen::Matrix3d R0 = q0.toRotationMatrix();
  // The ground end of body axis i is the end pointing down: -sign(R0(2, i)).
  Eigen::Vector3d signs;
  for (int i = 0; i < 3; ++i) signs[i] = R0(2, i) > 0 ? -1 : 1;
  // Toppling brings the other end of `arm` down. The topple axis is the edge
  // through the two kept ground ends; the minimal rotation taking the new
  // stance's body-up direction to world z rotates about exactly that edge.
  Eigen::Vector3d new_signs = signs;
  new_signs[arm] = -new_signs[arm];
  const Vector3d up_after = R0 * (-new_signs).normalized();
  const Eigen::Quaterniond rotation =
      Eigen::Quaterniond::FromTwoVectors(up_after, Vector3d::UnitZ());
  // The kept ends' hemispheres roll in place, so the jack pivots about the
  // line through their centers (each kRadius above the ground).
  Vector3d pivot = start.tail<3>();
  for (int i = 0; i < 3; ++i)
    if (i != arm) pivot += .5 * kHalfLength * signs[i] * R0.col(i);
  Eigen::Matrix<double, 7, 1> result;
  const Eigen::Quaterniond q1 = (rotation * q0).normalized();
  result << q1.w(), q1.x(), q1.y(), q1.z(),
      pivot + rotation * (start.tail<3>() - pivot);
  return result;
}
void ToppleFinalGoal(Settings* settings, unsigned seed) {
  std::mt19937 rng(seed);
  const int arm = std::uniform_int_distribution<int>(0, 2)(rng);
  const Eigen::Matrix<double, 7, 1> goal =
      ToppleJack(settings->sim.q_init_objects.at(0), arm);
  settings->final.segment<7>(9) = goal;
  // Index of the matching nominal stance, as published for target info.
  const Eigen::Quaterniond q(goal[0], goal[1], goal[2], goal[3]);
  for (size_t i = 0; i < kNominalOrientationsJack.size(); ++i)
    if ((kNominalOrientationsJack[i].toRotationMatrix().row(2) -
         q.toRotationMatrix().row(2)).norm() < 1e-3)
      settings->final_orientation_index = i;
  std::cout << "Single-topple final goal (seed " << seed << ", arm " << arm
            << "): WXYZ [" << goal.head<4>().transpose() << "], XYZ ["
            << goal.tail<3>().transpose() << "]" << std::endl;
}
bool InWorkspace(const Settings& settings, const VectorXd& p,
                 double tolerance) {
  return p.size() == 9 && p.allFinite() &&
         (p.array() >= settings.lower.array() - tolerance).all() &&
         (p.array() <= settings.upper.array() + tolerance).all();
}
bool ValidTrajectoryMessage(const lcmt_saved_traj& message, int rows) {
  if (message.num_trajectories <= 0 ||
      message.trajectories.size() !=
          static_cast<size_t>(message.num_trajectories) ||
      message.trajectory_names.size() != message.trajectories.size())
    return false;
  std::set<std::string> names;
  for (size_t i = 0; i < message.trajectories.size(); ++i) {
    const auto& block = message.trajectories[i];
    if (!names.insert(message.trajectory_names[i]).second ||
        block.trajectory_name != message.trajectory_names[i] ||
        block.num_points < 2 || block.num_datatypes != rows ||
        block.datapoints.size() != static_cast<size_t>(rows) ||
        block.datatypes.size() != static_cast<size_t>(rows) ||
        block.time_vec.size() != static_cast<size_t>(block.num_points))
      return false;
    for (const auto& row : block.datapoints)
      if (row.size() != block.time_vec.size() ||
          !std::all_of(row.begin(), row.end(),
                       [](double x) { return std::isfinite(x); }))
        return false;
    for (size_t k = 0; k < block.time_vec.size(); ++k)
      if (!std::isfinite(block.time_vec[k]) ||
          (k && block.time_vec[k] <= block.time_vec[k - 1]))
        return false;
  }
  return true;
}
}  // namespace dairlib::trifinger_llm
