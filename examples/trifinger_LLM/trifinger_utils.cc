#include "examples/trifinger_LLM/trifinger_utils.h"

#include <algorithm>
#include <cmath>
#include <iostream>
#include <limits>
#include <queue>
#include <random>
#include <set>
#include <sstream>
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
void OverrideFinalGoal(Settings* settings, double height, bool initial_orientation) {
  DRAKE_THROW_UNLESS(std::isfinite(height));
  if (height >= 0) {
    DRAKE_THROW_UNLESS(settings->task_name == "jack");
    settings->final[15] = height;
    // An airborne goal must not be declared reached by XY alone.
    settings->controller.goal_params.only_use_xy_position = false;
  }
  if (initial_orientation) {
    DRAKE_THROW_UNLESS(settings->task_name == "jack");
    settings->final.segment<4>(9) = settings->sim.q_init_objects.at(0).head<4>().normalized();
    settings->final_orientation_index = 0;
  }
  if (height >= 0 || initial_orientation)
    std::cout << "Overridden final goal: WXYZ [" << settings->final.segment<4>(9).transpose()
              << "], XYZ [" << settings->final.segment<3>(13).transpose() << "]" << std::endl;
}

void OverrideFinalGoalXY(Settings* settings, const std::string& xy) {
  if (xy.empty()) return;
  double x, y;
  char comma;
  std::istringstream stream(xy);
  if (!(stream >> x >> comma >> y) || comma != ',' || !std::isfinite(x) ||
      !std::isfinite(y))
    throw std::runtime_error("--goal_xy: expected \"x,y\" in meters, got \"" +
                             xy + "\"");
  settings->final[13] = x;
  settings->final[14] = y;
  std::cout << "Overridden final goal XY: [" << x << ", " << y << "]"
            << std::endl;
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
  std::vector<int> goal_indices;
  if (settings->task_name == "anything") {
    const auto poses = Load<StablePoses>(TaskRoot(settings->task_name) +
                                         "parameters/stable_poses.yaml");
    DRAKE_THROW_UNLESS(!poses.orientations.empty() &&
                       poses.heights.size() == poses.orientations.size());
    nominals.clear();
    for (const auto& q : poses.orientations)
      nominals.push_back(Eigen::Quaterniond(q[0], q[1], q[2], q[3]).normalized());
    heights = poses.heights;
    goal_indices = poses.goal_pose_indices.value_or(std::vector<int>{});
    DRAKE_THROW_UNLESS(!poses.goal_pose_indices || !goal_indices.empty());
  }
  if (goal_indices.empty())
    for (int i = 0; i < nominals.size(); ++i) goal_indices.push_back(i);
  for (int index : goal_indices)
    DRAKE_THROW_UNLESS(index >= 0 && index < nominals.size());
  const VectorXd& start = settings->sim.q_init_objects.at(0);
  const Eigen::Quaterniond initial =
      Eigen::Quaterniond(start[0], start[1], start[2], start[3]).normalized();
  const auto& object = settings->controller.base_names.at(0);
  if (settings->task_name == "jack" ||
      (settings->task_name == "anything" &&
       (object == "rubber_duck" || object == "bunny" || object == "binoculars"))) {
    // World yaw leaves row 2 of the body rotation unchanged. Exclude the
    // initial support, allowing the same 0.1-rad tilt tolerance as drop tests.
    const auto initial_up = initial.toRotationMatrix().row(2).eval();
    goal_indices.erase(std::remove_if(goal_indices.begin(), goal_indices.end(),
        [&](int i) {
          const auto up = nominals.at(i).toRotationMatrix().row(2).eval();
          const bool side_only = object == "rubber_duck" || object == "bunny";
          return (up - initial_up).norm() < 2 * std::sin(.1 / 2) ||
                 (side_only && std::abs(up[1]) <= .8);
        }), goal_indices.end());
    DRAKE_THROW_UNLESS(!goal_indices.empty());
  }
  settings->final_orientation_index = goal_indices.at(
      std::uniform_int_distribution<int>(0, goal_indices.size() - 1)(rng));
  Eigen::Quaterniond nominal = nominals.at(settings->final_orientation_index);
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
Vector3d FingerShoulder(int finger) {
  DRAKE_THROW_UNLESS(finger >= 0 && finger < 3);
  // Finger 0's shoulder is 0.04 m from the center along +y; fingers 1 and 2
  // are rotated by -120 and -240 degrees about z.
  const double angle = M_PI / 2 - finger * 2 * M_PI / 3;
  return Vector3d(.04 * std::cos(angle), .04 * std::sin(angle), .29);
}
double ElbowOutReach() { return .32 * std::cos(kElbowOutKneeLimit / 2); }
Vector3d ElbowOutKnee(int finger, const Vector3d& tip) {
  const Vector3d shoulder = FingerShoulder(finger);
  // The base joint rotates about the shoulder's radial direction.
  const double angle = M_PI / 2 - finger * 2 * M_PI / 3;
  const Vector3d radial(std::cos(angle), std::sin(angle), 0);
  const Vector3d reach = tip - shoulder;
  const double length = reach.norm();
  DRAKE_THROW_UNLESS(length > 1e-9);
  const Vector3d along = reach / length;
  Vector3d outward = radial - radial.dot(along) * along;
  // Degenerate only for a tip straight out at shoulder height.
  if (outward.norm() < 1e-9) outward = Vector3d::UnitZ();
  const double height = std::sqrt(std::max(0., .16 * .16 - length * length / 4));
  return shoulder + reach / 2 + height * outward.normalized();
}
namespace {
// urdf/trifinger.urdf's lower link mesh, as Drake's convex hull, about the
// knee-to-tip axis (s = 0 at the knee, 1 at the tip): 18.4 mm from 13 mm above
// the knee, tapering linearly to 10.5 mm at the tip. Capsule i spans
// [kStalkBreaks[i], kStalkBreaks[i + 1]] with the largest hull radius on it.
constexpr std::array<double, 5> kStalkBreaks{-.013 / .16, .4, .7, .88, 1};
constexpr std::array<double, 4> kStalkRadii{.0184, .015, .0123, .0107};
constexpr double kStalkStep = .002;  // m of tip travel between stalk checks

double SegmentDistance(const Vector3d& p1, const Vector3d& q1,
                       const Vector3d& p2, const Vector3d& q2) {
  const Vector3d d1 = q1 - p1, d2 = q2 - p2, r = p1 - p2;
  const double a = d1.squaredNorm(), e = d2.squaredNorm(), f = d2.dot(r);
  constexpr double kEpsilon = 1e-14;
  double s = 0, t = 0;
  if (a <= kEpsilon && e <= kEpsilon) return r.norm();
  if (a <= kEpsilon) {
    t = std::clamp(f / e, 0., 1.);
  } else {
    const double c = d1.dot(r);
    if (e <= kEpsilon) {
      s = std::clamp(-c / a, 0., 1.);
    } else {
      const double b = d1.dot(d2), denominator = a * e - b * b;
      s = denominator > 0 ? std::clamp((b * f - c * e) / denominator, 0., 1.)
                          : 0.;
      t = (b * s + f) / e;
      if (t < 0) {
        t = 0;
        s = std::clamp(-c / a, 0., 1.);
      } else if (t > 1) {
        t = 1;
        s = std::clamp((b - c) / a, 0., 1.);
      }
    }
  }
  return (p1 + s * d1 - p2 - t * d2).norm();
}

struct StalkPose {
  std::array<Vector3d, 5> points;  // at kStalkBreaks
  Vector3d lower, upper;           // bounding box
};
StalkPose MakeStalk(int finger, const Vector3d& tip) {
  const Vector3d knee = ElbowOutKnee(finger, tip);
  StalkPose stalk;
  for (int k = 0; k < 5; ++k)
    stalk.points[k] = knee + kStalkBreaks[k] * (tip - knee);
  stalk.lower = stalk.points[0].cwiseMin(stalk.points[4]).array() - kStalkRadii[0];
  stalk.upper = stalk.points[0].cwiseMax(stalk.points[4]).array() + kStalkRadii[0];
  return stalk;
}
bool BoxesOverlap(const Vector3d& lower_a, const Vector3d& upper_a,
                  const Vector3d& lower_b, const Vector3d& upper_b) {
  return (lower_a.array() <= upper_b.array()).all() &&
         (lower_b.array() <= upper_a.array()).all();
}
// Exact for the capsule model when `floor` is -infinity; otherwise any value
// at or above `floor` means at least that much clearance.
double Clearance(const StalkPose& a, const StalkPose& b,
                 double floor = -std::numeric_limits<double>::infinity()) {
  const double axis =
      SegmentDistance(a.points[0], a.points[4], b.points[0], b.points[4]) -
      2 * kStalkRadii[0];
  if (axis >= floor && floor > -std::numeric_limits<double>::infinity())
    return axis;
  double clearance = std::numeric_limits<double>::infinity();
  for (int u = 0; u < 4; ++u)
    for (int v = 0; v < 4; ++v)
      clearance = std::min(
          clearance, SegmentDistance(a.points[u], a.points[u + 1], b.points[v],
                                     b.points[v + 1]) -
                         kStalkRadii[u] - kStalkRadii[v]);
  return clearance;
}
}  // namespace
double StalkClearance(int finger_a, const Vector3d& tip_a, int finger_b,
                      const Vector3d& tip_b) {
  return Clearance(MakeStalk(finger_a, tip_a), MakeStalk(finger_b, tip_b));
}
namespace {
// Largest s >= 0 with |point + s * direction - shoulder| <= reach (unit XY
// direction); 0 when the point itself is out of reach.
double OffsetWithinReach(const Vector3d& point, const Eigen::Vector2d& direction,
                         const Vector3d& shoulder, double reach) {
  const Vector3d r = point - shoulder;
  const double b = direction.dot(r.head<2>());
  const double c = r.squaredNorm() - reach * reach;
  if (c > 0) return 0;
  return -b + std::sqrt(b * b - c);
}
}  // namespace
RepositionPath MakeRepositionPath(const Settings& settings, const VectorXd& x,
                                  const VectorXd& sample) {
  RepositionPath path{x.head(9), x.head(9), sample, sample};
  const Eigen::Vector2d object = x.segment<2>(13);
  for (int finger = 0; finger < 3; ++finger) {
    const int i = 3 * finger;
    const Eigen::Vector2d start = x.segment<2>(i);
    const Eigen::Vector2d segment = sample.segment<2>(i) - start;
    Eigen::Vector2d direction;
    if (segment.norm() > 1e-9) {
      // Translate the segment away from the object. Use the left side when
      // the object lies exactly on the segment's line.
      direction = Eigen::Vector2d(-segment.y(), segment.x()).normalized();
      if (direction.dot(object - start) > 0) direction = -direction;
    } else {
      direction = start - object;
      if (direction.norm() < 1e-9)
        direction = settings.initial_tips.segment<2>(i);
      direction.normalize();
    }
    // Keep both corners where the finger can reach with its elbow out.
    const Vector3d shoulder = FingerShoulder(finger);
    const double distance = std::min(
        {settings.reposition.outward_distance,
         OffsetWithinReach(x.segment<3>(i), direction, shoulder, ElbowOutReach()),
         OffsetWithinReach(sample.segment<3>(i), direction, shoulder,
                           ElbowOutReach())});
    const Eigen::Vector2d offset = distance * direction;
    path[1].segment<2>(i) += offset;
    path[2].segment<2>(i) += offset;
  }
  return path;
}

namespace {
// Closest distance over independent progress along the two segments. A
// waiting finger is represented by a zero-length segment.
bool SweepsClear(const Vector3d& a, const Vector3d& b,
                 const Vector3d& c, const Vector3d& d) {
  constexpr double kSeparationSquared = .02 * .02;
  const auto distance_squared = [](const Vector3d& p, const Vector3d& start,
                                   const Vector3d& end) {
    const Vector3d delta = end - start;
    const double t = delta.squaredNorm() > 0
        ? std::clamp((p - start).dot(delta) / delta.squaredNorm(), 0., 1.)
        : 0.;
    return (p - start - t * delta).squaredNorm();
  };
  if (std::min({distance_squared(a, c, d), distance_squared(b, c, d),
                distance_squared(c, a, b), distance_squared(d, a, b)}) <
      kSeparationSquared)
    return false;
  const Vector3d u = b - a, v = d - c;
  const Vector3d normal = u.cross(v);
  const double denominator = normal.squaredNorm();
  if (denominator == 0) return true;
  const double t = (c - a).cross(v).dot(normal) / denominator;
  const double w = (c - a).cross(u).dot(normal) / denominator;
  return t < 0 || t > 1 || w < 0 || w > 1 ||
         (a + t * u - c - w * v).squaredNorm() >= kSeparationSquared;
}

// A finger's stalks within one batch: waiting at corner c (0..3) or sweeping
// leg l (from corner l to l + 1), sampled at most kStalkStep of tip travel apart.
struct StalkSweep {
  std::vector<StalkPose> stalks;
  Vector3d lower, upper;
};
StalkSweep MakeStalkSweep(int finger, const Vector3d& from, const Vector3d& to) {
  StalkSweep sweep;
  const int steps = static_cast<int>(std::ceil((to - from).norm() / kStalkStep));
  for (int step = 0; step <= steps; ++step)
    sweep.stalks.push_back(MakeStalk(
        finger, steps ? from + (static_cast<double>(step) / steps) * (to - from)
                      : from));
  sweep.lower = sweep.stalks[0].lower;
  sweep.upper = sweep.stalks[0].upper;
  for (const auto& stalk : sweep.stalks) {
    sweep.lower = sweep.lower.cwiseMin(stalk.lower);
    sweep.upper = sweep.upper.cwiseMax(stalk.upper);
  }
  return sweep;
}
// Whether every pair of stalks across two sweeps keeps at least `floor`.
bool StalkSweepsClear(const StalkSweep& a, const StalkSweep& b, double floor) {
  if (!BoxesOverlap(a.lower, a.upper, b.lower, b.upper)) return true;
  for (const auto& p : a.stalks) {
    if (!BoxesOverlap(p.lower, p.upper, b.lower, b.upper)) continue;
    for (const auto& q : b.stalks)
      if (BoxesOverlap(p.lower, p.upper, q.lower, q.upper) &&
          Clearance(p, q, floor) < floor)
        return false;
  }
  return true;
}

}  // namespace

// Each base-four digit is a finger's progress: start, two corners, sample.
// Find the fewest batches of safe moves, trying larger batches first.
std::vector<std::array<int, 3>> ScheduleReposition(
    const RepositionPath& path) {
  // Sweep k < 4 waits at corner k; sweep 4 + l moves along leg l.
  std::array<std::array<StalkSweep, 7>, 3> sweeps;
  for (int i = 0; i < 3; ++i)
    for (int k = 0; k < 7; ++k)
      sweeps[i][k] = k < 4
          ? MakeStalkSweep(i, path[k].segment<3>(3 * i),
                           path[k].segment<3>(3 * i))
          : MakeStalkSweep(i, path[k - 4].segment<3>(3 * i),
                           path[k - 3].segment<3>(3 * i));
  // A pair already overlapping at the start may separate but not overlap more.
  std::array<std::array<double, 3>, 3> floor{};
  for (int i = 0; i < 3; ++i)
    for (int j = 0; j < i; ++j)
      floor[i][j] = std::min(
          0., Clearance(sweeps[i][0].stalks[0], sweeps[j][0].stalks[0]) - 1e-9);
  // Memoized per finger pair and sweep pair: -1 unknown, 0 blocked, 1 clear.
  std::array<std::array<std::array<int, 49>, 3>, 3> stalks_clear;
  for (auto& row : stalks_clear)
    for (auto& entry : row) entry.fill(-1);
  const auto sweep_index = [](int from, int to) {
    return from == to ? from : 4 + from;
  };
  constexpr int kDone = 63;
  constexpr std::array<int, 3> stride{1, 4, 16};
  const auto decode = [](int id) {
    return std::array<int, 3>{id % 4, (id / 4) % 4, id / 16};
  };
  std::array<int, 64> parent;
  parent.fill(-1);
  parent[0] = 0;
  std::queue<int> pending;
  pending.push(0);
  while (!pending.empty() && parent[kDone] == -1) {
    const int id = pending.front();
    pending.pop();
    const auto from = decode(id);
    for (int mask : {7, 3, 5, 6, 1, 2, 4}) {
      auto to = from;
      int next = id;
      for (int i = 0; i < 3; ++i) {
        if (mask & (1 << i)) {
          ++to[i];
          next += stride[i];
        }
      }
      if (*std::max_element(to.begin(), to.end()) > 3 || parent[next] != -1)
        continue;
      bool clear = true;
      for (int i = 0; i < 3 && clear; ++i) {
        for (int j = 0; j < i && clear; ++j) {
          clear = SweepsClear(path[from[i]].segment<3>(3 * i),
                              path[to[i]].segment<3>(3 * i),
                              path[from[j]].segment<3>(3 * j),
                              path[to[j]].segment<3>(3 * j));
          if (!clear) break;
          const int a = sweep_index(from[i], to[i]);
          const int b = sweep_index(from[j], to[j]);
          int& known = stalks_clear[i][j][7 * a + b];
          if (known < 0)
            known = StalkSweepsClear(sweeps[i][a], sweeps[j][b], floor[i][j]);
          clear = known;
        }
      }
      if (clear) {
        parent[next] = id;
        pending.push(next);
      }
    }
  }
  if (parent[kDone] == -1) return {};
  std::vector<std::array<int, 3>> schedule;
  for (int id = kDone; id != 0; id = parent[id])
    schedule.push_back(decode(id));
  std::reverse(schedule.begin(), schedule.end());
  return schedule;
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
void ToppleFinalGoal(Settings* settings, unsigned seed, int topple_arm) {
  std::mt19937 rng(seed);
  const int drawn = std::uniform_int_distribution<int>(0, 2)(rng);
  DRAKE_THROW_UNLESS(topple_arm <= 2);
  const int arm = topple_arm >= 0 ? topple_arm : drawn;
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
