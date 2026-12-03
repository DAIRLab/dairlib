#include "examples/trifinger_LLM/trifinger_sampling.h"

#include <algorithm>
#include <cmath>
#include <future>
#include <iostream>
#include <limits>

#include "c3/core/traj_eval.h"
#include "dairlib/lcmt_radio_out.hpp"
#include "examples/sampling_c3/goal_generator.h"
#include "systems/framework/timestamped_vector.h"

#include "drake/geometry/proximity/polygon_surface_mesh.h"
#include "drake/geometry/query_object.h"
#include "drake/geometry/shape_specification.h"
#include "drake/systems/framework/diagram_builder.h"

namespace dairlib::trifinger_llm {

using c3::traj_eval::TrajectoryEvaluator;
using Eigen::Quaterniond;

namespace {
// Distance from p to the capsule's surface (negative inside).
double CapsuleDistance(const JackSurface::Capsule& c, const Vector3d& p) {
  const double s =
      std::clamp((p - c.center).dot(c.axis), -c.half_length, c.half_length);
  return (p - (c.center + s * c.axis)).norm() - c.radius;
}
// Two unit vectors orthogonal to axis.
std::pair<Vector3d, Vector3d> Basis(const Vector3d& axis) {
  const Vector3d helper =
      std::abs(axis.x()) < .9 ? Vector3d::UnitX() : Vector3d::UnitY();
  const Vector3d b1 = axis.cross(helper).normalized();
  return {b1, axis.cross(b1)};
}
}  // namespace

JackSurface::JackSurface(const ReducedModel& model, int around, int along,
                         int cap_rings) {
  const Plant& plant = *model.plant;
  const auto& inspector =
      plant.get_geometry_query_input_port()
          .Eval<drake::geometry::QueryObject<double>>(*model.context)
          .inspector();
  // The object's state pose is capsule_1's (the jack's base body).
  const auto X_WBase =
      plant.EvalBodyPoseInWorld(*model.context, plant.GetBodyByName("capsule_1"));
  for (const auto* name : {"capsule_1", "capsule_2", "capsule_3"}) {
    const auto& body = plant.GetBodyByName(name);
    const auto X_BaseB =
        X_WBase.InvertAndCompose(plant.EvalBodyPoseInWorld(*model.context, body));
    for (const auto& id : plant.GetCollisionGeometriesForBody(body)) {
      const auto* capsule =
          dynamic_cast<const drake::geometry::Capsule*>(&inspector.GetShape(id));
      if (!capsule) continue;  // the capsule-end ground spheres
      const auto X_BaseG = X_BaseB * inspector.GetPoseInFrame(id);
      capsules_.push_back({X_BaseG.translation(),
                           X_BaseG.rotation().col(2).normalized(),
                           capsule->length() / 2, capsule->radius()});
    }
  }
  DRAKE_THROW_UNLESS(!capsules_.empty());

  const auto add = [&](const Vector3d& a, const Vector3d& b, const Vector3d& c,
                       const Vector3d& inside, int self) {
    Vector3d normal = (b - a).cross(c - a);
    const double area = normal.norm() / 2;
    if (area < 1e-12) return;
    normal.normalize();
    const Vector3d centroid = (a + b + c) / 3;
    if (normal.dot(centroid - inside) < 0) normal = -normal;
    // Drop faces inside another capsule (where the capsules cross).
    for (int k = 0; k < static_cast<int>(capsules_.size()); ++k)
      if (k != self && CapsuleDistance(capsules_[k], centroid) < -1e-6) return;
    faces_.push_back({a, b, c, normal, area});
  };
  for (int k = 0; k < static_cast<int>(capsules_.size()); ++k) {
    const auto& cap = capsules_[k];
    const auto [b1, b2] = Basis(cap.axis);
    const auto ring = [&](double t) {
      return Vector3d(std::cos(t) * b1 + std::sin(t) * b2);
    };
    // Cylinder.
    for (int i = 0; i < around; ++i) {
      const double t0 = 2 * M_PI * i / around, t1 = 2 * M_PI * (i + 1) / around;
      for (int j = 0; j < along; ++j) {
        const double s0 = -cap.half_length + 2 * cap.half_length * j / along;
        const double s1 = -cap.half_length + 2 * cap.half_length * (j + 1) / along;
        const Vector3d p00 = cap.center + s0 * cap.axis + cap.radius * ring(t0);
        const Vector3d p01 = cap.center + s0 * cap.axis + cap.radius * ring(t1);
        const Vector3d p10 = cap.center + s1 * cap.axis + cap.radius * ring(t0);
        const Vector3d p11 = cap.center + s1 * cap.axis + cap.radius * ring(t1);
        const Vector3d inside = cap.center + (s0 + s1) / 2 * cap.axis;
        add(p00, p01, p11, inside, k);
        add(p00, p11, p10, inside, k);
      }
    }
    // Hemispherical ends.
    for (int end : {-1, 1}) {
      const Vector3d sphere = cap.center + end * cap.half_length * cap.axis;
      const auto point = [&](double t, double phi) {
        return Vector3d(sphere + cap.radius * (std::cos(phi) * ring(t) +
                                               end * std::sin(phi) * cap.axis));
      };
      for (int i = 0; i < around; ++i) {
        const double t0 = 2 * M_PI * i / around, t1 = 2 * M_PI * (i + 1) / around;
        for (int j = 0; j < cap_rings; ++j) {
          const double f0 = M_PI / 2 * j / cap_rings;
          const double f1 = M_PI / 2 * (j + 1) / cap_rings;
          add(point(t0, f0), point(t1, f0), point(t1, f1), sphere, k);
          add(point(t0, f0), point(t1, f1), point(t0, f1), sphere, k);
        }
      }
    }
  }
  DRAKE_THROW_UNLESS(!faces_.empty());
  double total = 0;
  for (const auto& face : faces_) {
    total += face.area;
    cumulative_area_.push_back(total);
  }
}

double JackSurface::SignedDistance(const Vector3d& p) const {
  double distance = std::numeric_limits<double>::infinity();
  for (const auto& c : capsules_) distance = std::min(distance, CapsuleDistance(c, p));
  return distance;
}

std::pair<Vector3d, Vector3d> JackSurface::RandomPoint(std::mt19937& rng) const {
  std::uniform_real_distribution<double> unit(0, 1);
  const double pick = unit(rng) * cumulative_area_.back();
  const auto it =
      std::lower_bound(cumulative_area_.begin(), cumulative_area_.end(), pick);
  const Face& face =
      faces_[std::min<size_t>(it - cumulative_area_.begin(), faces_.size() - 1)];
  double a = unit(rng), b = unit(rng);
  if (a + b > 1) {  // as generate_samples' mesh-normal sampling
    a = 1 - a;
    b = 1 - b;
  }
  return {(1 - a - b) * face.v0 + a * face.v1 + b * face.v2, face.normal};
}

// An LLMC3Controller configured like TrifingerLlmController's, on its own
// reduced model, that solves C3 from a given state.
class TrifingerSamplingC3::Evaluator {
 public:
  explicit Evaluator(const Settings& settings)
      : model_(settings.controller.object_models.at(0),
               settings.task.ground_contacts) {
    c3_ = std::make_unique<systems::LLMC3Controller>(
        *model_.plant, model_.context, *model_.autodiff,
        model_.ad_context.get(), model_.pairs, settings.controller, 3);
    c3_->set_workspace_checks_enabled(false);
    c3_->set_position_constraints_enabled(settings.task.c3_position_constraints);
    c3_->set_velocity_constraints_enabled(settings.task.c3_velocity_constraints);
    context_ = c3_->CreateDefaultContext();
    // No sample: the controller stays out of C3 and plans from the state.
    c3_->get_input_port_sample().FixValue(context_.get(), VectorXd::Zero(9));
    c3_->get_input_port_final_target().FixValue(context_.get(), settings.final);
    c3_->get_input_port_reposition_ready().FixValue(context_.get(),
                                                    VectorXd::Zero(1));
    c3_->get_input_port_radio().FixValue(context_.get(), lcmt_radio_out{});
  }

  double Cost(const VectorXd& state, const VectorXd& subgoal, double time,
              C3CostComputationType type) {
    context_->SetTime(time);
    systems::TimestampedVector<double> measured(state);
    measured.set_timestamp(time);
    c3_->get_input_port_lcs_state().FixValue(context_.get(), measured);
    c3_->get_input_port_target().FixValue(context_.get(), subgoal);
    auto discrete = c3_->AllocateDiscreteVariables();
    c3_->CalcForcedDiscreteVariableUpdate(*context_, discrete.get());
    context_->get_mutable_discrete_state().SetFrom(*discrete);
    const auto plan = c3_->current_plan();
    DRAKE_THROW_UNLESS(plan != nullptr);
    if (type == C3CostComputationType::kUseC3Plan)
      return TrajectoryEvaluator::ComputeQuadraticTrajectoryCost(plan.get());
    if (type == C3CostComputationType::kSimLCS) {
      // Roll the plan's inputs out through its LCS.
      const auto u = plan->GetInputSolution();
      const auto x = TrajectoryEvaluator::SimulateLCSOverTrajectory(
          plan->GetStateSolution().front(), u, plan->GetLCS());
      const auto costs = plan->GetCostMatrices();
      return TrajectoryEvaluator::ComputeQuadraticTrajectoryCost(
          x, plan->GetDesiredState(), costs.Q, u, costs.R);
    }
    throw std::runtime_error(
        "Trifinger sampling C3 supports cost_type kSimLCS (0) and kUseC3Plan (1)");
  }

 private:
  ReducedModel model_;
  std::unique_ptr<systems::LLMC3Controller> c3_;
  std::unique_ptr<Context> context_;
};

// Continue IK from the measured joints along the same Cartesian legs the
// executor uses, rather than allowing IK to change branches at the sample.
class TrifingerSamplingC3::RepositionCheck {
 public:
  explicit RepositionCheck(const Settings& settings) {
    drake::systems::DiagramBuilder<double> builder;
    auto [plant, scene_graph] =
        drake::multibody::AddMultibodyPlantSceneGraph(&builder, 0.0);
    plant_ = &plant;
    robot_ = AddRobot(plant_, &scene_graph);
    AddCubeAndGround(plant_, false, settings.sim.object_models.at(0));
    plant_->Finalize();
    diagram_ = builder.Build();
    root_context_ = diagram_->CreateDefaultContext();
    context_ = &plant_->GetMyMutableContextFromRoot(root_context_.get());
    lower_ = plant_->GetPositionLowerLimits();
    upper_ = plant_->GetPositionUpperLimits();
    for (const auto* name : {"capsule_1", "capsule_2", "capsule_3"}) {
      const auto& ids =
          plant_->GetCollisionGeometriesForBody(plant_->GetBodyByName(name));
      object_ids_.insert(object_ids_.end(), ids.begin(), ids.end());
    }
    const auto& inspector = Query().inspector();
    for (int finger = 0; finger < 3; ++finger) {
      const std::string suffix = std::to_string(120 * finger);
      for (const auto* name : {"finger_upper_link_", "finger_middle_link_",
                               "finger_lower_link_"}) {
        const auto& ids = plant_->GetCollisionGeometriesForBody(
            plant_->GetBodyByName(name + suffix));
        for (const auto id : ids) {
          const auto& shape = inspector.GetShape(id);
          const auto* mesh = dynamic_cast<const drake::geometry::Mesh*>(&shape);
          const auto* convex = dynamic_cast<const drake::geometry::Convex*>(&shape);
          DRAKE_THROW_UNLESS(mesh || convex);
          const auto& hull = mesh ? mesh->GetConvexHull() : convex->GetConvexHull();
          Vector3d lower = hull.vertex(0), upper = lower;
          for (int vertex = 1; vertex < hull.num_vertices(); ++vertex) {
            lower = lower.cwiseMin(hull.vertex(vertex));
            upper = upper.cwiseMax(hull.vertex(vertex));
          }
          stalks_[finger].push_back({id, (upper + lower) / 2, (upper - lower) / 2});
        }
      }
      for (int joint = 0; joint < 3; ++joint) {
        constexpr std::array<const char*, 3> names{
            "finger_base_to_upper_joint_", "finger_upper_to_middle_joint_",
            "finger_middle_to_lower_joint_"};
        joint_index_[finger][joint] =
            plant_->GetJointByName(names[joint] + suffix).position_start();
      }
      // As the OSC enforces: the knee (joint closest to the tip) never
      // straightens, so its elbow stays pointed away from the center. A path
      // that needs it to fails TrackPoint.
      double& knee = upper_[joint_index_[finger][2]];
      knee = std::min(knee, kElbowOutKneeLimit);
    }
  }

  void SetState(const VectorXd& x, const VectorXd& joints) {
    plant_->SetPositions(context_, robot_, joints);
    const Quaterniond orientation(x[9], x[10], x[11], x[12]);
    plant_->SetFreeBodyPose(
        context_, plant_->GetBodyByName("capsule_1"),
        drake::math::RigidTransformd(orientation.normalized(), x.segment<3>(13)));
    start_q_ = plant_->GetPositions(*context_);
  }

  bool FingerPathClear(const RepositionPath& path, int finger) {
    VectorXd q = start_q_;
    plant_->SetPositions(context_, q);
    if (!StalkClear(finger)) return false;
    auto& legs = checkpoints_[finger];
    for (auto& leg : legs) leg.clear();
    for (int leg = 0; leg < 3; ++leg) {
      const Vector3d from = path[leg].segment<3>(3 * finger);
      const Vector3d to = path[leg + 1].segment<3>(3 * finger);
      // Include each corner and the sample, with at most 2 mm between
      // Cartesian checkpoints along the leg.
      const int steps = std::max(1, static_cast<int>(std::ceil((to - from).norm() / .002)));
      legs[leg].push_back(MakeCheckpoint(finger, q));
      for (int step = 1; step <= steps; ++step) {
        const Vector3d desired = from + (static_cast<double>(step) / steps) * (to - from);
        if (!TrackPoint(finger, desired, &q) || !StalkClear(finger)) return false;
        legs[leg].push_back(MakeCheckpoint(finger, q));
      }
    }
    return true;
  }

  bool Check(const RepositionPath& path, const VectorXd& x,
             const VectorXd& joints) {
    SetState(x, joints);
    for (int finger = 0; finger < 3; ++finger)
      if (!FingerPathClear(path, finger)) return false;
    return StalksClearOnSchedule(path);
  }

  bool StalksClearOnSchedule(const RepositionPath& path) {
    const auto schedule = ScheduleReposition(path);
    if (schedule.empty()) return false;
    std::array<int, 3> from{};
    for (const auto& to : schedule) {
      for (int i = 0; i < 3; ++i)
        for (int j = 0; j < i; ++j)
          if (!BatchPairClear(i, from[i], to[i], j, from[j], to[j]))
            return false;
      from = to;
    }
    return true;
  }

 private:
  struct Stalk {
    drake::geometry::GeometryId id;
    Vector3d center, half_extent;
  };
  struct Bounds {
    Vector3d center, half_extent;
  };
  struct Checkpoint {
    Vector3d joints;
    std::vector<Bounds> bounds;
  };

  const drake::geometry::QueryObject<double>& Query() const {
    return plant_->get_geometry_query_input_port()
        .Eval<drake::geometry::QueryObject<double>>(*context_);
  }

  Checkpoint MakeCheckpoint(int finger, const VectorXd& q) const {
    Checkpoint point;
    for (int j = 0; j < 3; ++j)
      point.joints[j] = q[joint_index_[finger][j]];
    for (const auto& stalk : stalks_[finger]) {
      const auto pose = Query().GetPoseInWorld(stalk.id);
      point.bounds.push_back({pose * stalk.center,
          pose.rotation().matrix().cwiseAbs() * stalk.half_extent});
    }
    return point;
  }

  bool BatchPairClear(int i, int start_i, int end_i,
                      int j, int start_j, int end_j) {
    const auto& first = checkpoints_[i][std::min(start_i, 2)];
    const auto& second = checkpoints_[j][std::min(start_j, 2)];
    // A waiting finger remains at one corner. Moving fingers may advance at
    // different rates, so compare every pair of checkpoints within the batch.
    const auto range = [](const auto& points, int start, int end) {
      if (start != end) return std::pair<size_t, size_t>{0, points.size()};
      const size_t point = start == 3 ? points.size() - 1 : 0;
      return std::pair<size_t, size_t>{point, point + 1};
    };
    const auto [begin_i, limit_i] = range(first, start_i, end_i);
    const auto [begin_j, limit_j] = range(second, start_j, end_j);
    VectorXd q = start_q_;
    for (size_t a = begin_i; a < limit_i; ++a) {
      for (size_t b = begin_j; b < limit_j; ++b) {
        bool positioned = false;
        for (size_t u = 0; u < stalks_[i].size(); ++u) {
          for (size_t v = 0; v < stalks_[j].size(); ++v) {
            const auto& x = first[a].bounds[u];
            const auto& y = second[b].bounds[v];
            if (((x.center - y.center).cwiseAbs().array() >
                 (x.half_extent + y.half_extent).array()).any())
              continue;
            if (!positioned) {
              for (int k = 0; k < 3; ++k) {
                q[joint_index_[i][k]] = first[a].joints[k];
                q[joint_index_[j][k]] = second[b].joints[k];
              }
              plant_->SetPositions(context_, q);
              positioned = true;
            }
            if (Query().ComputeSignedDistancePairClosestPoints(
                    stalks_[i][u].id, stalks_[j][v].id).distance < 0)
              return false;
          }
        }
      }
    }
    return true;
  }

  bool TrackPoint(int finger, const Vector3d& desired, VectorXd* q) {
    const auto& tip = plant_->GetBodyByName(kTips[finger]);
    const auto& frame = plant_->world_frame();
    MatrixXd jacobian(3, plant_->num_positions());
    for (int iteration = 0; iteration < 24; ++iteration) {
      const Vector3d error =
          desired - plant_->EvalBodyPoseInWorld(*context_, tip).translation();
      if (error.norm() <= .0001) return true;
      plant_->CalcJacobianTranslationalVelocity(
          *context_, drake::multibody::JacobianWrtVariable::kQDot,
          tip.body_frame(), Vector3d::Zero(), frame, frame, &jacobian);
      Eigen::Matrix3d J;
      for (int j = 0; j < 3; ++j) J.col(j) = jacobian.col(joint_index_[finger][j]);
      const Eigen::Matrix3d gram = J * J.transpose() +
                                   1e-6 * Eigen::Matrix3d::Identity();
      const Vector3d increment = J.transpose() * gram.ldlt().solve(error);
      for (int j = 0; j < 3; ++j) {
        const int index = joint_index_[finger][j];
        (*q)[index] = std::clamp((*q)[index] + std::clamp(increment[j], -.1, .1),
                                 lower_[index], upper_[index]);
      }
      plant_->SetPositions(context_, *q);
    }
    return false;
  }

  bool StalkClear(int finger) const {
    const auto& query = Query();
    for (const auto& stalk : stalks_[finger])
      for (const auto object : object_ids_)
        if (query.ComputeSignedDistancePairClosestPoints(stalk.id, object).distance < 0)
          return false;
    return true;
  }

  Plant* plant_{};
  drake::multibody::ModelInstanceIndex robot_;
  std::unique_ptr<drake::systems::Diagram<double>> diagram_;
  std::unique_ptr<Context> root_context_;
  Context* context_{};
  VectorXd start_q_, lower_, upper_;
  std::array<std::array<int, 3>, 3> joint_index_;
  std::array<std::vector<Stalk>, 3> stalks_;
  std::array<std::array<std::vector<Checkpoint>, 3>, 3> checkpoints_;
  std::vector<drake::geometry::GeometryId> object_ids_;
};

TrifingerSamplingC3::TrifingerSamplingC3(const Settings& settings, unsigned seed)
    : settings_(settings),
      geometry_model_(std::make_unique<ReducedModel>(
          settings.controller.object_models.at(0), settings.task.ground_contacts)),
      rng_(seed),
      subgoal_(settings.final),
      target_(VectorXd::Zero(9)) {
  DRAKE_THROW_UNLESS(geometry_model_->plant->HasBodyNamed("capsule_1"));
  surface_ = std::make_unique<JackSurface>(*geometry_model_);
  const auto& plant = *geometry_model_->plant;
  const auto& inspector =
      plant.get_geometry_query_input_port()
          .Eval<drake::geometry::QueryObject<double>>(*geometry_model_->context)
          .inspector();
  const auto* tip = dynamic_cast<const drake::geometry::Sphere*>(
      &inspector.GetShape(plant.GetCollisionGeometriesForBody(
          plant.GetBodyByName(kTips[0]))[0]));
  DRAKE_THROW_UNLESS(tip != nullptr);
  tip_radius_ = tip->radius();
  const auto& sampling = settings.controller.sampling_params;
  const int count = 2 + std::max(sampling.num_additional_samples_c3,
                                 sampling.num_additional_samples_repos);
  for (int i = 0; i < count; ++i)
    evaluators_.push_back(std::make_unique<Evaluator>(settings));
  std::cout << "Trifinger sampling C3: " << surface_->faces().size()
            << " jack mesh faces, " << count << " parallel C3 evaluators, "
            << "sample rejection within " << tip_radius_ + kSurfaceGap
            << " m of the jack" << std::endl;
  worker_check_ = std::make_unique<RepositionCheck>(settings);
  live_check_ = std::make_unique<RepositionCheck>(settings);
  worker_ = std::thread(&TrifingerSamplingC3::Work, this);
}

TrifingerSamplingC3::~TrifingerSamplingC3() {
  {
    std::lock_guard<std::mutex> lock(mutex_);
    stop_ = true;
  }
  wake_.notify_one();
  if (worker_.joinable()) worker_.join();
}

TrifingerSamplingC3::Evaluation TrifingerSamplingC3::evaluation() const {
  std::lock_guard<std::mutex> lock(evaluation_mutex_);
  return evaluation_;
}

VectorXd TrifingerSamplingC3::chosen_sample() const {
  return have_target_ && !was_active_ ? target_ : VectorXd::Zero(9).eval();
}

VectorXd TrifingerSamplingC3::Lookahead(const VectorXd& x) {
  VectorXd subgoal = settings_.final;
  const Quaterniond current(x[9], x[10], x[11], x[12]);
  const Quaterniond final(subgoal[9], subgoal[10], subgoal[11], subgoal[12]);
  const auto [orientation, position] = systems::InterpolateObjectGoal(
      settings_.controller.goal_params, current.normalized(), x.segment<3>(13),
      final.normalized(), subgoal.segment<3>(13), &last_rotation_axis_);
  subgoal.segment<4>(9) << orientation.w(), orientation.x(), orientation.y(),
      orientation.z();
  subgoal.segment<3>(13) = position;
  return subgoal;
}

std::vector<VectorXd> TrifingerSamplingC3::NewSamples(const Snapshot& snap,
                                                      int count) {
  const auto& x = snap.x;
  worker_check_->SetState(x, snap.joint_positions);
  const auto& sampling = settings_.controller.sampling_params;
  const Quaterniond rotation =
      Quaterniond(x[9], x[10], x[11], x[12]).normalized();
  const Vector3d translation = x.segment<3>(13);
  const double min_distance = tip_radius_ + kSurfaceGap;
  std::vector<VectorXd> samples;
  for (int n = 0; n < count; ++n) {
    VectorXd tips = x.head(9);
    bool reachable = true;
    for (int finger = 0; finger < 3 && reachable; ++finger) {
      bool found = false;
      for (int attempt = 0; attempt < sampling.max_attempts; ++attempt) {
        const auto [point, normal] = surface_->RandomPoint(rng_);
        // The mesh faces approximate the capsule surface. Find the requested
        // gap from the actual union of capsules, including at arm junctions.
        double near = 0, far = 2 * min_distance;
        if (surface_->SignedDistance(point + far * normal) < min_distance)
          continue;
        for (int iteration = 0; iteration < 18; ++iteration) {
          const double mid = (near + far) / 2;
          if (surface_->SignedDistance(point + mid * normal) < min_distance)
            near = mid;
          else
            far = mid;
        }
        const Vector3d local = point + far * normal;
        const Vector3d world = rotation * local + translation;
        bool ok = true;
        for (int axis = 0; ok && axis < 3; ++axis)
          ok = world[axis] >= settings_.lower[3 * finger + axis] &&
               world[axis] <= settings_.upper[3 * finger + axis];
        for (int other = 0; ok && other < finger; ++other)
          ok = (world - tips.segment<3>(3 * other)).norm() >= kTipSeparation;
        if (!ok) continue;
        tips.segment<3>(3 * finger) = world;
        const auto path = MakeRepositionPath(settings_, x, tips);
        if (worker_check_->FingerPathClear(path, finger)) {
          found = true;
          break;
        }
      }
      if (!found) {
        tips.segment<3>(3 * finger) = x.segment<3>(3 * finger);
        reachable = surface_->SignedDistance(
                        rotation.conjugate() * (tips.segment<3>(3 * finger) -
                                                translation)) >= min_distance &&
                    worker_check_->FingerPathClear(
                        MakeRepositionPath(settings_, x, tips), finger);
      }
    }
    if (reachable && worker_check_->StalksClearOnSchedule(
                         MakeRepositionPath(settings_, x, tips)))
      samples.push_back(tips);
  }
  return samples;
}

std::vector<double> TrifingerSamplingC3::Costs(
    const std::vector<VectorXd>& tips, const VectorXd& x,
    const VectorXd& subgoal, double time) {
  const auto& progress = settings_.controller.progress_params;
  const bool position_phase =
      (x.segment<2>(13) - settings_.final.segment<2>(13)).norm() >=
      progress.cost_switching_threshold_distance;
  const auto type =
      position_phase ? progress.cost_type_position : progress.cost_type;
  std::vector<std::future<double>> jobs;
  for (size_t i = 0; i < tips.size(); ++i) {
    VectorXd state = x;
    state.head(9) = tips[i];
    jobs.push_back(std::async(std::launch::async, [&, i, state] {
      return evaluators_[i]->Cost(state, subgoal, time, type);
    }));
  }
  std::vector<double> costs;
  for (size_t i = 0; i < tips.size(); ++i) {
    double travel = 0;
    for (int finger = 0; finger < 3; ++finger)
      travel += (tips[i].segment<2>(3 * finger) - x.segment<2>(3 * finger)).norm();
    costs.push_back(jobs[i].get() + progress.travel_cost_per_meter * travel);
  }
  return costs;
}

TrifingerSamplingC3::Decision TrifingerSamplingC3::Decide(const Snapshot& snap) {
  const VectorXd& x = snap.x;
  const auto& sampling = settings_.controller.sampling_params;
  const auto& progress = settings_.controller.progress_params;
  const bool position_phase =
      (x.segment<2>(13) - settings_.final.segment<2>(13)).norm() >=
      progress.cost_switching_threshold_distance;
  const double hyst_c3_to_repos = position_phase
      ? progress.hyst_c3_to_repos_position : progress.hyst_c3_to_repos;
  const double hyst_c3_to_repos_frac = position_phase
      ? progress.hyst_c3_to_repos_frac_position : progress.hyst_c3_to_repos_frac;
  const double hyst_repos_to_repos = position_phase
      ? progress.hyst_repos_to_repos_position : progress.hyst_repos_to_repos;
  const double hyst_repos_to_repos_frac = position_phase
      ? progress.hyst_repos_to_repos_frac_position
      : progress.hyst_repos_to_repos_frac;
  const bool relative = progress.use_relative_hysteresis;

  Decision decision{snap.active, snap.keep_target, snap.target};
  // Candidates: current location, current target (repositioning), new samples.
  std::vector<VectorXd> candidates{x.head(9)};
  if (snap.keep_target) candidates.push_back(snap.target);
  const int first_new = candidates.size();
  for (auto& sample :
       NewSamples(snap, snap.active ? sampling.num_additional_samples_c3
                                 : sampling.num_additional_samples_repos))
    candidates.push_back(sample);
  if (static_cast<int>(candidates.size()) == first_new) return decision;
  const auto costs = Costs(candidates, x, snap.subgoal, snap.time);
  {
    std::lock_guard<std::mutex> lock(evaluation_mutex_);
    ++evaluation_.count;
    evaluation_.candidates = candidates;
    evaluation_.costs = costs;
    for (int i = first_new; i < static_cast<int>(candidates.size()); ++i)
      evaluation_.buffer.emplace_front(candidates[i], costs[i]);
    const auto limit = static_cast<size_t>(std::max(0, sampling.N_sample_buffer));
    while (evaluation_.buffer.size() > limit) evaluation_.buffer.pop_back();
  }
  const int best = std::min_element(costs.begin() + first_new, costs.end()) -
                   costs.begin();
  if (snap.active) {
    // C3 -> repositioning to a lower-cost sample, with hysteresis.
    const double current = costs[0];
    if ((!relative && current > costs[best] + hyst_c3_to_repos) ||
        (relative && current > costs[best] + hyst_c3_to_repos_frac * current)) {
      decision.request_reposition = true;
      decision.target = candidates[best];
    }
  } else if (!snap.keep_target) {
    decision.target = candidates[best];
  } else {
    // Repositioning -> a new sample only if it beats the current target by
    // the hysteresis.
    const double pursued = costs[1];
    if ((!relative && pursued > costs[best] + hyst_repos_to_repos) ||
        (relative && pursued > costs[best] + hyst_repos_to_repos_frac * pursued))
      decision.target = candidates[best];
  }
  return decision;
}

void TrifingerSamplingC3::Work() {
  while (true) {
    Snapshot snap;
    {
      std::unique_lock<std::mutex> lock(mutex_);
      wake_.wait(lock, [&] { return stop_ || pending_.has_value(); });
      if (stop_) return;
      snap = std::move(*pending_);
      pending_.reset();
    }
    Decision decision = Decide(snap);
    std::lock_guard<std::mutex> lock(mutex_);
    decision_ = std::move(decision);
  }
}

void TrifingerSamplingC3::Step(TrifingerLlmController& planner,
                               const VectorXd& x, const VectorXd& joint_positions,
                               double time) {
  DRAKE_THROW_UNLESS(x.size() == 31);
  subgoal_ = Lookahead(x);
  planner.SetSubgoal(subgoal_);
  const bool active = planner.active();
  if (active && !was_active_) have_target_ = false;  // the sample was reached
  was_active_ = active;
  const bool keep_target = !active && have_target_;

  std::optional<Decision> decision;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    decision.swap(decision_);
  }
  const auto still_clear = [&](const VectorXd& target) {
    return live_check_->Check(MakeRepositionPath(settings_, x, target),
                              x, joint_positions);
  };
  // Apply a decision only if it was made for the current mode and target.
  if (decision && decision->active == active &&
      decision->keep_target == keep_target &&
      (!keep_target || decision->compared_target.isApprox(target_, 1e-9)) &&
      decision->target) {
    if (active && decision->request_reposition) {
      planner.RequestReposition();
      target_ = *decision->target;
      have_target_ = target_needs_check_ = true;
    } else if (!active && still_clear(*decision->target)) {
      target_ = *decision->target;
      have_target_ = true;
      target_needs_check_ = false;
    }
  }
  if (!active && have_target_ && target_needs_check_) {
    have_target_ = still_clear(target_);
    target_needs_check_ = false;
  }
  // Rejected after a reposition timeout: choose another sample.
  if (!active && have_target_ && !planner.SetSample(target_))
    have_target_ = false;

  {
    std::lock_guard<std::mutex> lock(mutex_);
    pending_ = Snapshot{x, joint_positions, subgoal_, target_, time, active,
                        !active && have_target_};
  }
  wake_.notify_one();
}

}  // namespace dairlib::trifinger_llm
