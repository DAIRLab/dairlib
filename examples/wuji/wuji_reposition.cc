#include "examples/wuji/wuji_reposition.h"

#include <algorithm>
#include <atomic>
#include <csignal>
#include <mutex>
#include <optional>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <iostream>
#include <limits>
#include <bitset>
#include <map>
#include <random>
#include <set>

#include "lcm/lcm_trajectory.h"

#include "drake/common/sorted_pair.h"
#include "drake/geometry/collision_filter_declaration.h"
#include "drake/geometry/geometry_set.h"
#include "drake/multibody/inverse_kinematics/distance_constraint.h"
#include "drake/multibody/inverse_kinematics/inverse_kinematics.h"
#include "drake/multibody/inverse_kinematics/minimum_distance_lower_bound_constraint.h"
#include "drake/multibody/parsing/parser.h"
#include "drake/multibody/plant/multibody_plant.h"
#include "drake/solvers/ipopt_solver.h"
#include "drake/solvers/solve.h"
#include "drake/systems/framework/diagram_builder.h"

namespace dairlib::wuji {
namespace {
constexpr double kMaxDistance = .05;  // Pairs farther than this are clear.
// s per IK solve: successful projections take 10-300 ms; failing ones can
// run for seconds.
constexpr double kMaxSolve = .3;
// m: numerical tolerance on "no deeper into the cube" (IK and distance
// queries); the planner and its path check use the same value.
constexpr double kContactSlack = 1e-4;
// rad: the largest joint change between collision checks along a planned edge
// (CheckPath's default resolution).
constexpr double kEdgeResolution = .01;
// A constraint that never hands IPOPT a non-finite value or gradient. Drake's
// distance constraints can return NaN (e.g. jack capsules against the finger
// meshes); IPOPT then steps to a NaN posture, the next evaluation's
// SetPositions throws inside the solver, and that aborts the process. A
// non-finite input or output reads as violated by 1 m with a zero gradient,
// so the solve fails instead (the planner handles a failed solve).
class FiniteConstraint final : public drake::solvers::Constraint {
 public:
  explicit FiniteConstraint(std::shared_ptr<drake::solvers::Constraint> inner)
      : Constraint(inner->num_outputs(), inner->num_vars(), inner->lower_bound(),
                   inner->upper_bound()),
        inner_(std::move(inner)) {}

 private:
  double Violated(int i) const {
    return std::isfinite(lower_bound()[i]) ? lower_bound()[i] - 1 : upper_bound()[i] + 1;
  }
  void DoEval(const Eigen::Ref<const Eigen::VectorXd>& x,
              Eigen::VectorXd* y) const override {
    y->resize(num_outputs());
    if (x.allFinite()) inner_->Eval(x, y);
    for (int i = 0; i < num_outputs(); ++i)
      if (!x.allFinite() || !std::isfinite((*y)[i])) (*y)[i] = Violated(i);
  }
  void DoEval(const Eigen::Ref<const drake::AutoDiffVecXd>& x,
              drake::AutoDiffVecXd* y) const override {
    bool finite = true;
    for (int i = 0; i < x.size(); ++i)
      finite = finite && std::isfinite(x[i].value()) && x[i].derivatives().allFinite();
    if (finite) inner_->Eval(x, y);
    const int n = x.size() ? x[0].derivatives().size() : 0;
    if (!finite) y->resize(num_outputs());
    for (int i = 0; i < num_outputs(); ++i) {
      if (!finite || !std::isfinite((*y)[i].value())) {
        (*y)[i] = drake::AutoDiffXd(Violated(i), Eigen::VectorXd::Zero(n));
      } else if (!(*y)[i].derivatives().allFinite()) {
        (*y)[i].derivatives() = (*y)[i].derivatives().unaryExpr(
            [](double d) { return std::isfinite(d) ? d : 0.; });
      }
    }
  }
  void DoEval(const Eigen::Ref<const drake::VectorX<drake::symbolic::Variable>>&,
              drake::VectorX<drake::symbolic::Expression>*) const override {
    throw std::logic_error("FiniteConstraint: no symbolic evaluation");
  }
  std::shared_ptr<drake::solvers::Constraint> inner_;
};
// ik.AddDistanceConstraint(pair, lower, inf), never non-finite.
void AddFiniteDistanceConstraint(
    const drake::multibody::MultibodyPlant<double>* plant,
    drake::multibody::InverseKinematics* ik,
    const drake::SortedPair<drake::geometry::GeometryId>& pair, double lower) {
  ik->get_mutable_prog()->AddConstraint(
      std::make_shared<FiniteConstraint>(std::make_shared<drake::multibody::DistanceConstraint>(
          plant, pair, ik->get_mutable_context(), lower,
          std::numeric_limits<double>::infinity())),
      ik->q());
}
std::string Mm(const char* format, double meters) {
  char text[160];
  std::snprintf(text, sizeof(text), format, 1e3 * meters);
  return text;
}
double Clock() {
  return std::chrono::duration<double>(
             std::chrono::steady_clock::now().time_since_epoch())
      .count();
}
// Continues after a stop (SIGCONT; figure mode freezes with SIGSTOP). A
// plan interrupted by a freeze gets its whole budget again on resume.
std::atomic<int> g_continues{0};
void OnContinue(int) { g_continues.fetch_add(1, std::memory_order_relaxed); }
}  // namespace

void JointRepositionPlanner::StartBudget(double budget) {
  budget_ = budget;
  continues_ = g_continues.load();
  deadline_ = Clock() + budget;
}

double JointRepositionPlanner::Remaining() {
  const int continues = g_continues.load();
  if (continues != continues_) {
    continues_ = continues;
    deadline_ = Clock() + budget_;
  }
  return deadline_ - Clock();
}

JointRepositionPlanner::JointRepositionPlanner(const Settings& settings) {
  static std::once_flag continue_handler;
  std::call_once(continue_handler, [] {
    struct sigaction action {};
    action.sa_handler = OnContinue;
    action.sa_flags = SA_RESTART;
    sigemptyset(&action.sa_mask);
    sigaction(SIGCONT, &action, nullptr);
  });
  drake::systems::DiagramBuilder<double> builder;
  auto [plant, scene_graph] =
      drake::multibody::AddMultibodyPlantSceneGraph(&builder, 0.0);
  plant_ = &plant;
  scene_graph_ = &scene_graph;
  // The simulator's geometry: URDF link meshes and the cube.
  const auto hand = AddHand(plant_, scene_graph_, settings.hand, HandModelPath(settings.hand));
  // With the glove (SetGloveCovers), its skin pieces (make_glove_urdf.py,
  // compliant.json) are the covered links' surfaces against the object, as
  // in wuji_sim; they never touch the hand, so they leave the fingers' range
  // of motion alone.
  drake::geometry::GeometrySet skin;
  if (GloveCovers()) {
    const auto contact = Load<GloveContactPieces>("examples/wuji/urdf/wuji/meshes/" + settings.hand +
                                                  "/cover/compliant/compliant.json");
    for (const auto& [name, list] : contact.bodies)
      for (size_t k = 0; k < list.size(); ++k)
        skin.Add(plant_->RegisterCollisionGeometry(
            plant_->GetBodyByName(name, hand), drake::math::RigidTransformd(),
            drake::geometry::Convex(list[k].mesh), name + "_glove_" + std::to_string(k),
            drake::multibody::CoulombFriction<double>(1, 1)));
  }
  const auto cube = drake::multibody::Parser(plant_)
                        .AddModels(settings.sim.object_models.at(0))
                        .at(0);
  // The table scene's table: an obstacle for every hand link.
  std::optional<drake::geometry::GeometryId> table;
  if (settings.table)
    table = plant_->RegisterCollisionGeometry(
        plant_->world_body(),
        drake::math::RigidTransformd(Vector3d(0, 0, -kTableSize.z() / 2)),
        drake::geometry::Box(kTableSize), "reposition_table",
        drake::multibody::CoulombFriction<double>(1, 1));
  plant_->Finalize();
  for (const auto j : plant_->GetJointIndices(hand)) {
    const auto& joint = plant_->get_joint(j);
    if (joint.num_positions() == 1) hand_q_.push_back(joint.position_start());
  }
  DRAKE_THROW_UNLESS(hand_q_.size() == 20);
  for (const auto j : plant_->GetJointIndices(cube))
    if (plant_->get_joint(j).num_positions() == 7)
      cube_joint_ = &plant_->get_joint(j);
  DRAKE_THROW_UNLESS(cube_joint_ != nullptr);
  lower_ = plant_->GetPositionLowerLimits()(hand_q_);
  upper_ = plant_->GetPositionUpperLimits()(hand_q_);
  // The palm (and its mount) supports the cube: ignore that contact. The
  // non-thumb fingers' first links (proximal, proximal_abd) support it too:
  // those pairs are checked against floors per plan instead.
  drake::geometry::GeometrySet palm;
  for (const auto b : plant_->GetBodyIndices(hand)) {
    const auto& body = plant_->get_body(b);
    const auto& name = body.name();
    // The palm: the wrist (with its glove skin) and mount.
    if (FingerOfLink(name, settings.hand) < 0)
      palm.Add(plant_->GetCollisionGeometriesForBody(body));
    else
      for (const auto g : plant_->GetCollisionGeometriesForBody(body))
        finger_geometry_.push_back(g);
    const auto ends_with = [&](const std::string& suffix) {
      return name.size() >= suffix.size() &&
             name.compare(name.size() - suffix.size(), suffix.size(), suffix) == 0;
    };
    const bool first_link = FingerOfLink(name, settings.hand) > 0 &&
                            (ends_with("_proximal") || ends_with("_proximal_abd"));
    if (first_link)
      for (const auto g : plant_->GetCollisionGeometriesForBody(body)) support_links_.push_back(g);
  }
  drake::geometry::GeometrySet cube_set;
  for (const auto b : plant_->GetBodyIndices(cube))
    for (const auto g : plant_->GetCollisionGeometriesForBody(plant_->get_body(b))) {
      cube_geometry_.push_back(g);
      cube_set.Add(g);
    }
  scene_graph_->collision_filter_manager().Apply(
      drake::geometry::CollisionFilterDeclaration().ExcludeBetween(palm, cube_set));
  if (GloveCovers()) {
    drake::geometry::GeometrySet hand_geometry;
    for (const auto b : plant_->GetBodyIndices(hand))
      hand_geometry.Add(plant_->GetCollisionGeometriesForBody(plant_->get_body(b)));
    scene_graph_->collision_filter_manager().Apply(
        drake::geometry::CollisionFilterDeclaration().ExcludeBetween(skin, hand_geometry));
  }
  if (table)  // The cube rests on the table: ignore that pair.
    scene_graph_->collision_filter_manager().Apply(
        drake::geometry::CollisionFilterDeclaration().ExcludeBetween(
            drake::geometry::GeometrySet(*table), cube_set));
  diagram_ = builder.Build();
  root_ = diagram_->CreateDefaultContext();
  context_ = &plant_->GetMyMutableContextFromRoot(root_.get());
  // Structural overlaps: hand pairs closer than 1 mm at both the flat and the
  // initial posture (neighboring links of one finger). Exclude them.
  VectorXd away = VectorXd::Zero(7);
  away << 1, 0, 0, 0, 0, 0, 1;  // Cube far above the hand.
  SetCube(away);
  std::vector<std::pair<drake::geometry::GeometryId, drake::geometry::GeometryId>>
      structural;
  const auto close_pairs = [&](const VectorXd& q) {
    SetHand(q);
    const auto& query = scene_graph_->get_query_output_port()
                            .Eval<drake::geometry::QueryObject<double>>(
                                scene_graph_->GetMyContextFromRoot(*root_));
    std::vector<std::pair<drake::geometry::GeometryId, drake::geometry::GeometryId>>
        out;
    for (const auto& d : query.ComputeSignedDistancePairwiseClosestPoints(.001))
      if (d.distance < .001) out.emplace_back(d.id_A, d.id_B);
    return out;
  };
  const auto flat = close_pairs(settings.geometry.flat_q);
  const auto initial = close_pairs(settings.initial_q);
  for (const auto& pair : flat)
    for (const auto& other : initial)
      if ((pair.first == other.first && pair.second == other.second) ||
          (pair.first == other.second && pair.second == other.first))
        structural.push_back(pair);
  if (!structural.empty()) {
    drake::geometry::CollisionFilterDeclaration filter;
    for (const auto& [a, b] : structural)
      filter.ExcludeBetween(drake::geometry::GeometrySet(a),
                            drake::geometry::GeometrySet(b));
    // Filters on the context's geometry state (the context already exists).
    scene_graph_->collision_filter_manager(
                    &scene_graph_->GetMyMutableContextFromRoot(root_.get()))
        .Apply(filter);
  }
}

void JointRepositionPlanner::SetCube(const VectorXd& pose) {
  DRAKE_THROW_UNLESS(pose.size() == 7 && pose.allFinite());
  VectorXd q = pose;
  q.head<4>().normalize();
  cube_joint_->Unlock(context_);
  plant_->SetPositions(context_, plant_->GetBodyByName("cube").model_instance(), q);
  cube_joint_->Lock(context_);
}

void JointRepositionPlanner::SetHand(const VectorXd& q) {
  VectorXd all = plant_->GetPositions(*context_);
  for (int i = 0; i < 20; ++i) all[hand_q_[i]] = q[i];
  plant_->SetPositions(context_, all);
}

const drake::geometry::QueryObject<double>& JointRepositionPlanner::Query() {
  return scene_graph_->get_query_output_port()
      .Eval<drake::geometry::QueryObject<double>>(
          scene_graph_->GetMyContextFromRoot(*root_));
}

double JointRepositionPlanner::MinDistance(const VectorXd& q) {
  SetHand(q);
  double distance = kMaxDistance;
  for (const auto& d : Query().ComputeSignedDistancePairwiseClosestPoints(kMaxDistance))
    distance = std::min(distance, d.distance);
  return distance;
}

bool JointRepositionPlanner::Clear(const VectorXd& q, double bound) {
  // Only pairs within `bound` matter: a query bounded there lets the broad
  // phase skip the rest (several times faster than MinDistance's 5 cm).
  SetHand(q);
  const auto& query = Query();
  for (const auto& d : query.ComputeSignedDistancePairwiseClosestPoints(std::max(0., bound)))
    if (d.distance < bound - 1e-4) return false;
  for (const auto& floor : floors_)
    if (query.ComputeSignedDistancePairClosestPoints(floor.a, floor.b).distance <
        floor.floor)
      return false;
  return true;
}

std::vector<JointRepositionPlanner::Floor> JointRepositionPlanner::Near(
    const VectorXd& q, double bound) {
  SetHand(q);
  std::vector<Floor> out;
  for (const auto& d :
       Query().ComputeSignedDistancePairwiseClosestPoints(std::max(0., bound + 1e-4)))
    if (d.distance < bound) out.push_back({d.id_A, d.id_B, d.distance});
  return out;
}

drake::geometry::FilterId JointRepositionPlanner::Exclude(
    const std::vector<Floor>& pairs) {
  drake::geometry::CollisionFilterDeclaration filter;
  for (const auto& pair : pairs)
    filter.ExcludeBetween(drake::geometry::GeometrySet(pair.a),
                          drake::geometry::GeometrySet(pair.b));
  return scene_graph_
      ->collision_filter_manager(&scene_graph_->GetMyMutableContextFromRoot(root_.get()))
      .ApplyTransient(filter);
}

void JointRepositionPlanner::Release(drake::geometry::FilterId id) {
  scene_graph_
      ->collision_filter_manager(&scene_graph_->GetMyMutableContextFromRoot(root_.get()))
      .RemoveDeclaration(id);
}

bool JointRepositionPlanner::Project(const VectorXd& desired,
                                     const VectorXd& guess, double bound,
                                     VectorXd* q) {
  if (Remaining() < 0) return false;
  SetHand(guess);
  drake::multibody::InverseKinematics ik(*plant_, context_, true);
  auto* prog = ik.get_mutable_prog();
  prog->AddConstraint(
      std::make_shared<FiniteConstraint>(
          std::make_shared<drake::multibody::MinimumDistanceLowerBoundConstraint>(
              plant_, bound, ik.get_mutable_context(),
              drake::solvers::MinimumValuePenaltyFunction{}, .01)),
      ik.q());
  // Pairs out of the distance query (support contacts, pairs already close at
  // a path end) keep their own floors in the solve too, not just in Clear.
  for (const auto& floor : floors_)
    AddFiniteDistanceConstraint(plant_, &ik, drake::SortedPair<Id>(floor.a, floor.b),
                                floor.floor + 5e-5);
  const auto hand = ik.q()(hand_q_);
  prog->AddQuadraticErrorCost(Eigen::MatrixXd::Identity(20, 20), desired, hand);
  VectorXd initial = plant_->GetPositions(*context_);
  prog->SetInitialGuess(ik.q(), initial);
  const double tic = Clock();
  // IPOPT (no SNOPT here) can run to its iteration limit for seconds: cap
  // each solve (and at the remaining budget).
  prog->SetSolverOption(drake::solvers::IpoptSolver::id(), "max_cpu_time",
                        std::clamp(Remaining(), .05, kMaxSolve));
  const auto result = drake::solvers::Solve(*prog);
  if (std::getenv("WUJI_REPOSITION_DEBUG"))
    std::printf("  IK (bound %.1f mm): %s in %.0f ms\n", 1e3 * bound,
                result.is_success() ? "solved" : "not solved", 1e3 * (Clock() - tic));
  const VectorXd solution = result.GetSolution(ik.q())(hand_q_);
  if (!solution.allFinite()) return false;
  // Accept a solver "failure" whose solution nevertheless satisfies the bound.
  if (!result.is_success() && MinDistance(solution) < bound - 1e-4) return false;
  *q = solution.cwiseMax(lower_).cwiseMin(upper_);
  return Clear(*q, bound);
}

bool JointRepositionPlanner::SegmentClear(const VectorXd& a, const VectorXd& b,
                                          double bound) {
  const int checks =
      std::max(2, static_cast<int>(std::ceil((b - a).cwiseAbs().maxCoeff() / .01)) + 1);
  for (int k = 0; k < checks; ++k)
    if (!Clear(a + (b - a) * k / (checks - 1.), bound)) return false;
  return true;
}

bool JointRepositionPlanner::EdgeClear(const VectorXd& a, const VectorXd& b,
                                       double bound) {
  const int n =
      std::max(1, static_cast<int>(std::ceil((b - a).cwiseAbs().maxCoeff() / kEdgeResolution)));
  // b first (an extension is most often blocked at its end), then the
  // interior in bisection order (coarse to fine) for an early exit.
  if (!Clear(b, bound)) return false;
  // Each interior k in 1..n-1 once, grouped by its lowest set bit h.
  int top = 1;
  while (top * 2 < n) top *= 2;
  for (int h = top; h >= 1; h /= 2)
    for (int k = h; k < n; k += 2 * h)
      if (!Clear(a + (b - a) * (static_cast<double>(k) / n), bound)) return false;
  return true;
}

VectorXd JointRepositionPlanner::Retract(const VectorXd& from, double margin,
                                         std::vector<VectorXd>* knots) {
  const auto near = Near(from, margin);
  if (near.empty()) return from;
  VectorXd away;
  if (!Project(from, from, margin, &away)) return VectorXd();
  // The straight move out: pairs closer than margin at `from` are checked on
  // their own and may not get deeper (0.2 mm slack); all others keep margin.
  const auto id = Exclude(near);
  const size_t base = floors_.size();
  for (const auto& pair : near) floors_.push_back({pair.a, pair.b, pair.floor - 2e-4});
  const bool clear = SegmentClear(from, away, margin);
  floors_.resize(base);
  Release(id);
  if (!clear) return VectorXd();
  knots->push_back(away);
  return away;
}

JointRepositionPlanner::Clearance JointRepositionPlanner::ClearOfCube(
    const VectorXd& q, const VectorXd& previous_cube, const VectorXd& cube,
    double clearance, double budget) {
  DRAKE_THROW_UNLESS(q.size() == 20 && q.allFinite());
  using Pair = drake::SortedPair<Id>;
  constexpr double kFingerGap = .0005;  // m, finger pairs' floor
  constexpr double kSlack = 1e-4;       // m, verification tolerance
  StartBudget(budget);
  const VectorXd q0 = q.cwiseMax(lower_).cwiseMin(upper_);
  std::map<Pair, double> bounds;  // Pair -> lower bound on its distance.
  // The first links supporting the cube may stay as close as they were.
  SetCube(previous_cube);
  SetHand(q0);
  for (const auto link : support_links_)
    for (const auto c : cube_geometry_)
      bounds[Pair(link, c)] =
          std::min(clearance,
                   Query().ComputeSignedDistancePairClosestPoints(link, c).distance) -
          2e-4;
  for (const auto g : finger_geometry_)
    for (const auto c : cube_geometry_) bounds.emplace(Pair(g, c), clearance);
  SetCube(cube);
  const std::set<Id> cube_ids(cube_geometry_.begin(), cube_geometry_.end());
  const auto finger_pairs = [&](double within) {
    std::map<Pair, double> out;
    for (const auto& d : Query().ComputeSignedDistancePairwiseClosestPoints(within))
      if (!cube_ids.count(d.id_A) && !cube_ids.count(d.id_B))
        out[Pair(d.id_A, d.id_B)] = d.distance;
    return out;
  };
  const auto start_pairs = finger_pairs(kFingerGap);  // At q0 (SetHand above).
  const auto finger_floor = [&](const Pair& pair) {
    const auto it = start_pairs.find(pair);
    return std::min(kFingerGap, it == start_pairs.end() ? kFingerGap : it->second) - 2e-4;
  };
  const auto cube_distance = [&](const VectorXd& hand) {
    SetHand(hand);
    double distance = kMaxDistance;
    for (const auto g : finger_geometry_)
      for (const auto c : cube_geometry_)
        distance = std::min(
            distance, Query().ComputeSignedDistancePairClosestPoints(g, c).distance);
    return distance;
  };
  const bool debug = std::getenv("WUJI_REPOSITION_DEBUG") != nullptr;
  const auto name = [&](Id id) {
    return plant_->GetBodyFromFrameId(scene_graph_->model_inspector().GetFrameId(id))->name();
  };
  // The largest bound violation at `hand` (m; <= kSlack: clear), adding
  // constraints for finger pairs the IK did not see that got too close.
  const auto violation = [&](const VectorXd& hand) {
    SetHand(hand);
    double worst = -kMaxDistance;
    for (const auto& [pair, bound] : bounds) {
      const double d =
          Query().ComputeSignedDistancePairClosestPoints(pair.first(), pair.second()).distance;
      worst = std::max(worst, bound - d);
      if (debug && d < bound - kSlack)
        std::printf("  clear: %s - %s at %.2f mm (bound %.2f mm)\n", name(pair.first()).c_str(),
                    name(pair.second()).c_str(), 1e3 * d, 1e3 * bound);
    }
    for (const auto& [pair, distance] : finger_pairs(kFingerGap))
      if (!bounds.count(pair) && distance < finger_floor(pair) - kSlack) {
        bounds[pair] = finger_floor(pair);
        worst = std::max(worst, finger_floor(pair) - distance);
      }
    return worst;
  };
  Clearance best{q0, false, cube_distance(q0)};
  double best_violation = violation(q0);
  if (best_violation <= kSlack) return {q0, true, best.cube_distance};
  // From q0 only: the flat hand would drop the cube off the first links.
  VectorXd start = q0;
  for (int round = 0; round < 6 && Remaining() > 0; ++round) {
    SetHand(start);
    drake::multibody::InverseKinematics ik(*plant_, context_, true);
    auto* prog = ik.get_mutable_prog();
    for (const auto& [pair, bound] : bounds) AddFiniteDistanceConstraint(plant_, &ik, pair, bound);
    prog->AddQuadraticErrorCost(Eigen::MatrixXd::Identity(20, 20), q0, ik.q()(hand_q_));
    prog->SetInitialGuess(ik.q(), plant_->GetPositions(*context_));
    prog->SetSolverOption(drake::solvers::IpoptSolver::id(), "max_cpu_time",
                          std::clamp(Remaining(), .05, 1.));
    const double tic = Clock();
    const auto result = drake::solvers::Solve(*prog);
    const VectorXd solution = result.GetSolution(ik.q())(hand_q_);
    if (debug)
      std::printf("  clear round %d: IK %s in %.0f ms (%zu pairs)\n", round,
                  result.is_success() ? "solved" : "not solved", 1e3 * (Clock() - tic),
                  bounds.size());
    if (!solution.allFinite()) break;
    const VectorXd hand = solution.cwiseMax(lower_).cwiseMin(upper_);
    const double worst = violation(hand);
    if (worst < best_violation) {
      best_violation = worst;
      best = {hand, worst <= kSlack, cube_distance(hand)};
    }
    if (worst <= kSlack) break;
    start = hand;
  }
  return best;
}

namespace {
// Times a polyline (knots, consecutive duplicates allowed) from rest to rest
// and samples it every `sample` s. Parameterized by s = the cumulative
// largest joint change, every joint's speed is at most ds/dt and its
// acceleration along a segment at most |d2s/dt2|; so ds/dt <= speed,
// |d2s/dt2| <= acceleration, and at each corner ds/dt is low enough that the
// velocity change across it, |dq/ds jump| * ds/dt, is at most
// acceleration * sample (one sample's worth of acceleration).
void TimePath(const std::vector<VectorXd>& raw, const RepositionParams& p,
              std::vector<double>* times, std::vector<VectorXd>* q,
              std::vector<VectorXd>* v) {
  std::vector<VectorXd> knots{raw.front()};
  for (const auto& k : raw)
    if ((k - knots.back()).cwiseAbs().maxCoeff() > 1e-9) knots.push_back(k);
  const int n = knots.size();
  if (n < 2) return;
  std::vector<double> length(n - 1);
  std::vector<VectorXd> dir(n - 1);
  for (int i = 0; i + 1 < n; ++i) {
    length[i] = (knots[i + 1] - knots[i]).cwiseAbs().maxCoeff();
    dir[i] = (knots[i + 1] - knots[i]) / length[i];
  }
  std::vector<double> sd(n, p.speed);  // ds/dt at each knot
  sd.front() = sd.back() = 0;
  for (int i = 1; i + 1 < n; ++i) {
    const double jump = (dir[i] - dir[i - 1]).cwiseAbs().maxCoeff();
    if (jump > 1e-12) sd[i] = std::min(sd[i], p.acceleration * p.sample / jump);
  }
  for (int i = 0; i + 1 < n; ++i)
    sd[i + 1] = std::min(sd[i + 1], std::sqrt(sd[i] * sd[i] + 2 * p.acceleration * length[i]));
  for (int i = n - 1; i > 0; --i)
    sd[i - 1] = std::min(sd[i - 1], std::sqrt(sd[i] * sd[i] + 2 * p.acceleration * length[i - 1]));
  // A segment: accelerate, cruise at `speed`, decelerate (each part possibly
  // empty) between its end speeds.
  struct Part {
    double t0, s0, v0, acc, duration;
    int segment;
  };
  std::vector<Part> parts;
  double t = 0;
  for (int i = 0; i + 1 < n; ++i) {
    const double a = p.acceleration, L = length[i], v0 = sd[i], v1 = sd[i + 1];
    double peak = std::sqrt((2 * a * L + v0 * v0 + v1 * v1) / 2);
    peak = std::max({std::min(peak, p.speed), v0, v1});
    const double up = (peak - v0) / a, down = (peak - v1) / a;
    const double cruise =
        std::max(0., (L - (peak * peak - v0 * v0) / (2 * a) - (peak * peak - v1 * v1) / (2 * a)) / peak);
    double s0 = 0;
    for (const auto& [acc, duration] : std::vector<std::pair<double, double>>{
             {a, up}, {0., cruise}, {-a, down}}) {
      if (duration <= 0) continue;
      const double vstart = acc > 0 ? v0 : peak;
      parts.push_back({t, s0, vstart, acc, duration, i});
      s0 += vstart * duration + .5 * acc * duration * duration;
      t += duration;
    }
  }
  const double total = t;
  const int samples = std::max(1, static_cast<int>(std::ceil(total / p.sample)));
  size_t k = 0;
  for (int j = 0; j <= samples; ++j) {
    const double now = total * j / samples;
    while (k + 1 < parts.size() && now > parts[k].t0 + parts[k].duration) ++k;
    const auto& part = parts[k];
    const double tau = std::clamp(now - part.t0, 0., part.duration);
    const double s = std::min(length[part.segment],
                              part.s0 + part.v0 * tau + .5 * part.acc * tau * tau);
    const double speed = std::max(0., part.v0 + part.acc * tau);
    times->push_back(now);
    q->push_back(knots[part.segment] + dir[part.segment] * s);
    v->push_back(j == samples ? VectorXd::Zero(20) : VectorXd(dir[part.segment] * speed));
  }
  q->back() = knots.back();
}
}  // namespace

JointRepositionPlanner::Path JointRepositionPlanner::Plan(
    const VectorXd& start, const VectorXd& request, const VectorXd& cube_pose,
    const RepositionParams& params) {
  DRAKE_THROW_UNLESS(start.size() == 20 && request.size() == 20 &&
                     start.allFinite() && request.allFinite());
  Path path;
  StartBudget(params.budget);
  SetCube(cube_pose);
  const VectorXd q0 = start.cwiseMax(lower_).cwiseMin(upper_);
  // Support contacts (first links on the cube): out of the distance query for
  // this plan, each kept from getting deeper than at the start
  // (0.1 mm slack) or than `clearance`, the target included.
  floors_.clear();
  SetHand(q0);
  {
    const auto& query = Query();
    for (const auto link : support_links_)
      for (const auto cube : cube_geometry_) {
        const double d = query.ComputeSignedDistancePairClosestPoints(link, cube).distance;
        floors_.push_back({link, cube, std::min(d, params.clearance) - kContactSlack});
      }
  }
  const auto support_id = Exclude(floors_);
  struct Restore {
    JointRepositionPlanner* self;
    drake::geometry::FilterId id;
    ~Restore() { self->Release(id); self->floors_.clear(); }
  } restore{this, support_id};
  // The target: the closest posture to the request with `clearance` from
  // everything; support contacts (first links holding the object up) may
  // stay as deep as they are now, no deeper (the LLM may ask for a first
  // link inside the cube; one under a resting object can not move away).
  VectorXd goal;
  const VectorXd clamped = request.cwiseMax(lower_).cwiseMin(upper_);
  if (Clear(clamped, params.clearance)) {
    goal = clamped;
  } else if (!Project(clamped, clamped, params.clearance, &goal) &&
             !Project(clamped, q0, params.clearance, &goal)) {
    // As a finger blocked on the way: the fewest fingers kept at their
    // measured joints that leave the rest of the request clear.
    for (int keep = 1; keep < 31 && goal.size() == 0; ++keep) {
      if (std::bitset<5>(keep).count() > 2) continue;  // One or two fingers.
      VectorXd q = clamped;
      for (int f = 0; f < 5; ++f)
        if (keep & (1 << f)) q.segment<4>(4 * f) = q0.segment<4>(4 * f);
      if (Clear(q, params.clearance)) {
        goal = q;
        std::printf("Reposition: request not clearable; fingers %s stay at their measured joints\n",
                    std::bitset<5>(keep).to_string().c_str());
      }
    }
  }
  if (goal.size() == 0) {
    path.error = "no collision-free posture near the requested joints";
    if (std::getenv("WUJI_REPOSITION_DEBUG"))
      for (const auto& pair : Near(clamped, params.clearance))
        std::printf("  request: %s - %s at %.2f mm\n",
                    plant_->GetBodyFromFrameId(scene_graph_->model_inspector().GetFrameId(pair.a))->name().c_str(),
                    plant_->GetBodyFromFrameId(scene_graph_->model_inspector().GetFrameId(pair.b))->name().c_str(),
                    1e3 * pair.floor);
    return path;
  }
  std::string error;
  // The best partial plan (most fingers reaching the target; the others stay
  // at their retracted start), used if no full plan is found.
  std::vector<VectorXd> partial_knots;
  int partial_moved = 0;
  for (const double margin : {params.margin, params.margin / 2}) {
    // 1. retract (best effort: a start that cannot get `margin` clear moves
    // on from where it is; the margin is not a start requirement).
    std::vector<VectorXd> retract{q0};
    VectorXd out = Retract(q0, margin, &retract);
    if (out.size() == 0) out = q0;
    // 3. approach (planned backwards: retract from the goal; best effort
    // too: the target only has to meet `clearance`).
    std::vector<VectorXd> approach{goal};
    VectorXd in = Retract(goal, margin, &approach);
    if (in.size() == 0) in = goal;
    std::reverse(approach.begin(), approach.end());
    // Pairs still closer than `margin` at either end of the transfer (an end
    // that could not back off): out of the margin query for the transfer,
    // each kept from getting deeper than at its closer end (0.2 mm slack).
    std::vector<Floor> tight;
    {
      std::set<drake::SortedPair<Id>> seen;
      for (const VectorXd* end : {&out, &in})
        for (const auto& pair : Near(*end, margin))
          if (seen.insert(drake::SortedPair<Id>(pair.a, pair.b)).second) tight.push_back(pair);
      for (const VectorXd* end : {&out, &in}) {
        SetHand(*end);
        const auto& query = Query();
        for (auto& pair : tight)
          pair.floor = std::min(
              pair.floor, query.ComputeSignedDistancePairClosestPoints(pair.a, pair.b).distance);
      }
      for (auto& pair : tight) pair.floor -= 2e-4;
    }
    const size_t base = floors_.size();
    struct Untighten {
      JointRepositionPlanner* self;
      std::optional<drake::geometry::FilterId> id;
      size_t base;
      ~Untighten() {
        if (id) self->Release(*id);
        self->floors_.resize(base);
      }
    } untighten{this, std::nullopt, base};
    if (!tight.empty()) {
      untighten.id = Exclude(tight);
      floors_.insert(floors_.end(), tight.begin(), tight.end());
    }
    // 2. transfer keeping margin: RRT-Connect (with shortcutting); the full
    // margin gets half the remaining budget, margin / 2 the rest.
    std::vector<VectorXd> transfer{out};
    const bool last = margin < params.margin;
    const double reserve = last ? 0. : Remaining() / 2;
    std::vector<VectorXd> partial{out};
    int moved = 0;
    const bool straight = Remaining() > 0 && EdgeClear(out, in, margin);  // All fingers together.
    if (straight) transfer.push_back(in);
    const bool found =
        straight ||
        FingerByFinger(out, in, margin, params.step, Remaining() - .6 * (Remaining() - reserve),
                       &transfer, &partial, &moved) ||
        Rrt(out, in, margin, params.step, reserve, &transfer, &error);
    if (!found && std::bitset<5>(moved).count() > std::bitset<5>(partial_moved).count()) {
      partial_moved = moved;
      VectorXd end = out;
      for (int f = 0; f < 5; ++f)
        if (moved & (1 << f)) end.segment<4>(4 * f) = goal.segment<4>(4 * f);
      partial_knots = retract;
      partial_knots.insert(partial_knots.end(), partial.begin() + 1, partial.end());
      partial_knots.push_back(end);  // Straight into the moved fingers' targets.
    }
    if (!found) {
      if (Remaining() < 0) break;
      continue;
    }
    std::vector<VectorXd> knots = retract;
    knots.insert(knots.end(), transfer.begin(), transfer.end());
    knots.insert(knots.end(), approach.begin(), approach.end());
    std::vector<double> times;
    std::vector<VectorXd> q, v;
    TimePath(knots, params, &times, &q, &v);
    if (times.size() < 2) {  // Already there.
      times = {0., params.sample};
      q = {q0, q0};
      v = {VectorXd::Zero(20), VectorXd::Zero(20)};
    }
    path.times = Eigen::Map<VectorXd>(times.data(), times.size());
    path.q.resize(20, q.size());
    path.v.resize(20, v.size());
    for (size_t k = 0; k < q.size(); ++k) {
      path.q.col(k) = q[k];
      path.v.col(k) = v[k];
    }
    return path;  // Verified by the caller (CheckPath) once filters are off.
  }
  if (!partial_knots.empty()) {
    // As fingers blocked on the way: the fingers with a path move, the others
    // stay (retracted) where they are.
    int stuck = 0;
    for (int f = 0; f < 5; ++f)
      if (!(partial_moved & (1 << f)) &&
          (goal.segment<4>(4 * f) - q0.segment<4>(4 * f)).cwiseAbs().maxCoeff() > 1e-9)
        stuck |= 1 << f;
    std::printf("Reposition: no full path (%s); moving the other fingers, fingers %s stay\n",
                error.c_str(), std::bitset<5>(stuck).to_string().c_str());
    std::vector<double> times;
    std::vector<VectorXd> q, v;
    TimePath(partial_knots, params, &times, &q, &v);
    if (times.size() >= 2) {
      path.times = Eigen::Map<VectorXd>(times.data(), times.size());
      path.q.resize(20, q.size());
      path.v.resize(20, v.size());
      for (size_t k = 0; k < q.size(); ++k) {
        path.q.col(k) = q[k];
        path.v.col(k) = v[k];
      }
      return path;
    }
  }
  path.error = Remaining() < 0 && error.find("budget") == std::string::npos
                   ? "planning exceeded its time budget (" + error + ")"
                   : error;
  return path;
}

std::string JointRepositionPlanner::CheckPath(const Path& path,
                                              const VectorXd& cube_pose,
                                              double resolution, std::string* warning) {
  // Only the final posture can reject: a finger link may not end inside the
  // cube (deeper than it started, if it started in contact). Dips along the
  // way (the planner's floors, the time sampling) are reported, not rejected.
  SetCube(cube_pose);
  SetHand(path.q.col(0));
  std::vector<std::pair<Id, Id>> pairs;
  std::vector<double> bound;
  {
    const auto& query = Query();
    for (const auto link : finger_geometry_)
      for (const auto cube : cube_geometry_) {
        pairs.push_back({link, cube});
        bound.push_back(std::min(
            0., query.ComputeSignedDistancePairClosestPoints(link, cube).distance) -
            kContactSlack);
      }
  }
  const auto& inspector = Query().inspector();
  const auto name = [&](size_t p) {
    return plant_->GetBodyFromFrameId(inspector.GetFrameId(pairs[p].first))->name();
  };
  // The final posture.
  SetHand(path.q.col(path.q.cols() - 1));
  {
    const auto& query = Query();
    for (size_t p = 0; p < pairs.size(); ++p) {
      const double d =
          query.ComputeSignedDistancePairClosestPoints(pairs[p].first, pairs[p].second).distance;
      if (d < bound[p])
        return "the final posture penetrates the cube: " + name(p) + Mm(" %.2f mm deep", -d) +
               Mm(" (allowed %.2f mm)", -bound[p]);
    }
  }
  if (warning == nullptr) return "";
  // The deepest dip along the path, beyond what each pair started with.
  double worst = 0;
  for (int k = 0; k + 1 < path.q.cols(); ++k) {
    const VectorXd a = path.q.col(k), b = path.q.col(k + 1);
    const int n = std::max(
        1, static_cast<int>(std::ceil((b - a).cwiseAbs().maxCoeff() / resolution)));
    for (int i = 1; i <= n; ++i) {
      SetHand(a + (b - a) * (static_cast<double>(i) / n));
      const auto& query = Query();
      for (size_t p = 0; p < pairs.size(); ++p) {
        const double d =
            query.ComputeSignedDistancePairClosestPoints(pairs[p].first, pairs[p].second)
                .distance;
        if (bound[p] - d > worst) {
          worst = bound[p] - d;
          *warning = "the path dips " + Mm("%.2f mm", -d) + " into the cube (" + name(p) +
                     Mm(", allowed %.2f mm)", -bound[p]) + " at " +
                     std::to_string(static_cast<int>(100 * path.times[k] /
                                                     path.times[path.times.size() - 1])) +
                     "% of the path";
        }
      }
    }
  }
  return "";
}

bool JointRepositionPlanner::Rrt(const VectorXd& a, const VectorXd& b, double margin,
                                 double step, double reserve,
                                 std::vector<VectorXd>* knots, std::string* error,
                                 int fingers) {
  const bool debug = std::getenv("WUJI_REPOSITION_DEBUG") != nullptr;
  const double tic = Clock();
  if (Remaining() < reserve) {
    *error = "planning exceeded its time budget";
    return false;
  }
  if (!Clear(a, margin) || !Clear(b, margin)) {
    *error = Mm(Clear(a, margin) ? "the retracted target is not %.1f mm clear"
                                 : "the retracted start is not %.1f mm clear",
                margin);
    return false;
  }
  std::vector<VectorXd> path;
  if (EdgeClear(a, b, margin)) {
    path = {a, b};
  } else {
    // RRT-Connect (Kuffner & LaValle 2000) in joint space: two trees, from a
    // and from b; each round one grows a step toward a random posture (the
    // other's root 10% of the time) and the other greedily connects to the
    // new node. Distances are the largest joint change.
    struct Tree {
      std::vector<VectorXd> q;
      std::vector<int> parent;
    };
    Tree from_a{{a}, {-1}}, from_b{{b}, {-1}};
    std::mt19937 random(0);  // deterministic per request
    std::uniform_real_distribution<double> unit(0, 1);
    const auto nearest = [](const Tree& tree, const VectorXd& q) {
      int best = 0;
      double best_distance = std::numeric_limits<double>::infinity();
      for (size_t i = 0; i < tree.q.size(); ++i) {
        const double d = (tree.q[i] - q).cwiseAbs().maxCoeff();
        if (d < best_distance) best_distance = d, best = i;
      }
      return best;
    };
    // One step from node n toward q (at most `step` per joint): the new
    // node's index, or -1 when the edge is blocked.
    const auto advance = [&](Tree* tree, int n, const VectorXd& q, bool* reached) {
      const VectorXd from = tree->q[n];
      const double d = (q - from).cwiseAbs().maxCoeff();
      *reached = d <= step;
      const VectorXd to = *reached ? q : VectorXd(from + (q - from) * (step / d));
      if (!EdgeClear(from, to, margin)) return -1;
      tree->q.push_back(to);
      tree->parent.push_back(n);
      return static_cast<int>(tree->q.size()) - 1;
    };
    Tree* grow = &from_a;
    Tree* other = &from_b;
    int rounds = 0;
    while (path.empty()) {
      if (Remaining() < reserve) {
        *error = Mm("no path keeping %.1f mm clearance found within the time budget", margin) +
                 " (" + std::to_string(rounds) + " RRT rounds, " +
                 std::to_string(from_a.q.size() + from_b.q.size()) + " nodes)";
        return false;
      }
      ++rounds;
      VectorXd sample = other->q[0];
      if (unit(random) > .1)  // One finger's plan samples only its joints.
        for (int i = 0; i < 20; ++i)
          if (fingers & (1 << (i / 4)))
            sample[i] = lower_[i] + (upper_[i] - lower_[i]) * unit(random);
      bool reached = false;
      const int added = advance(grow, nearest(*grow, sample), sample, &reached);
      if (added >= 0) {
        const VectorXd target = grow->q[added];
        int n = nearest(*other, target);
        for (;;) {
          const int next = advance(other, n, target, &reached);
          if (next < 0) break;
          n = next;
          if (!reached) continue;
          // Joined: a's root ... meeting posture ... b's root.
          const auto trace = [](const Tree& tree, int i) {
            std::vector<VectorXd> out;
            for (; i >= 0; i = tree.parent[i]) out.push_back(tree.q[i]);
            return out;
          };
          const bool grow_is_a = grow == &from_a;
          auto half_a = trace(from_a, grow_is_a ? added : n);
          const auto half_b = trace(from_b, grow_is_a ? n : added);
          std::reverse(half_a.begin(), half_a.end());
          path = half_a;
          path.insert(path.end(), half_b.begin() + 1, half_b.end());
          break;
        }
      }
      std::swap(grow, other);
    }
    const size_t raw = path.size();
    if (fingers == 31) Shortcut(margin, &path);  // FingerByFinger shortcuts its whole path.
    if (debug)
      std::printf("  RRT (%.1f mm): %d rounds, %zu nodes, %zu knots -> %zu shortcut, %.0f ms\n",
                  1e3 * margin, rounds, from_a.q.size() + from_b.q.size(), raw, path.size(),
                  1e3 * (Clock() - tic));
  }
  knots->insert(knots->end(), path.begin() + 1, path.end());
  return true;
}

void JointRepositionPlanner::Shortcut(double margin, std::vector<VectorXd>* path) {
  // Replace the stretch between two random knots by the straight edge when it
  // keeps the margin.
  std::mt19937 random(0);
  for (int i = 0; i < 200 && path->size() > 2 && Remaining() > 0; ++i) {
    const int first = std::uniform_int_distribution<int>(0, path->size() - 3)(random);
    const int last = std::uniform_int_distribution<int>(first + 2, path->size() - 1)(random);
    if (EdgeClear((*path)[first], (*path)[last], margin))
      path->erase(path->begin() + first + 1, path->begin() + last);
  }
}

bool JointRepositionPlanner::FingerByFinger(const VectorXd& a, const VectorXd& b,
                                            double margin, double step, double reserve,
                                            std::vector<VectorXd>* knots,
                                            std::vector<VectorXd>* partial, int* partial_set) {
  // The fingers are nearly independent: move them a few at a time (a 4-joint
  // RRT-Connect per finger, the others held). Breadth-first search over
  // which fingers have reached the target (each composite posture: moved
  // fingers at b, the rest at a); every move is tried once. Single fingers
  // first; if they can not finish, two adjacent fingers moving together
  // (8 joints) as well. Much faster than the 20-joint search when a finger
  // is boxed in by the object.
  int moving = 0;
  for (int f = 0; f < 5; ++f)
    if ((b.segment<4>(4 * f) - a.segment<4>(4 * f)).cwiseAbs().maxCoeff() > 1e-9)
      moving |= 1 << f;
  if (moving == 0) return true;
  const bool debug = std::getenv("WUJI_REPOSITION_DEBUG") != nullptr;
  const auto composite = [&](int moved) {
    VectorXd q = a;
    for (int f = 0; f < 5; ++f)
      if (moved & (1 << f)) q.segment<4>(4 * f) = b.segment<4>(4 * f);
    return q;
  };
  std::vector<int> units;  // Finger bit sets moved in one plan.
  for (int f = 0; f < 5; ++f)
    if (moving & (1 << f)) units.push_back(1 << f);
  const size_t singles = units.size();
  for (int f = 0; f + 1 < 5; ++f)
    if ((moving & (3 << f)) == (3 << f)) units.push_back(3 << f);
  std::map<int, int> parent;                     // moved set -> previous set
  std::map<int, std::vector<VectorXd>> segment;  // moved set -> knots into it
  std::set<std::pair<int, int>> tried;           // (moved set, unit)
  bool out_of_time = false;
  for (const size_t limit : {singles, units.size()}) {
    if (limit == singles && parent.empty()) parent[0] = -1;
    std::vector<int> frontier;
    for (const auto& [set, _] : parent) frontier.push_back(set);
    while (!frontier.empty() && !parent.count(moving) && !out_of_time) {
      std::vector<int> next;
      for (const int set : frontier) {
        if (out_of_time) break;
        const VectorXd from = composite(set);
        for (size_t u = 0; u < limit && !parent.count(moving); ++u) {
          const int unit = units[u];
          if ((set & unit) || parent.count(set | unit) || !tried.insert({set, unit}).second)
            continue;
          if (Remaining() < reserve) {
            out_of_time = true;
            break;
          }
          const VectorXd to = composite(set | unit);
          if (!Clear(to, margin)) continue;
          std::vector<VectorXd> path{from};
          std::string error;
          // At most 0.5 s per finger moved.
          const double cap = std::max(reserve, Remaining() - .5 * std::bitset<5>(unit).count());
          if (!Rrt(from, to, margin, step, cap, &path, &error, unit)) {
            if (debug)
              std::printf("  fingers %s after %s: %s\n", std::bitset<5>(unit).to_string().c_str(),
                          std::bitset<5>(set).to_string().c_str(), error.c_str());
            continue;
          }
          parent[set | unit] = set;
          segment[set | unit] = std::vector<VectorXd>(path.begin() + 1, path.end());
          next.push_back(set | unit);
        }
      }
      frontier = next;
    }
    if (parent.count(moving) || out_of_time) break;
  }
  const auto trace = [&](int last) {
    std::vector<int> chain;
    for (int set = last; set != 0; set = parent[set]) chain.push_back(set);
    std::vector<VectorXd> path{a};
    for (auto it = chain.rbegin(); it != chain.rend(); ++it)
      path.insert(path.end(), segment[*it].begin(), segment[*it].end());
    return std::make_pair(path, chain.size());
  };
  if (!parent.count(moving)) {
    int best = 0;  // The reached set with the most fingers.
    for (const auto& [set, _] : parent)
      if (std::bitset<5>(set).count() > std::bitset<5>(best).count()) best = set;
    if (partial != nullptr && best != 0) {
      auto [path, moves] = trace(best);
      Shortcut(margin, &path);
      *partial = path;
      *partial_set = best;
    }
    return false;
  }
  auto [path, moves] = trace(moving);
  Shortcut(margin, &path);
  if (debug) std::printf("  finger by finger: %zu moves, %zu knots\n", moves, path.size());
  knots->insert(knots->end(), path.begin() + 1, path.end());
  return true;
}

lcmt_timestamped_saved_traj JointPathMessage(const VectorXd& times,
                                             const MatrixXd& q, double stamp,
                                             const MatrixXd& velocities) {
  DRAKE_THROW_UNLESS(q.rows() == 20 && q.cols() == times.size() && times.size() >= 2);
  MatrixXd v = velocities;
  if (v.size() == 0) {
    v = MatrixXd::Zero(20, q.cols());
    for (int k = 0; k + 1 < q.cols(); ++k)
      v.col(k) = (q.col(k + 1) - q.col(k)) / (times[k + 1] - times[k]);
  }
  DRAKE_THROW_UNLESS(v.rows() == 20 && v.cols() == q.cols());
  LcmTrajectory saved({}, {}, "", "", false);
  for (const auto& [name, data] :
       std::vector<std::pair<std::string, MatrixXd>>{{"joint_position_target", q},
                                                     {"joint_velocity_target", v}}) {
    LcmTrajectory::Trajectory block;
    block.traj_name = name;
    block.datatypes = std::vector<std::string>(20, "double");
    block.time_vector = times;
    block.datapoints = data;
    saved.AddTrajectory(name, block);
  }
  lcmt_timestamped_saved_traj out{};
  out.utime = std::llround(stamp * 1e6);
  out.saved_traj = saved.GenerateLcmObject();
  return out;
}

JointRepositioner::JointRepositioner(const Settings& settings,
                                     const RepositionParams& params)
    : planner_(settings), params_(params) {
  if (settings.object == "rod")
    rod_support_height_ = settings.table ? 0. : settings.geometry.palm_top;
}

void JointRepositioner::Hold(const VectorXd& q, double time) {
  moving_ = ready_ = false;
  reference_ = JointPathMessage(Eigen::Vector2d(time, time + .05),
                                q.replicate(1, 2), time);
}

void JointRepositioner::Reset(const VectorXd& q, double time) {
  target_.resize(0);
  aborted_ = pending_ = false;
  ++generation_;  // a plan still running is discarded when it finishes
  Hold(q, time);
}

void JointRepositioner::Restart(const VectorXd& q, double time) {
  if (!aborted_) target_.resize(0);
  pending_ = false;
  ++generation_;
  Hold(q, time);
}

void JointRepositioner::Reject(const std::string& reason, const VectorXd& q,
                               double time) {
  std::cout << reason << "; requesting a new LLM proposal" << std::endl;
  pending_ = false;
  rejected_ = target_;
  aborted_ = true;
  ++generation_;
  Hold(q, time);
}

namespace {
// The path's position and velocity at `t` s from its start (linear between
// samples).
void Sample(const JointRepositionPlanner::Path& path, double t, VectorXd* q,
            VectorXd* v) {
  const auto& times = path.times;
  const int n = times.size();
  int k = std::upper_bound(times.data(), times.data() + n, t) - times.data();
  k = std::clamp(k, 1, n - 1);
  const double w = std::clamp((t - times[k - 1]) / (times[k] - times[k - 1]), 0., 1.);
  *q = path.q.col(k - 1) + w * (path.q.col(k) - path.q.col(k - 1));
  *v = path.v.col(k - 1) + w * (path.v.col(k) - path.v.col(k - 1));
}
}  // namespace

void JointRepositioner::Update(const VectorXd& target, const VectorXd& state,
                               double time) {
  DRAKE_THROW_UNLESS(target.size() == 20 && state.size() == 53);
  const VectorXd q = state.head(20), v = state.segment(27, 20);
  const VectorXd cube = state.segment(20, 7);
  if (reference_.saved_traj.num_trajectories == 0) Hold(q, time);
  if (target.isZero(1e-8)) {
    if (target_.size()) Reset(q, time);
    return;
  }
  // 1. A new request (different joints from the current one).
  const bool same = target_.size() == 20 && (target - target_).cwiseAbs().maxCoeff() < 1e-6;
  if (!same) {
    const bool rejected =
        rejected_.size() == 20 && (target - rejected_).cwiseAbs().maxCoeff() < 1e-6;
    if (rejected) return;  // Still the rejected proposal: hold, stay aborted.
    target_ = target;
    ++generation_;  // any plan still running is for an older request
    pending_ = true;
    if (aborted_) {
      // Report one update unaborted first: the query asks again on each new
      // abort, so a rejection right after the previous one must read as new.
      aborted_ = false;
      return;
    }
  }
  // 2. A finished plan: publish the whole path once, timed from now.
  if (planning_ &&
      plan_.wait_for(std::chrono::seconds(0)) == std::future_status::ready) {
    planning_ = false;
    auto path = plan_.get();
    if (plan_generation_ == generation_ && !aborted_) {
      if (!path.error.empty()) {
        // Save the case for test/wuji_reposition_test <file>.
        const std::string file = "/tmp/wuji_reposition_rejected.txt";
        if (std::FILE* out = std::fopen(file.c_str(), "w")) {
          for (const VectorXd* x : {&plan_start_, &target_, &plan_cube_})
            for (int i = 0; i < x->size(); ++i) std::fprintf(out, "%.17g ", (*x)[i]);
          std::fprintf(out, "\n");
          std::fclose(out);
          path.error += " [case saved to " + file + "]";
        }
        Reject("Reposition rejected: " + path.error, q, time);
        return;
      }
      path_ = std::move(path);
      start_ = time;
      reference_ = JointPathMessage(path_.times.array() + start_, path_.q, start_, path_.v);
      moving_ = true;
      ready_ = false;
      settled_since_ = -1;
      Eigen::Index joint;
      const double moved =
          (path_.q.col(path_.q.cols() - 1) - target_).cwiseAbs().maxCoeff(&joint);
      std::printf("Reposition: %.2f s path to the requested joints (fastest joint "
                  "%.2f rad/s; planned target %.3f rad from the request, joint %ld)\n",
                  path_.times[path_.times.size() - 1], path_.v.cwiseAbs().maxCoeff(),
                  moved, static_cast<long>(joint));
    }
  }
  if (!pending_ && !planning_ && !moving_) return;
  // 3. A rod can slide along its axis or roll and still be supported. Only
  // treat it as fallen once the entire rod is below the palm or table top.
  const Eigen::Quaterniond orientation(cube[0], cube[1], cube[2], cube[3]);
  if (rod_support_height_) {
    const double rod_top = cube[6] +
        SupportDepth("rod", orientation.normalized().toRotationMatrix());
    if (rod_top < *rod_support_height_ - .001) {
      Reject("Reposition aborted: rod fell below its support", q, time);
      return;
    }
  } else if (!ready_ || pending_) {
    if (pending_ && !planning_) {
      initial_cube_position_ = cube.tail<3>();
      initial_cube_orientation_ = orientation;
    }
    const double cube_shift = (cube.tail<3>() - initial_cube_position_).norm();
    const double cube_turn = initial_cube_orientation_.angularDistance(orientation);
    if (cube_shift > params_.cube_position_limit ||
        cube_turn > params_.cube_angle_limit) {
      char reason[160];
      std::snprintf(reason, sizeof(reason),
                    "Reposition aborted: cube moved %.1f mm and turned %.1f deg",
                    1000 * cube_shift, 180 * cube_turn / M_PI);
      Reject(reason, q, time);
      return;
    }
  }
  if (ready_ && !pending_) return;  // Hold the path's end until C3 starts.
  // 4. Plan the whole reposition once, off the control loop, holding still.
  if (pending_ && !planning_) {
    pending_ = false;
    planning_ = true;
    plan_generation_ = generation_;
    Hold(q, time);
    plan_start_ = q;
    plan_cube_ = cube;
    plan_ = std::async(std::launch::async, [this, q, request = target_, cube] {
      auto path = planner_.Plan(q, request, cube, params_);
      if (path.error.empty()) {
        std::string dip;
        path.error = planner_.CheckPath(path, cube, .01, &dip);
        if (path.error.empty() && !dip.empty())
          std::printf("Reposition: %s (not rejected: the final posture is clear)\n", dip.c_str());
      }
      return path;
    });
    return;
  }
  if (planning_ || pending_) return;  // Holding while the plan runs.
  // 5. Playing: done once the path has ended and the hand is at the target or
  // at rest (wherever a finger is blocked), or stall_timeout after its end.
  const double total = path_.times[path_.times.size() - 1];
  const double s = time - start_;
  const bool resting = v.cwiseAbs().maxCoeff() < params_.settled_velocity;
  if (!resting) {
    settled_since_ = -1;
  } else if (settled_since_ < 0) {
    settled_since_ = time;
  }
  if (s < total) return;
  Eigen::Index joint;
  const double error = (q - path_.q.col(path_.q.cols() - 1)).cwiseAbs().maxCoeff(&joint);
  const bool at_goal = resting && error < params_.tolerance;
  const bool at_rest =
      resting && time - std::max(settled_since_, start_ + total) >= params_.settle_time;
  const bool late = s >= total + params_.stall_timeout;
  if (at_goal || at_rest || late) {
    ready_ = true;
    std::printf("Reposition done after %.2f s (path %.2f s): largest joint error %.3f "
                "rad (joint %ld)%s\n",
                s, total, error, static_cast<long>(joint),
                at_goal ? "" : (at_rest ? ", hand at rest short of the target"
                                        : ", hand still moving"));
  }
}

}  // namespace dairlib::wuji
