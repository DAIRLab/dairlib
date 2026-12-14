#include "examples/wuji/fingertips/wuji_fingertip_model.h"

#include <algorithm>
#include <fstream>
#include <functional>
#include <iostream>
#include <limits>
#include <numeric>
#include <random>
#include <sstream>

#include "drake/common/text_logging.h"
#include "drake/geometry/query_object.h"
#include "drake/solvers/mathematical_program.h"
#include "drake/solvers/clp_solver.h"
#include "drake/multibody/parsing/parser.h"
#include "drake/multibody/tree/prismatic_joint.h"
#include "drake/systems/framework/diagram_builder.h"

namespace dairlib::wuji {
using drake::math::RigidTransformd;
using drake::multibody::JacobianWrtVariable;

std::vector<Vector3d> ObjVertices(const std::string& path) {
  std::ifstream in(path);
  std::vector<Vector3d> vertices;
  for (std::string line; std::getline(in, line);) {
    if (line.rfind("v ", 0) != 0) continue;
    std::istringstream s(line.substr(2));
    Vector3d v;
    s >> v.x() >> v.y() >> v.z();
    vertices.push_back(v);
  }
  return vertices;
}

std::array<FingertipSphere, 5> FingertipSpheres(const Settings& settings,
                                                double radius) {
  drake::systems::DiagramBuilder<double> builder;
  auto [plant, scene_graph] =
      drake::multibody::AddMultibodyPlantSceneGraph(&builder, 0.0);
  // Real URDF collision geometry, as in the simulator.
  const auto hand = AddHand(&plant, &scene_graph, settings.hand, "", false);
  const auto cube = drake::multibody::Parser(&plant)
                        .AddModels(settings.sim.object_models.at(0))
                        .at(0);
  plant.Finalize();
  auto diagram = builder.Build();
  auto root = diagram->CreateDefaultContext();
  auto& pc = plant.GetMyMutableContextFromRoot(root.get());
  plant.SetPositions(&pc, hand, settings.initial_q);
  plant.SetPositions(&pc, cube, settings.initial_cube);
  const auto& query =
      plant.get_geometry_query_input_port()
          .Eval<drake::geometry::QueryObject<double>>(pc);
  const auto cube_box =
      plant.GetCollisionGeometriesForBody(plant.GetBodyByName("cube", cube))
          .at(0);
  std::array<FingertipSphere, 5> spheres;
  std::array<std::vector<Vector3d>, 5> hulls;  // Distal link hull vertices (body).
  std::array<Vector3d, 5> normals;             // Grasp contact normal (body).
  for (int f = 0; f < kFingers; ++f) {
    const std::string name =
        settings.hand.substr(0, 1) + "_" +
        (f == 0 ? std::string("thumb") : kFingerNames[f]) + "_distal";
    const auto& body = plant.GetBodyByName(name, hand);
    double best = std::numeric_limits<double>::infinity();
    Vector3d center_W, toward_cube_W;
    std::vector<Vector3d> hull_B;  // The link's collision mesh vertices.
    for (const auto id : plant.GetCollisionGeometriesForBody(body)) {
      const auto pair = query.ComputeSignedDistancePairClosestPoints(id, cube_box);
      const auto* mesh = dynamic_cast<const drake::geometry::Mesh*>(
          &scene_graph.model_inspector().GetShape(id));
      if (mesh) {
        const auto X_BG = scene_graph.model_inspector().GetPoseInFrame(id);
        for (const auto& v : ObjVertices(mesh->source().path().string()))
          hull_B.push_back(X_BG * mesh->scale3().cwiseProduct(v));
      }
      if (pair.distance >= best) continue;
      best = pair.distance;
      // nhat_BA_W points from the cube (B) toward the finger (A): place the
      // center one radius inside the finger, behind its witness point.
      const Vector3d witness_W = query.GetPoseInWorld(id) * pair.p_ACa;
      center_W = witness_W + radius * pair.nhat_BA_W;
      toward_cube_W = -pair.nhat_BA_W;
    }
    DRAKE_THROW_UNLESS(std::isfinite(best));
    const auto X_BW = plant.EvalBodyPoseInWorld(pc, body).inverse();
    spheres[f] = {name, X_BW * center_W, radius};
    hulls[f] = std::move(hull_B);
    normals[f] = X_BW.rotation() * toward_cube_W;
  }
  // Fit one radius shared by all five spheres, and each finger's center: over
  // contact normals within 45 degrees of each grasp contact's, minimize the
  // sum of the fingers' largest gaps between the link's convex hull support
  // h(n) and the sphere's, n.c + r (a linear program; radius 4-15 mm).
  drake::solvers::MathematicalProgram prog;
  const auto r = prog.NewContinuousVariables(1, "r");
  std::array<drake::solvers::VectorXDecisionVariable, 5> centers;
  const auto t = prog.NewContinuousVariables(kFingers, "t");
  const int samples = 3000;
  for (int f = 0; f < kFingers; ++f) {
    centers[f] = prog.NewContinuousVariables(3, "c" + std::to_string(f));
    if (hulls[f].empty()) {  // No mesh: the grasp-contact center, kept.
      prog.AddBoundingBoxConstraint(spheres[f].center, spheres[f].center, centers[f]);
      continue;
    }
    for (int k = 0; k < samples; ++k) {
      // Fibonacci directions on the unit sphere.
      const double z = 1 - 2 * (k + .5) / samples, phi = k * M_PI * (3 - std::sqrt(5.));
      const Vector3d n(std::sqrt(1 - z * z) * std::cos(phi),
                       std::sqrt(1 - z * z) * std::sin(phi), z);
      if (n.dot(normals[f]) < std::cos(M_PI / 4)) continue;
      double support = -1e9;
      for (const auto& v : hulls[f]) support = std::max(support, n.dot(v));
      // |support - n.c - r| <= t_f.
      Eigen::RowVectorXd row(5);
      row << n.transpose(), 1, 1;
      prog.AddLinearConstraint(row, support, std::numeric_limits<double>::infinity(),
                               {centers[f], r, t.segment(f, 1)});
      row << -n.transpose(), -1, 1;
      prog.AddLinearConstraint(row, -support, std::numeric_limits<double>::infinity(),
                               {centers[f], r, t.segment(f, 1)});
    }
  }
  prog.AddBoundingBoxConstraint(.004, .015, r);
  prog.AddLinearCost(Eigen::VectorXd::Ones(kFingers), t);
  // Clp explicitly: automatic selection may pick an unlicensed solver.
  const auto result = drake::solvers::ClpSolver().Solve(prog);
  DRAKE_THROW_UNLESS(result.is_success());
  for (int f = 0; f < kFingers; ++f) {
    spheres[f].center = result.GetSolution(centers[f]);
    spheres[f].radius = result.GetSolution(r)[0];
  }
  return spheres;
}

FingerCubeClearance::FingerCubeClearance(const Settings& settings,
                                         double link_margin)
    : link_margin_(link_margin) {
  drake::systems::DiagramBuilder<double> builder;
  auto [plant, scene_graph] =
      drake::multibody::AddMultibodyPlantSceneGraph(&builder, 0.0);
  plant_ = &plant;
  hand_ = AddHand(&plant, &scene_graph, settings.hand, "", false);
  cube_ = drake::multibody::Parser(&plant)
              .AddModels(settings.sim.object_models.at(0))
              .at(0);
  plant.Finalize();
  cube_box_ =
      plant.GetCollisionGeometriesForBody(plant.GetBodyByName("cube", cube_)).at(0);
  for (const auto index : plant.GetJointIndices(hand_)) {
    const auto& joint = plant.get_joint(index);
    if (joint.num_positions() != 1) continue;
    const int f = joint.position_start() / 4;
    const auto& body = joint.child_body();
    const bool distal = body.name().find("_distal") != std::string::npos;
    for (const auto id : plant.GetCollisionGeometriesForBody(body))
      links_[f].emplace_back(id, distal);
  }
  diagram_ = builder.Build();
  root_ = diagram_->CreateDefaultContext();
}
FingerSeparation::FingerSeparation(const Settings& settings, double margin)
    : margin_(margin) {
  drake::systems::DiagramBuilder<double> builder;
  auto [plant, scene_graph] =
      drake::multibody::AddMultibodyPlantSceneGraph(&builder, 0.0);
  plant_ = &plant;
  const Index hand = AddHand(&plant, &scene_graph, settings.hand, "", false);
  plant.Finalize();
  DRAKE_THROW_UNLESS(plant.num_velocities() == 20);
  // Per finger: (geometry, outer link).
  std::array<std::vector<std::pair<drake::geometry::GeometryId, bool>>, 5> links;
  for (const auto index : plant.GetJointIndices(hand)) {
    const auto& joint = plant.get_joint(index);
    if (joint.num_positions() != 1) continue;
    const auto& name = joint.child_body().name();
    const bool outer = name.find("_middle") != std::string::npos ||
                       name.find("_distal") != std::string::npos;
    for (const auto id : plant.GetCollisionGeometriesForBody(joint.child_body()))
      links[joint.position_start() / 4].emplace_back(id, outer);
  }
  diagram_ = builder.Build();
  root_ = diagram_->CreateDefaultContext();
  inspector_ = &scene_graph.model_inspector();
  auto& pc = plant_->GetMyMutableContextFromRoot(root_.get());
  plant_->SetPositions(&pc, settings.initial_q);
  const auto& query = plant_->get_geometry_query_input_port()
                          .Eval<drake::geometry::QueryObject<double>>(pc);
  int skipped = 0;
  for (int f = 0; f < kFingers; ++f)
    for (int g = f + 1; g < kFingers; ++g)
      for (const auto& [a, outer_a] : links[f])
        for (const auto& [b, outer_b] : links[g]) {
          if (f != 0 && !(outer_a && outer_b)) continue;
          // A pair closer than the margin at the initial posture keeps the
          // clearance it has there, less 0.5 mm; one that already touches is
          // left out.
          const double d = query.ComputeSignedDistancePairClosestPoints(a, b).distance;
          if (d < margin) {
            const bool keep = d > 1e-3;
            if (keep) margins_[{a, b}] = d - 5e-4;
            else ++skipped;
            std::cout << "FingerSeparation: " << (keep ? "reduced margin" : "not constrained")
                      << " (" << 1e3 * d << " mm at the initial posture): "
                      << plant.GetBodyFromFrameId(scene_graph.model_inspector().GetFrameId(a))->name()
                      << " / "
                      << plant.GetBodyFromFrameId(scene_graph.model_inspector().GetFrameId(b))->name()
                      << std::endl;
            if (!keep) continue;
          }
          pairs_.insert({a, b});
        }
  std::cout << "FingerSeparation: " << pairs_.size() << " link pairs, margin "
            << 1e3 * margin << " mm (" << margins_.size()
            << " with a reduced margin, " << skipped
            << " touching at the initial posture left out)" << std::endl;
}

int FingerSeparation::Constraints(const VectorXd& q, const VectorXd& v,
                                  double activation, double horizon, int rows,
                                  MatrixXd* a, VectorXd* b) {
  auto& pc = plant_->GetMyMutableContextFromRoot(root_.get());
  plant_->SetPositions(&pc, q);
  plant_->SetVelocities(&pc, v);
  const auto& query = plant_->get_geometry_query_input_port()
                          .Eval<drake::geometry::QueryObject<double>>(pc);
  auto near = query.ComputeSignedDistancePairwiseClosestPoints(activation);
  std::erase_if(near, [&](const auto& pair) {
    return !pairs_.count({pair.id_A, pair.id_B});
  });
  std::sort(near.begin(), near.end(),
            [](const auto& x, const auto& y) { return x.distance < y.distance; });
  const int count = std::min<int>(rows, near.size());
  const double h = horizon;
  for (int k = 0; k < count; ++k) {
    const auto& pair = near[k];
    MatrixXd jacobian[2];
    int side = 0;
    for (const auto& [id, point] : {std::pair{pair.id_A, pair.p_ACa},
                                    std::pair{pair.id_B, pair.p_BCb}}) {
      const auto& body = *plant_->GetBodyFromFrameId(inspector_->GetFrameId(id));
      jacobian[side].resize(3, 20);
      plant_->CalcJacobianTranslationalVelocity(
          pc, drake::multibody::JacobianWrtVariable::kV, body.body_frame(),
          inspector_->GetPoseInFrame(id) * point, plant_->world_frame(),
          plant_->world_frame(), &jacobian[side]);
      ++side;
    }
    // nhat_BA_W points from B to A: the distance grows along it.
    const Eigen::RowVectorXd row =
        pair.nhat_BA_W.transpose() * (jacobian[0] - jacobian[1]);
    a->row(k) = row;
    const auto margin = margins_.find({pair.id_A, pair.id_B});
    const double m = margin == margins_.end() ? margin_ : margin->second;
    (*b)[k] = 2 * (m - pair.distance - h * row.dot(v)) / (h * h);
  }
  return count;
}

double FingerSeparation::Closest(const VectorXd& q, std::string* names) {
  auto& pc = plant_->GetMyMutableContextFromRoot(root_.get());
  plant_->SetPositions(&pc, q);
  const auto& query = plant_->get_geometry_query_input_port()
                          .Eval<drake::geometry::QueryObject<double>>(pc);
  double best = 1e9;
  for (const auto& pair : pairs_) {
    const double d =
        query.ComputeSignedDistancePairClosestPoints(pair.first(), pair.second()).distance;
    if (d < best) {
      best = d;
      if (names)
        *names = plant_->GetBodyFromFrameId(inspector_->GetFrameId(pair.first()))->name() +
                 "/" +
                 plant_->GetBodyFromFrameId(inspector_->GetFrameId(pair.second()))->name();
    }
  }
  return best;
}

bool FingerCubeClearance::Ok(int f, const VectorXd& q, const VectorXd& cube_pose) {
  auto& pc = plant_->GetMyMutableContextFromRoot(root_.get());
  plant_->SetPositions(&pc, hand_, q);
  plant_->SetPositions(&pc, cube_, cube_pose);
  const auto& query = plant_->get_geometry_query_input_port()
                          .Eval<drake::geometry::QueryObject<double>>(pc);
  for (const auto& [id, distal] : links_[f]) {
    const double d = query.ComputeSignedDistancePairClosestPoints(id, cube_box_).distance;
    // The thumb's base link sits ~0.2-0.4 mm from the cube in every thumb
    // posture: its other links need only stay out of the cube.
    if (distal ? d < -1e-3 : d < (f == 0 ? 0. : link_margin_)) return false;
  }
  return true;
}

double FingerCubeClearance::Distance(int f, const VectorXd& q,
                                     const VectorXd& cube_pose) {
  auto& pc = plant_->GetMyMutableContextFromRoot(root_.get());
  plant_->SetPositions(&pc, hand_, q);
  plant_->SetPositions(&pc, cube_, cube_pose);
  const auto& query = plant_->get_geometry_query_input_port()
                          .Eval<drake::geometry::QueryObject<double>>(pc);
  double closest = 1e9;
  for (const auto& [id, distal] : links_[f])
    closest = std::min(
        closest, query.ComputeSignedDistancePairClosestPoints(id, cube_box_).distance);
  return closest;
}

FingertipKinematics::FingertipKinematics(
    const Settings& settings, const std::array<FingertipSphere, 5>& spheres) {
  const auto hand = AddHand(&plant, nullptr, settings.hand, HandModelPath(settings.hand));
  plant.Finalize();
  context = plant.CreateDefaultContext();
  DRAKE_THROW_UNLESS(plant.num_positions() == 20 &&
                     plant.num_velocities() == 20);
  lower = plant.GetPositionLowerLimits();
  upper = plant.GetPositionUpperLimits();
  for (int f = 0; f < kFingers; ++f) {
    bodies_[f] = &plant.GetBodyByName(spheres[f].body, hand);
    centers_[f] = spheres[f].center;
  }
  radius = spheres[0].radius;
}
VectorXd FingertipKinematics::Positions(const VectorXd& q) {
  plant.SetPositions(context.get(), q);
  VectorXd p(15);
  for (int f = 0; f < kFingers; ++f)
    p.segment<3>(3 * f) =
        plant.EvalBodyPoseInWorld(*context, *bodies_[f]) * centers_[f];
  return p;
}
MatrixXd FingertipKinematics::Jacobian(const VectorXd& q) {
  plant.SetPositions(context.get(), q);
  MatrixXd J(15, 20);
  for (int f = 0; f < kFingers; ++f) {
    MatrixXd block(3, 20);
    plant.CalcJacobianTranslationalVelocity(
        *context, JacobianWrtVariable::kV, bodies_[f]->body_frame(),
        centers_[f], plant.world_frame(), plant.world_frame(), &block);
    J.middleRows(3 * f, 3) = block;
  }
  return J;
}
VectorXd FingertipKinematics::Velocities(const VectorXd& q,
                                         const VectorXd& v) {
  return Jacobian(q) * v;
}
VectorXd FingertipKinematics::State(const VectorXd& q, const VectorXd& v,
                                    const VectorXd& cube) {
  DRAKE_THROW_UNLESS(q.size() == 20 && v.size() == 20 && cube.size() == 13);
  VectorXd x(43);
  x.head(15) = Positions(q);
  x.segment<7>(15) = cube.head<7>();
  x.segment<15>(22) = Velocities(q, v);
  x.tail<6>() = cube.tail<6>();
  return x;
}
double FingertipKinematics::FingerIk(int f, const Vector3d& target,
                                     VectorXd* q) {
  for (int iter = 0; iter < 200; ++iter) {
    const Vector3d error = target - Positions(*q).segment<3>(3 * f);
    if (error.norm() < 1e-5) break;
    const MatrixXd J = Jacobian(*q).block(3 * f, 4 * f, 3, 4);
    Eigen::Vector4d step =
        J.transpose() *
        (J * J.transpose() + 1e-6 * Eigen::Matrix3d::Identity())
            .ldlt()
            .solve(error);
    step *= std::min(1.0, .05 / std::max(step.cwiseAbs().maxCoeff(), 1e-12));
    q->segment<4>(4 * f) = (q->segment<4>(4 * f) + step)
                               .cwiseMax(lower.segment<4>(4 * f))
                               .cwiseMin(upper.segment<4>(4 * f));
  }
  return (target - Positions(*q).segment<3>(3 * f)).norm();
}

VectorXd StandoffPosture(const Settings& settings,
                         const std::array<FingertipSphere, 5>& spheres,
                         double standoff) {
  VectorXd q = settings.initial_q;
  if (standoff <= 0) return q;
  FingertipKinematics kinematics(settings, spheres);
  const VectorXd tips = kinematics.Positions(q);
  const drake::math::RigidTransformd X_WC(
      Eigen::Quaterniond(settings.initial_cube[0], settings.initial_cube[1],
                         settings.initial_cube[2], settings.initial_cube[3])
          .normalized(),
      settings.initial_cube.tail<3>());
  const ObjectShape shape = LoadObjectShape(settings);
  const Vector3d half = Vector3d::Constant(shape.half);
  for (int f = 0; f < kFingers; ++f) {
    const Vector3d c_C = X_WC.inverse() * Vector3d(tips.segment<3>(3 * f));
    const Vector3d away_C = c_C - c_C.cwiseMax(-half).cwiseMin(half);
    DRAKE_THROW_UNLESS(away_C.norm() > 1e-6 || shape.sphere);
    // Joint limits can block the full standoff (the roll grasp has joints
    // at their limits): halve it until IK reaches it, else keep the grasp.
    double reached = 0;
    for (double d = standoff; d >= 5e-4 && !reached; d /= 2) {
      VectorXd trial = q;
      // Cube: straight off the face. Sphere: `d` off its surface, radially
      // (the cube grasp's tips are not all on a 4 cm sphere).
      const Vector3d target =
          shape.sphere
              ? Vector3d(X_WC.translation() +
                         (shape.half + spheres[f].radius + d) *
                             (tips.segment<3>(3 * f) - X_WC.translation())
                                 .normalized())
              : Vector3d(tips.segment<3>(3 * f) +
                         d * (X_WC.rotation() * away_C.normalized()));
      if (kinematics.FingerIk(f, target, &trial) < 5e-4) {
        q = trial;
        reached = d;
      }
    }
    if (reached < standoff)
      drake::log()->warn("{} standoff {:.1f} mm instead of {:.1f} mm",
                         kFingerNames[f], 1e3 * reached, 1e3 * standoff);
  }
  return q;
}

std::vector<std::vector<VectorXd>> FingertipWorkspace(
    FingertipKinematics* kinematics, const VectorXd& initial_q,
    double max_reach) {
  constexpr double kTolerance = 5e-4, kStep = .002;
  const VectorXd p0 = kinematics->Positions(initial_q);
  std::vector<std::vector<VectorXd>> limits;
  for (int f = 0; f < kFingers; ++f) {
    const Vector3d center = p0.segment<3>(3 * f);
    // Largest reachable displacement along each signed axis.
    Eigen::Matrix<double, 3, 2> extent;  // columns: negative, positive
    for (int axis = 0; axis < 3; ++axis)
      for (int side = 0; side < 2; ++side) {
        double best = 0;
        for (double h = kStep; h <= max_reach + 1e-9; h += kStep) {
          VectorXd q = initial_q;
          Vector3d target = center;
          target[axis] += (side ? h : -h);
          if (kinematics->FingerIk(f, target, &q) > kTolerance) break;
          best = h;
        }
        extent(axis, side) = best;
      }
    // Shrink only the octant directions whose corner is unreachable.
    for (int iter = 0; iter < 60; ++iter) {
      bool all = true;
      for (int c = 0; c < 8; ++c) {
        Vector3d target = center;
        for (int axis = 0; axis < 3; ++axis)
          target[axis] += (c >> axis) & 1 ? extent(axis, 1) : -extent(axis, 0);
        VectorXd q = initial_q;
        if (kinematics->FingerIk(f, target, &q) <= kTolerance) continue;
        all = false;
        for (int axis = 0; axis < 3; ++axis) extent(axis, (c >> axis) & 1) *= .85;
      }
      if (all) break;
    }
    std::vector<VectorXd> rows;
    for (int axis = 0; axis < 3; ++axis) {
      VectorXd row = VectorXd::Zero(5);
      row[axis] = 1;
      row[3] = center[axis] - extent(axis, 0);
      row[4] = center[axis] + extent(axis, 1);
      rows.push_back(row);
    }
    limits.push_back(rows);
  }
  return limits;
}

FingertipLimits CurledTipBoxes(FingertipKinematics* kinematics,
                               const VectorXd& seed_q, const VectorXd& cube_pose,
                               double z_band, double joint_margin, double cube_reach,
                               int samples) {
  // Postures keep `joint_margin` from every joint limit (the last two joints
  // >= 0 + margin, curled in), so a placed finger has slack to press with.
  VectorXd lower = kinematics->lower, upper = kinematics->upper;
  for (int j = 0; j < 20; ++j) {
    const double low = j % 4 >= 2 ? std::max(lower[j], 0.) : lower[j];
    lower[j] = std::min(low + joint_margin, (low + upper[j]) / 2);
    upper[j] = std::max(upper[j] - joint_margin, (low + upper[j]) / 2);
  }
  const double z_low = cube_pose[6] - z_band, z_high = cube_pose[6] + z_band;
  const Vector3d center = cube_pose.tail<3>();
  const Eigen::Matrix3d rot =
      Eigen::Quaterniond(cube_pose[0], cube_pose[1], cube_pose[2], cube_pose[3])
          .normalized()
          .toRotationMatrix();
  FingertipLimits limits;
  for (int f = 0; f < kFingers; ++f) {
    // The bounds of the tips of uniformly sampled postures (forward
    // kinematics) within the band and within `cube_reach` of the cube's
    // sides: the finger's range of motion where it can act on the cube (its
    // reach is a curved shell, so the bounds of all of it hold large
    // unreachable regions, such as the thumb's over the palm toward its base).
    std::mt19937 rng(f);
    std::vector<std::uniform_real_distribution<double>> joint;
    for (int j = 4 * f; j < 4 * f + 4; ++j) joint.emplace_back(lower[j], upper[j]);
    Vector3d low = Vector3d::Constant(std::numeric_limits<double>::infinity());
    Vector3d high = -low;
    VectorXd q = seed_q;
    for (int n = 0; n < samples; ++n) {
      for (int j = 0; j < 4; ++j) q[4 * f + j] = joint[j](rng);
      const Vector3d tip = kinematics->Positions(q).segment<3>(3 * f);
      if (tip.z() < z_low || tip.z() > z_high) continue;
      const Vector3d local = rot.transpose() * (tip - center);
      if (std::max(std::abs(local.x()), std::abs(local.y())) > kCubeSize / 2 + cube_reach) continue;
      low = low.cwiseMin(tip);
      high = high.cwiseMax(tip);
    }
    if (!low.allFinite()) {
      drake::log()->warn("CurledTipBoxes: finger {} cannot reach the z band", f);
      low = high = kinematics->Positions(seed_q).segment<3>(3 * f);
    }
    std::vector<VectorXd> rows;
    for (int axis = 0; axis < 3; ++axis) {
      VectorXd row = VectorXd::Zero(5);
      row[axis] = 1;
      row[3] = low[axis];
      row[4] = high[axis];
      rows.push_back(row);
    }
    limits.push_back(rows);
  }
  return limits;
}

ContactGroups AddFingertipScene(Plant* plant, SceneGraph* scene_graph,
                                const Settings& settings,
                                const std::array<FingertipSphere, 5>& spheres,
                                double tip_mass, const FingertipLimits* limits) {
  using drake::multibody::PrismaticJoint;
  using drake::multibody::SpatialInertia;
  std::vector<drake::geometry::GeometryId> tips;
  const auto& mu = settings.controller.sampling_c3_options.mu_per_pair_type;
  for (int f = 0; f < kFingers; ++f) {
    const auto instance = plant->AddModelInstance("tip_" + kFingerNames[f]);
    // Light massed carriers keep the mass matrix nonsingular.
    const auto carrier = SpatialInertia<double>::SolidSphereWithMass(1e-6, .001);
    const auto& link_x =
        plant->AddRigidBody("tip_x_" + kFingerNames[f], instance, carrier);
    const auto& link_y =
        plant->AddRigidBody("tip_y_" + kFingerNames[f], instance, carrier);
    const auto& tip = plant->AddRigidBody(
        "tip_" + kFingerNames[f], instance,
        SpatialInertia<double>::SolidSphereWithMass(tip_mass, spheres[f].radius));
    const std::array<std::pair<const drake::multibody::RigidBody<double>*,
                               const drake::multibody::RigidBody<double>*>,
                     3>
        chain{{{&plant->world_body(), &link_x}, {&link_x, &link_y},
               {&link_y, &tip}}};
    for (int axis = 0; axis < 3; ++axis) {
      double lower = -.3, upper = .3;
      if (limits) {
        const VectorXd& row = limits->at(f).at(axis);
        DRAKE_THROW_UNLESS(row.size() == 5 && row[axis] == 1);
        lower = row[3];
        upper = row[4];
      }
      const auto& joint = plant->AddJoint<PrismaticJoint>(
          "tip_" + kFingerNames[f] + "_" + "xyz"[axis], *chain[axis].first,
          std::nullopt, *chain[axis].second, std::nullopt,
          Vector3d::Unit(axis), lower, upper);
      plant->AddJointActuator(joint.name(), joint);
    }
    plant->set_gravity_enabled(instance, false);
    tips.push_back(plant->RegisterCollisionGeometry(
        tip, RigidTransformd(), drake::geometry::Sphere(spheres[f].radius),
        "tip_sphere_" + kFingerNames[f],
        drake::multibody::CoulombFriction<double>(mu.at(f), mu.at(f))));
    plant->RegisterVisualGeometry(
        tip, RigidTransformd(), drake::geometry::Sphere(spheres[f].radius),
        "tip_visual_" + kFingerNames[f], Eigen::Vector4d(.9, .5, .2, 1));
  }
  const auto cube = drake::multibody::Parser(plant)
                        .AddModels(settings.controller.object_models.at(0))
                        .at(0);
  // Registered after the tips, so the palm proxies never collide with them.
  const auto palm = AddLcsPalmContacts(plant, scene_graph, cube, settings);
  const auto cube_box =
      plant->GetCollisionGeometriesForBody(plant->GetBodyByName("cube", cube))
          .at(0);
  ContactGroups pairs;
  for (int f = 0; f < kFingers; ++f)
    pairs.push_back({drake::SortedPair(tips[f], cube_box)});
  pairs.push_back(palm);
  return pairs;
}

FingertipLcsModel::FingertipLcsModel(
    const Settings& settings, const std::array<FingertipSphere, 5>& spheres,
    double tip_mass, const FingertipLimits* limits) {
  drake::systems::DiagramBuilder<double> builder;
  auto [p, scene_graph] =
      drake::multibody::AddMultibodyPlantSceneGraph(&builder, 0.0);
  plant = &p;
  pairs = AddFingertipScene(plant, &scene_graph, settings, spheres, tip_mass,
                            limits);
  plant->Finalize();
  DRAKE_THROW_UNLESS(plant->num_positions() == 22 &&
                     plant->num_velocities() == 21 &&
                     plant->num_actuators() == 15);
  for (int f = 0; f < kFingers; ++f)
    for (int axis = 0; axis < 3; ++axis) {
      const auto& joint = plant->GetJointByName(
          "tip_" + kFingerNames[f] + "_" + "xyz"[axis]);
      DRAKE_THROW_UNLESS(joint.position_start() == 3 * f + axis &&
                         joint.velocity_start() == 3 * f + axis);
    }
  autodiff = drake::systems::System<double>::ToAutoDiffXd(*plant);
  ad_context = autodiff->CreateDefaultContext();
  diagram = builder.Build();
  root_context = diagram->CreateDefaultContext();
  context = &plant->GetMyMutableContextFromRoot(root_context.get());
}
}  // namespace dairlib::wuji
