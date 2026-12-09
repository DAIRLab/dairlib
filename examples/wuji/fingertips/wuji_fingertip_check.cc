// Checks the fingertip LCS model against the real URDF distal links.
// At the initial grasp, for each finger: the real distal/cube signed distance
// and contact normal vs. the sphere's, and how far the real link's collision
// hull (what point contact uses) extends beyond the sphere along contact
// directions tilted from the grasp normal. A positive excess means the real
// link touches a cube face that the sphere does not reach yet; negative means
// the sphere touches where the real link does not.
#include <gflags/gflags.h>

#include <fstream>
#include <random>

#include "examples/wuji/fingertips/wuji_fingertip_model.h"
#include "examples/wuji/fingertips/wuji_fingertip_regrasp.h"
#include "examples/wuji/wuji_reduced_model.h"

#include "drake/multibody/parsing/parser.h"
#include "drake/systems/framework/diagram_builder.h"

DEFINE_string(hand, "right", "left or right hand");
DEFINE_bool(roll_mpc, false, "Roll grasp instead of yaw grasp");
DEFINE_double(tip_standoff, 0., "Also report the standoff posture (m)");
DEFINE_bool(flat, false, "Also report the flat-hand reposition posture");
DEFINE_bool(spots, false,
            "Also count ratchet regrasp spots per finger at the start state "
            "for several link-clearance margins");

namespace dairlib::wuji {

int DoMain(int argc, char** argv) {
  gflags::ParseCommandLineFlags(&argc, &argv, true);
  const auto settings = FLAGS_roll_mpc ? RollGraspSettings(FLAGS_hand)
                                       : YawGraspSettings(FLAGS_hand);
  const auto spheres = FingertipSpheres(settings);
  drake::systems::DiagramBuilder<double> builder;
  auto [plant, scene_graph] =
      drake::multibody::AddMultibodyPlantSceneGraph(&builder, 0.0);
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
  const auto& query = plant.get_geometry_query_input_port()
                          .Eval<drake::geometry::QueryObject<double>>(pc);
  const auto& inspector = scene_graph.model_inspector();
  const auto cube_box =
      plant.GetCollisionGeometriesForBody(plant.GetBodyByName("cube", cube)).at(0);
  const auto X_WC = plant.EvalBodyPoseInWorld(pc, plant.GetBodyByName("cube", cube));
  const Vector3d half = Vector3d::Constant(kCubeSize / 2);
  std::mt19937 rng(0);
  std::normal_distribution<double> normal;
  std::vector<Vector3d> directions(20000);
  for (auto& d : directions) d = Vector3d(normal(rng), normal(rng), normal(rng)).normalized();

  std::printf("%-14s %9s %9s %8s | hull excess over sphere (mm) for normals within\n",
              "finger", "real d", "sphere d", "n angle");
  std::printf("%-14s %9s %9s %8s |   %-14s %-14s %-14s %-14s\n", "", "(mm)",
              "(mm)", "(deg)", "10 deg", "20 deg", "30 deg", "45 deg");
  for (int f = 0; f < kFingers; ++f) {
    const auto& body = plant.GetBodyByName(spheres[f].body, hand);
    const auto X_WB = plant.EvalBodyPoseInWorld(pc, body);
    // Real link vs cube.
    double real = 1e9;
    Vector3d n_real_W;
    std::vector<Vector3d> hull_B;
    for (const auto id : plant.GetCollisionGeometriesForBody(body)) {
      const auto pair = query.ComputeSignedDistancePairClosestPoints(id, cube_box);
      if (pair.distance < real) {
        real = pair.distance;
        n_real_W = (pair.id_A == id ? -1 : 1) * pair.nhat_BA_W;
      }
      const auto* mesh =
          dynamic_cast<const drake::geometry::Mesh*>(&inspector.GetShape(id));
      DRAKE_THROW_UNLESS(mesh != nullptr);
      const auto X_BG = inspector.GetPoseInFrame(id);
      for (const auto& v : ObjVertices(mesh->source().path().string()))
        hull_B.push_back(X_BG * (mesh->scale3().cwiseProduct(v)));
    }
    // Sphere vs cube (box distance in the cube frame).
    const Vector3d c_W = X_WB * spheres[f].center;
    const Vector3d c_C = X_WC.inverse() * c_W;
    const Vector3d clamped = c_C.cwiseMax(-half).cwiseMin(half);
    const double sphere = (c_C - clamped).norm() - spheres[f].radius;
    const Vector3d n_sphere_W = X_WC.rotation() * (clamped - c_C).normalized();
    // n_real_W, n_sphere_W: from the finger toward the cube.
    const Vector3d n0 = X_WB.rotation().inverse() * n_sphere_W;
    std::array<double, 4> lo, hi;
    lo.fill(1e9);
    hi.fill(-1e9);
    const std::array<double, 4> cones{10, 20, 30, 45};
    for (const auto& n : directions) {
      const double angle = std::acos(std::clamp(n.dot(n0), -1., 1.)) * 180 / M_PI;
      double support = -1e9;
      for (const auto& v : hull_B) support = std::max(support, n.dot(v));
      const double excess = support - (n.dot(spheres[f].center) + spheres[f].radius);
      for (int k = 0; k < 4; ++k)
        if (angle < cones[k]) {
          lo[k] = std::min(lo[k], excess);
          hi[k] = std::max(hi[k], excess);
        }
    }
    // Same tangent point, other radii: worst |excess| within 30 degrees.
    const Vector3d witness_B = spheres[f].center + spheres[f].radius * n0;
    std::string radii;
    for (const double r : {.004, .006, .008, .010, .012, .015}) {
      const Vector3d center = witness_B - r * n0;
      double worst = 0;
      for (const auto& n : directions) {
        if (n.dot(n0) < std::cos(30 * M_PI / 180)) continue;
        double support = -1e9;
        for (const auto& v : hull_B) support = std::max(support, n.dot(v));
        worst = std::max(worst, std::abs(support - n.dot(center) - r));
      }
      char buffer[32];
      std::snprintf(buffer, sizeof(buffer), " r%.0f:%.1f", 1e3 * r, 1e3 * worst);
      radii += buffer;
    }
    std::printf("%-14s %9.2f %9.2f %8.1f |", kFingerNames[f].c_str(), 1e3 * real,
                1e3 * sphere,
                std::acos(std::clamp(n_real_W.dot(n_sphere_W), -1., 1.)) * 180 / M_PI);
    for (int k = 0; k < 4; ++k) std::printf("  [%5.1f %5.1f]", 1e3 * lo[k], 1e3 * hi[k]);
    std::printf(" | worst |excess| <30deg by radius (mm):%s\n", radii.c_str());
  }
  if (FLAGS_tip_standoff > 0) {
    const VectorXd q = StandoffPosture(settings, spheres, FLAGS_tip_standoff);
    plant.SetPositions(&pc, hand, q);
    const auto& query2 = plant.get_geometry_query_input_port()
                             .Eval<drake::geometry::QueryObject<double>>(pc);
    FingertipKinematics kinematics(settings, spheres);
    const VectorXd tips = kinematics.Positions(q);
    std::printf("\nStandoff %.1f mm: per finger, sphere/cube gap and the closest "
                "real link (mm)\n", 1e3 * FLAGS_tip_standoff);
    for (int f = 0; f < kFingers; ++f) {
      const Vector3d c_C = X_WC.inverse() * Vector3d(tips.segment<3>(3 * f));
      const double sphere =
          (c_C - c_C.cwiseMax(-half).cwiseMin(half)).norm() - spheres[f].radius;
      double closest = 1e9;
      std::string name;
      for (const auto index : plant.GetJointIndices(hand)) {
        const auto& joint = plant.get_joint(index);
        if (joint.num_positions() != 1 || joint.position_start() / 4 != f) continue;
        for (const auto id : plant.GetCollisionGeometriesForBody(joint.child_body())) {
          const double d =
              query2.ComputeSignedDistancePairClosestPoints(id, cube_box).distance;
          if (d < closest) {
            closest = d;
            name = joint.child_body().name();
          }
        }
      }
      const Eigen::Vector4d dq = (q - settings.initial_q).segment<4>(4 * f);
      std::printf("%-14s sphere %5.2f | real %5.2f (%s) | dq %.3f %.3f %.3f %.3f\n",
                  kFingerNames[f].c_str(), 1e3 * sphere, 1e3 * closest,
                  name.c_str(), dq[0], dq[1], dq[2], dq[3]);
    }
  }
  if (FLAGS_flat) {
    // The FlattenCurlPath midpoint: flexion joints 0, abduction kept.
    VectorXd q = settings.initial_q;
    for (int f = 0; f < kFingers; ++f)
      for (int j : {0, 2, 3}) q[4 * f + j] = 0;
    plant.SetPositions(&pc, hand, q);
    const auto& query3 = plant.get_geometry_query_input_port()
                             .Eval<drake::geometry::QueryObject<double>>(pc);
    FingertipKinematics kinematics(settings, spheres);
    const VectorXd tips = kinematics.Positions(q);
    std::printf("\nFlat hand: per finger, tip position (mm) and the closest "
                "real link to the cube (mm)\n");
    for (int f = 0; f < kFingers; ++f) {
      double closest = 1e9;
      std::string name;
      for (const auto index : plant.GetJointIndices(hand)) {
        const auto& joint = plant.get_joint(index);
        if (joint.num_positions() != 1 || joint.position_start() / 4 != f) continue;
        for (const auto id : plant.GetCollisionGeometriesForBody(joint.child_body())) {
          const double d =
              query3.ComputeSignedDistancePairClosestPoints(id, cube_box).distance;
          if (d < closest) {
            closest = d;
            name = joint.child_body().name();
          }
        }
      }
      std::printf("%-14s tip (%6.1f %6.1f %6.1f) | closest %6.1f (%s)\n",
                  kFingerNames[f].c_str(), 1e3 * tips[3 * f],
                  1e3 * tips[3 * f + 1], 1e3 * tips[3 * f + 2], 1e3 * closest,
                  name.c_str());
    }
  }
  if (FLAGS_spots) {
    FingertipKinematics kinematics(settings, spheres);
    const VectorXd homes = kinematics.Positions(settings.initial_q);
    VectorXd x = VectorXd::Zero(43);
    x.head(15) = homes;
    x.segment<7>(15) = settings.initial_cube;
    VectorXd goal = x;
    goal.segment<4>(15) = YawGoal(x.segment<4>(15), M_PI / 2);
    std::printf("\nRatchet spots placed per finger (yaw +90 from the start):\n");
    for (const double margin : {1e-3, 0., -5e-4}) {
      FingerCubeClearance clearance(settings, margin);
      const RegraspPlan plan = PlanRegrasp(&kinematics, settings.initial_q, homes,
                                           x, goal, "ratchet", .01, .03, &clearance);
      std::printf("  link margin %+.1f mm: placed", 1e3 * margin);
      for (int f = 0; f < kFingers; ++f) std::printf(" %d", int(plan.placed[f]));
      std::printf("\n");
    }
  }
  return 0;
}
}  // namespace dairlib::wuji

int main(int argc, char** argv) { return dairlib::wuji::DoMain(argc, argv); }
