#include "systems/controllers/LLM_c3_controller.h"

#include <cstdlib>
#include <fstream>

#include <gtest/gtest.h>

#include "c3/multibody/geom_geom_collider.h"

#include "drake/geometry/scene_graph.h"
#include "drake/multibody/plant/multibody_plant.h"
#include "drake/systems/framework/diagram_builder.h"

namespace dairlib {
namespace systems {
namespace {

using drake::SortedPair;
using drake::geometry::Box;
using drake::geometry::Convex;
using drake::geometry::GeometryId;
using drake::geometry::Sphere;
using drake::math::RigidTransformd;
using drake::multibody::CoulombFriction;
using drake::multibody::SpatialInertia;

// Two coplanar ground boxes meet at x = 0. A free body carries sphere A on
// that seam (equally close to both boxes) and sphere B, 1 cm higher. Plain
// "two closest pairs" picks A twice; one contact per object geometry picks A
// and B.
TEST(LLMC3Controller, OneContactPerObjectGeometry) {
  drake::systems::DiagramBuilder<double> builder;
  auto [plant, scene_graph] =
      drake::multibody::AddMultibodyPlantSceneGraph(&builder, 0.0);
  const CoulombFriction<double> friction(0.5, 0.5);
  const GeometryId left = plant.RegisterCollisionGeometry(
      plant.world_body(), RigidTransformd(Eigen::Vector3d(-0.05, 0, -0.05)),
      Box(0.1, 0.1, 0.1), "left", friction);
  const GeometryId right = plant.RegisterCollisionGeometry(
      plant.world_body(), RigidTransformd(Eigen::Vector3d(0.05, 0, -0.05)),
      Box(0.1, 0.1, 0.1), "right", friction);
  const auto& object = plant.AddRigidBody(
      "object", SpatialInertia<double>::SolidSphereWithMass(1, 0.01));
  const GeometryId a = plant.RegisterCollisionGeometry(
      object, RigidTransformd(Eigen::Vector3d(0, 0, 0.011)), Sphere(0.01),
      "a", friction);
  const GeometryId b = plant.RegisterCollisionGeometry(
      object, RigidTransformd(Eigen::Vector3d(0.03, 0, 0.021)), Sphere(0.01),
      "b", friction);
  plant.Finalize();
  auto diagram = builder.Build();
  auto context = diagram->CreateDefaultContext();
  const auto& plant_context = plant.GetMyContextFromRoot(*context);

  const std::vector<SortedPair<GeometryId>> pairs{
      {a, left}, {a, right}, {b, left}, {b, right}};
  const auto closest = c3::multibody::LCSFactory::GetNClosestContactPairs(
      plant, plant_context, pairs, 2);
  int a_count = 0;
  for (const auto& pair : closest) a_count += pair.first() == a || pair.second() == a;
  EXPECT_EQ(a_count, 2);

  const auto unique = LLMC3Controller::GetClosestPairsOnePerObjectGeometry(
      plant, plant_context, pairs, 2);
  ASSERT_EQ(unique.size(), 2);
  const bool has_a = unique[0].first() == a || unique[0].second() == a;
  const bool has_b = unique[1] == SortedPair<GeometryId>(b, right);
  EXPECT_TRUE(has_a);
  EXPECT_TRUE(has_b);

  // More contacts than distinct spheres: the closest skipped pair fills in.
  EXPECT_EQ(LLMC3Controller::GetClosestPairsOnePerObjectGeometry(
                plant, plant_context, pairs, 3).size(), 3);
  EXPECT_TRUE(LLMC3Controller::GetClosestPairsOnePerObjectGeometry(
                  plant, plant_context, pairs, 0).empty());
}

// A box exactly flush against a convex mesh face: Drake's signed-distance
// query returns a NaN normal there. GeomGeomCollider (patched C3) must still
// return a unit normal (the world +z fallback) and a usable polytope Jacobian,
// and keep the true normal once the box separates.
TEST(LLMC3Controller, DegenerateContactNormalFallsBackToVertical) {
  const std::string wall_obj =
      std::string(std::getenv("TEST_TMPDIR")) + "/wall.obj";
  {
    std::ofstream obj(wall_obj);
    obj << "v 0 -0.05 -0.05\nv 0.1 -0.05 -0.05\nv 0.1 0.05 -0.05\n"
           "v 0 0.05 -0.05\nv 0 -0.05 0.05\nv 0.1 -0.05 0.05\n"
           "v 0.1 0.05 0.05\nv 0 0.05 0.05\n"
           "f 1 3 2\nf 1 4 3\nf 5 6 7\nf 5 7 8\nf 1 2 6\nf 1 6 5\n"
           "f 2 3 7\nf 2 7 6\nf 3 4 8\nf 3 8 7\nf 4 1 5\nf 4 5 8\n";
  }
  drake::systems::DiagramBuilder<double> builder;
  auto [plant, scene_graph] =
      drake::multibody::AddMultibodyPlantSceneGraph(&builder, 0.0);
  const CoulombFriction<double> friction(0.5, 0.5);
  const GeometryId wall = plant.RegisterCollisionGeometry(
      plant.world_body(), RigidTransformd(), Convex(wall_obj), "wall",
      friction);
  const auto& cube = plant.AddRigidBody(
      "cube", SpatialInertia<double>::SolidBoxWithMass(1, 0.08, 0.08, 0.08));
  const GeometryId box = plant.RegisterCollisionGeometry(
      cube, RigidTransformd(), Box(0.08, 0.08, 0.08), "cube", friction);
  plant.Finalize();
  auto diagram = builder.Build();
  auto context = diagram->CreateDefaultContext();
  auto& plant_context = plant.GetMyMutableContextFromRoot(context.get());
  c3::multibody::GeomGeomCollider<double> collider(
      plant, SortedPair<GeometryId>(box, wall));

  // Flush: the cube's +x face lies exactly on the wall's x = 0 face.
  plant.SetFreeBodyPose(&plant_context, cube,
                        RigidTransformd(Eigen::Vector3d(-0.04, 0, 0)));
  const auto flush = collider.GetGeometryQueryResult(plant_context);
  EXPECT_TRUE(flush.nhat_BA_W.isApprox(Eigen::Vector3d::UnitZ()));
  const auto [phi, J] = collider.EvalPolytope(plant_context, 2);
  EXPECT_TRUE(J.allFinite());

  // Separated by 1 mm: the true normal is along x, and unit length.
  plant.SetFreeBodyPose(&plant_context, cube,
                        RigidTransformd(Eigen::Vector3d(-0.041, 0, 0)));
  const auto apart = collider.GetGeometryQueryResult(plant_context);
  EXPECT_NEAR(apart.nhat_BA_W.norm(), 1.0, 1e-12);
  EXPECT_NEAR(std::abs(apart.nhat_BA_W.x()), 1.0, 1e-9);
}

}  // namespace
}  // namespace systems
}  // namespace dairlib
