#include "examples/deform/ninth_vertex.h"

#include <cmath>

#include <gtest/gtest.h>

namespace dairlib {
namespace systems {
namespace {

using Eigen::Matrix3Xd;
using Eigen::Matrix4Xi;
using Eigen::Vector3d;

// The 8 support directions and 5 tetrahedra of reduced_model_params.yaml.
Matrix3Xd Directions() {
  Matrix3Xd d(3, 8);
  d << 1, -1, -1, 1, 1, -1, -1, 1,  //
      1, 1, -1, -1, 1, 1, -1, -1,   //
      1, 1, 1, 1, -1, -1, -1, -1;
  return d;
}
Matrix4Xi Tets() {
  Matrix4Xi t(4, 5);
  t << 2, 0, 0, 0, 0,  //
      5, 2, 2, 1, 4,   //
      7, 7, 5, 5, 7,   //
      6, 3, 7, 2, 5;
  return t;
}

class NinthVertexTest : public ::testing::Test {
 protected:
  NinthVertexTest()
      : topo_(NinthVertexTopology::FromTetrahedra(Directions(), Tets())),
        nodes_(0.03 * Directions()) {}
  // One "particle" at p, plus distant decoys.
  Matrix3Xd Particles(const Vector3d& p) {
    Matrix3Xd x(3, 3);
    x.col(0) = p;
    x.col(1) = Vector3d(1, 1, 1);
    x.col(2) = Vector3d(-1, -1, -1);
    return x;
  }
  NinthVertexTopology topo_;
  Matrix3Xd nodes_;
};

TEST_F(NinthVertexTest, TwelveBoundaryTrianglesInSixFaces) {
  ASSERT_EQ(topo_.boundary_triangles.size(), 12);
  for (int i = 0; i < 12; i++) EXPECT_EQ(topo_.partner[topo_.partner[i]], i);
}

TEST_F(NinthVertexTest, BulgeAndDentVolumesMatchT005) {
  // 6 cm cube = 216 cm^3; p 1.5 cm above the top face adds a pyramid of
  // 36 * 1.5 / 3 = 18 cm^3; 2 cm below removes 24 cm^3.
  const std::vector<std::pair<double, double>> cases = {
      {0.045, 234.0}, {0.03, 216.0}, {0.01, 192.0}};
  for (const auto& [z, expected_cm3] : cases) {
    const Vector3d p(0.005, -0.004, z);
    const auto att = AttachNinthVertex(topo_, nodes_, Particles(p), p);
    EXPECT_EQ(att.particle_index, 0);
    // Top face = nodes 0-3 (z = +).
    for (int n : att.face_nodes) EXPECT_LT(n, 4);
    EXPECT_NEAR(ShapeVolumeWithNinthVertex(nodes_, Tets(), att) * 1e6,
                expected_cm3, 1e-6);
    const double sign = z > 0.03 ? 1 : (z < 0.03 ? -1 : 0);
    for (double v : att.signed_volumes) {
      if (sign != 0) {
        EXPECT_GT(sign * v, 0);
      }
    }
  }
}

TEST_F(NinthVertexTest, PicksTheFaceTheEndEffectorIsOver) {
  // EE in front of the x+ face (nodes 0, 3, 4, 7): the closest particle is
  // on that face.
  const Vector3d p(0.03, 0.01, -0.005);
  Matrix3Xd particles(3, 2);
  particles.col(0) = p;
  particles.col(1) = Vector3d(-0.03, 0, 0);
  const auto att =
      AttachNinthVertex(topo_, nodes_, particles, Vector3d(0.08, 0.01, 0));
  EXPECT_EQ(att.particle_index, 0);
  std::array<int, 4> expected = {0, 3, 4, 7};
  EXPECT_EQ(att.face_nodes, expected);
}

TEST_F(NinthVertexTest, DynamicsArePositiveEvenForAFlatAttachment) {
  const Vector3d p(0.005, -0.004, 0.03);  // on the face: zero volume
  const auto att = AttachNinthVertex(topo_, nodes_, Particles(p), p);
  const auto conn = NinthVertexDynamics(att, nodes_, 2e4 * 8, 1e3 * 8, 1000,
                                        1e-7, 0.005,
                                        SpringConstantMethods::kLloydEtAl);
  for (int c = 0; c < 4; c++) {
    EXPECT_GT(conn.spring_constants[c], 0);
    EXPECT_GT(conn.yield_forces[c], 0);
    EXPECT_GT(conn.rest_lengths[c], 0);
  }
  EXPECT_DOUBLE_EQ(conn.mass, 0.005);
  // The diagonal's two corners belong to both pyramids: twice the stiffness.
  std::vector<double> k(conn.spring_constants.begin(),
                        conn.spring_constants.end());
  std::sort(k.begin(), k.end());
  EXPECT_NEAR(k[3], 2 * k[0], 1e-9 * k[3]);
}

TEST_F(NinthVertexTest, PAtACornerKeepsPositiveYieldForces) {
  // The closest particle to an EE near a corner is often the corner node
  // itself, which makes one p connection zero length.
  const Vector3d p = nodes_.col(0);
  const auto att = AttachNinthVertex(topo_, nodes_, Particles(p), p);
  const auto conn = NinthVertexDynamics(att, nodes_, 2e4 * 8, 1e3 * 8, 1000,
                                        1e-6, 0.01,
                                        SpringConstantMethods::kVanGelder);
  for (int c = 0; c < 4; c++) {
    EXPECT_GT(conn.yield_forces[c], 0);
    EXPECT_TRUE(std::isfinite(conn.spring_constants[c]));
  }
}

TEST_F(NinthVertexTest, DentJointsResistTheFaceNormalWithTheGivenYield) {
  // p on the middle of the top face (z = +0.03): the dent joints go to the
  // 4 bottom nodes, and their yields' normal components sum to dent_yield.
  const Vector3d p(0, 0, 0.03);
  const auto att = AttachNinthVertex(topo_, nodes_, Particles(p), p);
  auto conn = NinthVertexDynamics(att, nodes_, 2e4, 1e3, 1000, 1e-6, 0.01,
                                  SpringConstantMethods::kVanGelder);
  const double mass = conn.mass;
  ApplyNinthVertexDentJoints(att, nodes_, 2.2, 2e4, 1e3, 0.01, &conn);
  double normal = 0;
  for (int c = 0; c < 4; c++) {
    const Vector3d e = nodes_.col(conn.nodes[c]) - p;
    EXPECT_LT(nodes_(2, conn.nodes[c]), 0);  // a bottom node
    EXPECT_NEAR(conn.rest_lengths[c], e.norm(), 1e-12);
    EXPECT_NEAR(conn.spring_constants[c],
                conn.yield_forces[c] * 2e4 / (e.norm() * 1e3), 1e-9);
    normal += conn.yield_forces[c] * std::abs(e.normalized()(2));
  }
  EXPECT_NEAR(normal, 2.2, 1e-9);
  EXPECT_EQ(conn.mass, mass);
}

// T-060
TEST(ToolContactAreaTest, GrowsWithDepthUpToTheCrossSection) {
  // Dough filling x >= 0, 2.5 mm particle spacing; the sphere moves along +x.
  std::vector<Eigen::Vector3d> points;
  for (double x = 0; x < 0.06; x += 0.0025) {
    for (double y = -0.03; y <= 0.03; y += 0.0025) {
      for (double z = -0.03; z <= 0.03; z += 0.0025) {
        points.emplace_back(x, y, z);
      }
    }
  }
  const Eigen::Matrix3Xd P =
      Eigen::Map<Eigen::Matrix3Xd>(points[0].data(), 3, points.size());
  const double r = 0.0195, cross_section = M_PI * r * r;
  const Eigen::Vector3d dir(1, 0, 0);
  const auto area = [&](double depth) {
    return ToolContactArea(P, Eigen::Vector3d(depth - r, 0, 0), dir, r);
  };
  EXPECT_EQ(area(-0.001), 0);
  // Sphere cap: pi (2 r d - d^2).
  for (double d : {0.004, 0.008, 0.012}) {
    EXPECT_NEAR(area(d), M_PI * (2 * r * d - d * d), 0.12 * cross_section);
  }
  EXPECT_NEAR(area(0.022), cross_section, 0.1 * cross_section);
}

// T-090
TEST(ToolContactAreaTest, RollerIsAStadiumAlongItsAxis) {
  std::vector<Eigen::Vector3d> points;
  for (int i = -24; i <= 24; i++) {
    for (int j = -24; j <= 24; j++) {
      for (int k = 0; k <= 20; k++) {
        points.push_back(0.0025 * Eigen::Vector3d(i, j, -k));
      }
    }
  }
  const Eigen::Matrix3Xd P =
      Eigen::Map<Eigen::Matrix3Xd>(points[0].data(), 3, points.size());
  const double r = 0.0195, length = 0.04;
  const Tool roller(r, length / 2, M_PI / 2);  // along y
  const Eigen::Vector3d down(0, 0, -1);
  // Pressed deeper than its radius: the full cross-section.
  const double full = M_PI * r * r + 2 * r * length;
  EXPECT_NEAR(ToolContactArea(P, Eigen::Vector3d(0, 0, -0.002), down, roller),
              full, 0.1 * full);
  // A shallow dent of depth d: 2 sqrt(2 r d) wide, and a sphere cap at the ends.
  const double d = 0.006, half = std::sqrt(2 * r * d - d * d);
  EXPECT_NEAR(ToolContactArea(P, Eigen::Vector3d(0, 0, r - d), down, roller),
              2 * half * length + M_PI * half * half, 0.15 * full);
  // Moved along its axis, it has the front of a sphere.
  EXPECT_NEAR(
      ToolContactArea(P, Eigen::Vector3d(0, -0.03, -0.025),
                      Eigen::Vector3d(0, 1, 0), roller),
      M_PI * r * r, 0.1 * M_PI * r * r);
  EXPECT_EQ(ToolContactArea(P, Eigen::Vector3d(0, 0, r + 0.001), down, roller),
            0);
}

TEST_F(NinthVertexTest, RollerAttachesAtTheMiddleOfTheContact) {
  // Dough particles in a row along y under the roller; one is slightly higher.
  Eigen::Matrix3Xd particles(3, 9);
  for (int j = 0; j < 9; j++) {
    particles.col(j) << 0, 0.005 * (j - 4), 0.02 + (j == 0 ? 1e-5 : 0);
  }
  const Eigen::Vector3d center(0, 0, 0.05);
  const Tool roller(0.0195, 0.03, M_PI / 2);
  const auto soft = AttachNinthVertex(topo_, nodes_, particles, center, 0.004,
                                      roller);
  EXPECT_NEAR(soft.tool_point(1), 0, 1e-4);
  EXPECT_NEAR(soft.p(1), 0, 1e-4);
  EXPECT_NEAR(soft.p(2), 0.02, 1e-3);
  const auto hard = AttachNinthVertex(topo_, nodes_, particles, center, 0,
                                      roller);
  EXPECT_NEAR(hard.p(1), -0.02, 1e-12);
  EXPECT_NEAR(hard.tool_point(1), -0.02, 1e-12);
  // Beyond the end of the axis, distances are to its end.
  const auto end = AttachNinthVertex(topo_, nodes_, particles.col(8),
                                     Eigen::Vector3d(0, -0.05, 0.02), 0.004,
                                     roller);
  EXPECT_NEAR(end.tool_point(1), -0.02, 1e-12);
}

TEST_F(NinthVertexTest, SoftPKeepsTheDistanceAndAveragesTheDirection) {
  Eigen::Matrix3Xd particles(3, 2);
  particles.col(0) << 0.05, 0.01, 0;
  particles.col(1) << 0.05, -0.0101, 0;
  const Eigen::Vector3d query(0.08, 0, 0);
  const auto hard = AttachNinthVertex(topo_, nodes_, particles, query);
  const auto soft =
      AttachNinthVertex(topo_, nodes_, particles, query, 0.004);
  EXPECT_NEAR((soft.p - query).norm(), (hard.p - query).norm(), 1e-12);
  EXPECT_NEAR(hard.p(1), 0.01, 1e-12);
  EXPECT_NEAR(soft.p(1), 0, 2e-4);
}

TEST(ClosestPointOnBoxSurfaceTest, OutsideClampsInsideGoesToNearestFace) {
  const Vector3d lo(0, 0, 0), hi(1, 2, 3);
  EXPECT_TRUE(ClosestPointOnBoxSurface(lo, hi, Vector3d(0.5, 1, 5))
                  .isApprox(Vector3d(0.5, 1, 3)));
  EXPECT_TRUE(ClosestPointOnBoxSurface(lo, hi, Vector3d(-1, 3, 1))
                  .isApprox(Vector3d(0, 2, 1)));
  // Inside: nearest face is x = 1 (distance 0.1).
  EXPECT_TRUE(ClosestPointOnBoxSurface(lo, hi, Vector3d(0.9, 1, 1.5))
                  .isApprox(Vector3d(1, 1, 1.5)));
}

}  // namespace
}  // namespace systems
}  // namespace dairlib
