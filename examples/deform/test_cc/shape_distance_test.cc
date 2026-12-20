#include "examples/deform/shape_distance.h"

#include <cmath>

#include <gtest/gtest.h>

namespace dairlib {
namespace systems {
namespace {

using Eigen::Matrix3Xd;
using Eigen::Matrix4Xi;
using Eigen::Vector3d;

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

class ShapeDistanceTest : public ::testing::Test {
 protected:
  ShapeDistanceTest()
      : topo_(NinthVertexTopology::FromTetrahedra(Directions(), Tets())),
        center_(0.38, 0.25, 0.13),
        nodes_((0.03 * Directions()).colwise() + center_),
        target_(nodes_) {}
  double RmsMm(const Matrix3Xd& nodes, const Vector3d* p = nullptr) const {
    return 1e3 * std::sqrt(
                     target_.ShapeDistance(ReducedSurfaceTriangles(topo_, nodes, p)));
  }
  NinthVertexTopology topo_;
  Vector3d center_;
  Matrix3Xd nodes_;
  BoxShapeTarget target_;
};

TEST_F(ShapeDistanceTest, ZeroAtTheTarget) {
  EXPECT_NEAR(RmsMm(nodes_), 0, 1e-9);
  // p on the face leaves the shape unchanged.
  const Vector3d p = center_ + Vector3d(0.005, -0.004, 0.03);
  EXPECT_NEAR(RmsMm(nodes_, &p), 0, 1e-6);
}

TEST_F(ShapeDistanceTest, TentHasTheSignedVolumeShape) {
  const Vector3d p = center_ + Vector3d(0, 0, 0.04);  // 1 cm bulge
  const auto tris = ReducedSurfaceTriangles(topo_, nodes_, &p);
  ASSERT_EQ(tris.size(), 14);
  double volume = 0;  // divergence theorem
  for (const auto& t : tris) {
    volume += t.col(0).dot(t.col(1).cross(t.col(2))) / 6.0;
  }
  EXPECT_NEAR(volume * 1e6, 228.0, 1e-6);  // 216 + 36 * 1 / 3
}

TEST_F(ShapeDistanceTest, MatchesThePythonPrototype) {
  // Values from analysis/shape_distance.py (same quadrature; the box faces
  // are split differently there, so allow 2%).
  const Vector3d bulge = center_ + Vector3d(0, 0, 0.04);
  const Vector3d dent = center_ + Vector3d(0, 0, 0.02);
  EXPECT_NEAR(RmsMm(nodes_, &bulge), 2.3217, 0.05);
  EXPECT_NEAR(RmsMm(nodes_, &dent), 2.3217, 0.05);
  Matrix3Xd shifted = nodes_.colwise() + Vector3d(0.005, 0, 0);
  EXPECT_NEAR(RmsMm(shifted), 3.8433, 0.08);
}

TEST(PointTriangleDistanceTest, RegionsAndBox) {
  Eigen::Matrix3d t;
  t << 0, 1, 0,  //
      0, 0, 1,   //
      0, 0, 0;
  EXPECT_NEAR(PointTriangleDistance(Vector3d(0.2, 0.2, 2), t), 2, 1e-12);
  EXPECT_NEAR(PointTriangleDistance(Vector3d(-1, 0, 0), t), 1, 1e-12);
  EXPECT_NEAR(PointTriangleDistance(Vector3d(1, 1, 0), t), std::sqrt(0.5),
              1e-12);
  const Vector3d lo(0, 0, 0), hi(1, 1, 1);
  EXPECT_NEAR(BoxSignedDistance(Vector3d(0.5, 0.5, 0.9), lo, hi), -0.1, 1e-12);
  EXPECT_NEAR(BoxSignedDistance(Vector3d(2, 0.5, 0.5), lo, hi), 1, 1e-12);
}

}  // namespace
}  // namespace systems
}  // namespace dairlib
