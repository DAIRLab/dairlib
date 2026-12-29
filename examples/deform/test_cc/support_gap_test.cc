#include <cmath>
#include <optional>

#include <gtest/gtest.h>

#include "examples/deform/mpm_model_reducer.h"

namespace dairlib {
namespace systems {
namespace {

using Eigen::Matrix3Xd;
using Eigen::Vector3d;

constexpr double kGap = 0.003;
constexpr double kSpacing = 0.007;

// Nodes i and i + 4 are the upper and the lower node of one corner; corner 0
// is at (+x, +y).
Matrix3Xd Directions() {
  Matrix3Xd d(3, 8);
  d << 1, -1, -1, 1, 1, -1, -1, 1,  //
      1, 1, -1, -1, 1, 1, -1, -1,   //
      1, 1, 1, 1, -1, -1, -1, -1;
  return d;
}

// A slab of 9 x 9 x layers particles standing on z = 0.
std::vector<Vector3d> Slab(int layers) {
  std::vector<Vector3d> points;
  for (int i = -4; i <= 4; i++) {
    for (int j = -4; j <= 4; j++) {
      for (int k = 0; k < layers; k++) {
        points.push_back(kSpacing * Vector3d(i, j, k + 0.5));
      }
    }
  }
  return points;
}

// The slab with one row of particles drawn out of corner 0 at mid-height.
std::vector<Vector3d> SlabWithTongue() {
  std::vector<Vector3d> points = Slab(4);
  for (int i = 1; i <= 4; i++) {
    points.push_back(kSpacing * Vector3d(4 + i, 4 + i, 2));
  }
  return points;
}

Matrix3Xd Nodes(const std::vector<Vector3d>& points,
                std::optional<double> gap) {
  ReducedModelParams params;
  params.reduction_type = kSupportDirections;
  params.support_directions = Directions();
  params.support_softness = 0.003;
  params.support_min_gap = gap;
  params.tetrahedra.resize(4, 5);
  params.tetrahedra << 2, 0, 0, 0, 0,  //
      5, 2, 2, 1, 4,                   //
      7, 7, 5, 5, 7,                   //
      6, 3, 7, 2, 5;
  MpmPointsToTetrahedra reducer(params);

  lcmt_material_points message{};
  message.utime = 1000000;
  message.num_points = points.size();
  for (const Vector3d& p : points) {
    message.points.push_back({static_cast<float>(p.x()),
                              static_cast<float>(p.y()),
                              static_cast<float>(p.z())});
  }
  auto context = reducer.CreateDefaultContext();
  reducer.get_input_port_lcmt_material_points().FixValue(context.get(),
                                                         message);
  const auto& output =
      reducer.get_output_port_lcmt_tetrahedra().Eval<lcmt_tetrahedra>(
          *context);
  EXPECT_EQ(output.num_points, 8);
  Matrix3Xd nodes(3, 8);
  for (int i = 0; i < 8; i++) {
    for (int j = 0; j < 3; j++) nodes(j, i) = output.points[i][j];
  }
  return nodes;
}

double CornerGap(const Matrix3Xd& nodes, int corner) {
  return (nodes.col(corner) - nodes.col(corner + 4)).norm();
}

TEST(SupportGapTest, UnchangedWhenNoNodesAreClose) {
  EXPECT_EQ(Nodes(Slab(4), kGap), Nodes(Slab(4), std::nullopt));
}

TEST(SupportGapTest, SeparatesTheTwoNodesOnATongueOnly) {
  const Matrix3Xd before = Nodes(SlabWithTongue(), std::nullopt);
  const Matrix3Xd after = Nodes(SlabWithTongue(), kGap);
  // The failure this repairs: both nodes sit on the tip of the tongue.
  ASSERT_LT(CornerGap(before, 0), 1e-6);
  EXPECT_GE(CornerGap(after, 0), kGap);
  EXPECT_GT(after(2, 0), after(2, 4));
  for (int i : {1, 2, 3, 5, 6, 7}) EXPECT_EQ(after.col(i), before.col(i));
}

TEST(SupportGapTest, StaysFiniteWhenTheGapCannotBeReached) {
  // One layer of particles: no weight on z can separate the nodes.
  const Matrix3Xd nodes = Nodes(Slab(1), kGap);
  EXPECT_TRUE(nodes.allFinite());
  EXPECT_LT(CornerGap(nodes, 0), kGap);
}

}  // namespace
}  // namespace systems
}  // namespace dairlib
