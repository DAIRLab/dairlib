#include "examples/deform/depth_observation.h"

#include <gtest/gtest.h>

namespace dairlib {
namespace systems {
namespace {

using Eigen::Matrix3Xd;
using Eigen::Vector3d;

const Vector3d kAway(0.4, 0.1, 0.5);

// 8 x 8 x 8 particles, 7.5 mm apart: a 6 cm cube on the table.
Matrix3Xd Cube() {
  Matrix3Xd P(3, 512);
  int n = 0;
  for (int i = 0; i < 8; i++)
    for (int j = 0; j < 8; j++)
      for (int k = 0; k < 8; k++)
        P.col(n++) = Vector3d(0.45, 0, 0.1) +
                     0.0075 * Vector3d(i - 3.5, j - 3.5, k + 0.5);
  return P;
}

GTEST_TEST(DepthObservationTest, FillsTheCube) {
  DepthObservation camera({});
  const Matrix3Xd Q = camera.Update(Cube(), kAway);
  EXPECT_NEAR(Q.cols(), 512, 130);
  EXPECT_LT((Q.rowwise().mean() - Cube().rowwise().mean()).norm(), 2e-3);
  EXPECT_NEAR(Q.row(2).maxCoeff(), Cube().row(2).maxCoeff(), 3e-3);
  EXPECT_GT(Q.row(2).minCoeff(), 0.1);
}

// Wherever the cube stands on the grid of the image, the cloud is not shifted.
GTEST_TEST(DepthObservationTest, KeepsCentroidAndVolume) {
  double worst = 0;
  int fewest = 1000, most = 0;
  for (int i = 0; i < 8; i++) {
    for (int j = 0; j < 8; j++) {
      const Vector3d shift(i * 0.00092, j * 0.00092, 0);
      const Matrix3Xd P = Cube().colwise() + shift;
      DepthObservation camera({});
      const Matrix3Xd Q = camera.Update(P, kAway);
      worst = std::max(worst, (Q.rowwise().mean() - P.rowwise().mean())
                                  .head<2>().norm());
      fewest = std::min<int>(fewest, Q.cols());
      most = std::max<int>(most, Q.cols());
    }
  }
  EXPECT_LT(worst, 1.5e-3);
  EXPECT_LT(most, 1.1 * fewest);
}

GTEST_TEST(DepthObservationTest, RemembersWhatTheToolHides) {
  DepthObservation camera({});
  camera.Update(Cube(), kAway);
  const double seen = camera.heights().sum();
  // The tool touches the top: nothing changes under it.
  const Vector3d touching(0.45, 0, 0.1 + 0.0645 + 0.0195);
  camera.Update(Cube(), touching);
  EXPECT_NEAR(camera.heights().sum(), seen, 0.01 * seen);
  // It sinks in by 2 cm: the hidden part cannot be higher than the sphere.
  const Vector3d deep = touching - Vector3d(0, 0, 0.022);
  const Matrix3Xd Q = camera.Update(Cube(), deep);
  EXPECT_LT(camera.heights().sum(), 0.95 * seen);
  for (int k = 0; k < Q.cols(); k++) {
    EXPECT_GT((Q.col(k) - deep).norm(), 0.0195 - 1e-3);
  }
  // A tool that was there from the start hides material nobody has seen.
  DepthObservation late({});
  late.Update(Cube(), touching);
  EXPECT_LT(late.heights().sum(), 0.8 * seen);
}

GTEST_TEST(DepthObservationTest, NoiseIsRepeatable) {
  DepthObservationParams params;
  params.noise = 0.002;
  DepthObservation a(params), b(params), clean({});
  const Matrix3Xd A = a.Update(Cube(), kAway), B = b.Update(Cube(), kAway);
  ASSERT_EQ(A.cols(), B.cols());
  EXPECT_EQ((A - B).norm(), 0);
  clean.Update(Cube(), kAway);
  const double rms =
      std::sqrt((a.heights() - clean.heights()).squaredNorm() /
                (clean.heights().array() > 0).count());
  EXPECT_NEAR(rms, 0.002, 4e-4);
}

}  // namespace
}  // namespace systems
}  // namespace dairlib
