#include "multibody/safe_normalize.h"

#include <limits>

#include <gtest/gtest.h>

namespace dairlib {
namespace multibody {
namespace {

TEST(SafeNormalizeTest, NormalizesFiniteNonzeroVector) {
  const Eigen::Vector3d result =
      SafeNormalizedVectorOrUnitZ(Eigen::Vector3d(3.0, 0.0, 4.0));
  EXPECT_TRUE(result.isApprox(Eigen::Vector3d(0.6, 0.0, 0.8)));
}

TEST(SafeNormalizeTest, FallsBackForZeroOrNonFiniteVector) {
  EXPECT_EQ(SafeNormalizedVectorOrUnitZ(Eigen::Vector3d::Zero()),
            Eigen::Vector3d::UnitZ());
  EXPECT_EQ(SafeNormalizedVectorOrUnitZ(Eigen::Vector3d(
                std::numeric_limits<double>::quiet_NaN(), 0.0, 0.0)),
            Eigen::Vector3d::UnitZ());
}

}  // namespace
}  // namespace multibody
}  // namespace dairlib
