#include "common/quaternion_error_hessian.h"

#include <cmath>

#include <gtest/gtest.h>

namespace dairlib::systems {
namespace {

TEST(QuaternionErrorHessianTest, AlignedAndAntipodalQuaternionsStayFinite) {
  const Eigen::Vector4d target = Eigen::Vector4d(1, 2, -3, 4).normalized();
  const Eigen::Matrix4d expected =
      8 * (Eigen::Matrix4d::Identity() - target * target.transpose());
  for (double sign : {-1., 1.}) {
    const Eigen::MatrixXd hessian =
        hessian_of_squared_quaternion_angle_difference(sign * target, target);
    ASSERT_TRUE(hessian.allFinite());
    EXPECT_TRUE(hessian.isApprox(expected, 1e-10));
  }
}

TEST(QuaternionErrorHessianTest, ZeroErrorLimitMatchesNumericalCurvature) {
  const Eigen::Vector4d target = Eigen::Vector4d(1, 2, -3, 4).normalized();
  const Eigen::MatrixXd hessian =
      hessian_of_squared_quaternion_angle_difference(target, target);
  const auto squared_angle = [&target](const Eigen::Vector4d& q) {
    const Eigen::Vector4d unit = q.normalized();
    const double cosine = unit.dot(target);
    const double sine = (unit - cosine * target).norm();
    return 4 * std::pow(std::atan2(sine, std::abs(cosine)), 2);
  };
  const double step = 1e-4;
  for (int i = 0; i < 4; ++i) {
    for (int j = 0; j < 4; ++j) {
      const Eigen::Vector4d di = step * Eigen::Vector4d::Unit(i);
      const Eigen::Vector4d dj = step * Eigen::Vector4d::Unit(j);
      const double numerical =
          (squared_angle(target + di + dj) - squared_angle(target + di - dj) -
           squared_angle(target - di + dj) + squared_angle(target - di - dj)) /
          (4 * step * step);
      EXPECT_NEAR(hessian(i, j), numerical, 1e-6);
    }
  }
}

TEST(QuaternionErrorHessianTest, NearAlignmentAndQuaternionSignAreContinuous) {
  const Eigen::Vector4d target(1, 0, 0, 0);
  for (double angle : {1e-8, 1e-5, 1e-3, 0.2}) {
    const Eigen::Vector4d current(std::cos(angle / 2), 0, 0, std::sin(angle / 2));
    const Eigen::MatrixXd hessian =
        hessian_of_squared_quaternion_angle_difference(current, target);
    ASSERT_TRUE(hessian.allFinite());
    EXPECT_TRUE(hessian.isApprox(
        hessian_of_squared_quaternion_angle_difference(current, -target), 1e-10));
  }
}

}  // namespace
}  // namespace dairlib::systems
