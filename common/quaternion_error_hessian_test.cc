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
TEST(QuaternionErrorHessianTest, ValueGradientAndHessianAgree) {
  const Eigen::Vector4d target = Eigen::Vector4d(1, 2, -3, 4).normalized();
  for (const Eigen::Vector4d& q :
       {Eigen::Vector4d(0.9, 0.3, -0.2, 0.25), Eigen::Vector4d(-0.2, 0.5, 0.7, 0.4),
        Eigen::Vector4d(1.3, 2.2, -2.9, 4.4)}) {
    // Value: the squared rotation angle between the normalized quaternions.
    const Eigen::Vector4d unit = q.normalized();
    const double angle = 2 * std::acos(std::min(1., std::abs(unit.dot(target))));
    EXPECT_NEAR(squared_quaternion_angle_difference(q, target), angle * angle, 1e-10);
    const Eigen::VectorXd gradient =
        gradient_of_squared_quaternion_angle_difference(q, target);
    const Eigen::MatrixXd hessian =
        hessian_of_squared_quaternion_angle_difference(q, target);
    const double h = 1e-6;
    for (int i = 0; i < 4; ++i) {
      const Eigen::Vector4d e = h * Eigen::Vector4d::Unit(i);
      EXPECT_NEAR(gradient[i],
                  (squared_quaternion_angle_difference(q + e, target) -
                   squared_quaternion_angle_difference(q - e, target)) / (2 * h),
                  1e-6);
      const Eigen::VectorXd column =
          (gradient_of_squared_quaternion_angle_difference(q + e, target) -
           gradient_of_squared_quaternion_angle_difference(q - e, target)) / (2 * h);
      EXPECT_TRUE(column.isApprox(hessian.col(i), 1e-5));
    }
  }
  EXPECT_TRUE(gradient_of_squared_quaternion_angle_difference(target, target).isZero());
}

}  // namespace dairlib::systems
