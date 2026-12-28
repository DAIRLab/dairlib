#pragma once

#include <algorithm>
#include <cmath>

#include <Eigen/Dense>

#include "drake/common/drake_throw.h"

namespace dairlib {
namespace systems {

/// T-090: the shape of the end effector's tip: a sphere, or a horizontal
/// roller with round ends (a capsule).  The roller is the sphere swept along
/// its axis, a horizontal segment through the tool's center, so every rule for
/// the sphere carries over by measuring from the closest point of the axis, or
/// by taking the extreme over spheres along it.  The end effector does not
/// rotate, so the axis is fixed in the world frame.
class Tool {
 public:
  /// A radius [m] alone is a sphere; `half_length` [m] is half the length of the
  /// axis (without the round ends) and `yaw` [rad] its direction from world x.
  Tool(double radius, double half_length = 0, double yaw = 0)  // NOLINT
      : radius_(radius),
        half_length_(half_length),
        axis_(std::cos(yaw), std::sin(yaw), 0) {
    DRAKE_THROW_UNLESS(radius > 0 && half_length >= 0);
    constexpr double kSpacing = 0.005;  // [m]
    const int n = static_cast<int>(std::ceil(2 * half_length / kSpacing));
    centers_ = Eigen::Matrix3Xd::Zero(3, n + 1);
    for (int i = 0; n > 0 && i <= n; i++) {
      centers_.col(i) = half_length * (2.0 * i / n - 1) * axis_;
    }
  }

  double radius() const { return radius_; }
  double half_length() const { return half_length_; }
  const Eigen::Vector3d& axis() const { return axis_; }
  bool is_sphere() const { return half_length_ == 0; }

  /// Centers of spheres of this radius, relative to the tool's center, whose
  /// union is the tool to within 0.2 mm (one sphere at zero for a sphere).
  const Eigen::Matrix3Xd& centers() const { return centers_; }

  /// The point of the axis closest to q, both relative to the tool's center.
  Eigen::Vector3d AxisPoint(const Eigen::Vector3d& q) const {
    if (is_sphere()) return Eigen::Vector3d::Zero();
    return std::clamp(q.dot(axis_), -half_length_, half_length_) * axis_;
  }

 private:
  double radius_;
  double half_length_;
  Eigen::Vector3d axis_;
  Eigen::Matrix3Xd centers_;
};

}  // namespace systems
}  // namespace dairlib
