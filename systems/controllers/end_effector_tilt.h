#pragma once

#include <optional>
#include <vector>

#include <Eigen/Dense>

#include "drake/common/drake_throw.h"

namespace dairlib {
namespace systems {

/// Orientation of the end-effector frame that tilts its +z axis (from the
/// contact ball toward the flange) by `angle` radians toward the horizontal
/// part of `lean`. Identity when `lean` has no horizontal part.
inline Eigen::Quaterniond TiltEndEffectorToward(const Eigen::Vector3d& lean,
                                                double angle) {
  const Eigen::Vector3d horizontal(lean.x(), lean.y(), 0);
  if (horizontal.norm() < 1e-9) return Eigen::Quaterniond::Identity();
  // Rotating +z about z x d moves it toward d.
  const Eigen::Vector3d axis =
      Eigen::Vector3d::UnitZ().cross(horizontal.normalized());
  return Eigen::Quaterniond(Eigen::AngleAxisd(angle, axis));
}

/// Rough reachability heuristic for the tilt: true unless `radius_limits`
/// ([r_min, r_max], horizontal distance from the robot base at the world
/// origin) is given and the end-effector position lies outside it. Near the
/// arm's inner and outer reach, tilting risks self-collision and joint limits.
inline bool TiltAllowedAtRadius(
    const Eigen::Vector3d& position,
    const std::optional<std::vector<double>>& radius_limits) {
  if (!radius_limits.has_value()) return true;
  DRAKE_THROW_UNLESS(radius_limits->size() == 2 &&
                     (*radius_limits)[0] <= (*radius_limits)[1]);
  const double r = position.head<2>().norm();
  return r >= (*radius_limits)[0] && r <= (*radius_limits)[1];
}

}  // namespace systems
}  // namespace dairlib
