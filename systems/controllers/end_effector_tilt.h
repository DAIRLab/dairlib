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

/// Horizontal footprint (world-frame axis-aligned rectangle) of fixed
/// environment geometry, e.g. block_ramp's ramp, that the flange should lean
/// away from while the end effector is within near_distance of it.
struct TiltFootprint {
  Eigen::Vector2d min;
  Eigen::Vector2d max;
  double near_distance;
};

/// Unit horizontal direction from the footprint's nearest edge to the end
/// effector while it is outside the footprint and within near_distance;
/// zero otherwise (far away, or over the footprint, where it is undefined).
inline Eigen::Vector3d AwayFromFootprint(const Eigen::Vector3d& position,
                                         const TiltFootprint& footprint) {
  const Eigen::Vector2d nearest =
      position.head<2>().cwiseMax(footprint.min).cwiseMin(footprint.max);
  const Eigen::Vector2d away = position.head<2>() - nearest;
  const double distance = away.norm();
  if (distance < 1e-9 || distance > footprint.near_distance)
    return Eigen::Vector3d::Zero();
  return Eigen::Vector3d(away.x() / distance, away.y() / distance, 0);
}

/// Lean for TiltEndEffectorToward: away from the object, plus away from the
/// footprint when the end effector is near it (equal weights, so leaning
/// away from an object on one side and the footprint on the other cancels to
/// a vertical flange).
inline Eigen::Vector3d TiltLeanAway(
    const Eigen::Vector3d& position, const Eigen::Vector3d& object,
    const std::optional<TiltFootprint>& footprint) {
  Eigen::Vector3d lean(position.x() - object.x(), position.y() - object.y(), 0);
  if (lean.norm() > 1e-9) lean.normalize();
  if (footprint.has_value()) lean += AwayFromFootprint(position, *footprint);
  return lean;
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
