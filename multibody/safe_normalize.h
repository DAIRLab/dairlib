#pragma once

#include <cmath>

#include <Eigen/Core>

namespace dairlib {
namespace multibody {

// Drake's RotationMatrix::MakeFromOneVector requires a finite unit direction.
// Geometry queries can occasionally return a degenerate or non-finite contact
// normal, so never pass one through to Drake's normalization routine.
inline Eigen::Vector3d SafeNormalizedVectorOrUnitZ(
    const Eigen::Vector3d& vector) {
  const double norm = vector.norm();
  if (vector.allFinite() && std::isfinite(norm) && norm >= 1e-10) {
    return vector.normalized();
  }
  return Eigen::Vector3d::UnitZ();
}

}  // namespace multibody
}  // namespace dairlib
