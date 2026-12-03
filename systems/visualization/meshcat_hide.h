#pragma once

#include <string>

#include <Eigen/Core>

#include "drake/geometry/meshcat.h"

namespace dairlib::systems {

// The "visible" property of a Meshcat path belongs to the user: it is the
// Scene panel's checkbox. Drawers set it at most once, when they create the
// path, and never again; otherwise a box the user unchecked would turn back
// on. To hide a drawing automatically (no data yet, a stale plan, a reset),
// shrink it to nothing with HideByScale; its next SetTransform (any
// RigidTransform) restores it, and the checkbox is untouched.
inline void HideByScale(drake::geometry::Meshcat* meshcat, const std::string& path) {
  Eigen::Matrix4d X = Eigen::Matrix4d::Identity();
  X.topLeftCorner<3, 3>() *= 1e-9;
  meshcat->SetTransform(path, X);
}

}  // namespace dairlib::systems
