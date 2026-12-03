#pragma once

#include <memory>
#include <string>
#include <vector>

#include "dairlib/lcmt_c3_state.hpp"
#include "drake/geometry/meshcat.h"
#include "drake/math/rigid_transform.h"
#include "drake/systems/framework/leaf_system.h"

namespace dairlib::systems {

/// Draws each object at its final goal pose as a copy of the object's visual
/// geometry with opacity `alpha` (scale it further with Meshcat's
/// "modulated_opacity" property on `path`).
///
/// The input is the controller's final-target lcmt_c3_state, laid out as
/// [actor (object_start entries: 3 for one end effector, 9 for the Trifinger's
/// fingertips), then per object: quaternion wxyz (4), position (3)].
/// Meshcat paths: `path` / <object index> (shrunk to nothing until its first
/// valid goal, HideByScale) / fill. "visible" is never set: the checkboxes
/// are the user's.
class GoalObjectGhost final : public drake::systems::LeafSystem<double> {
 public:
  /// `model_files` are resolved paths of the objects' visual models.
  GoalObjectGhost(std::shared_ptr<drake::geometry::Meshcat> meshcat,
                  const std::vector<std::string>& model_files,
                  const std::string& path = "goal_object",
                  double alpha = 1.0, double publish_period = 1.0 / 30.0,
                  int object_start = 3);

  void Draw(const lcmt_c3_state& final_target) const;
  // Draws object `i` at goal pose X_WO (for state layouts Draw cannot parse).
  void DrawPose(int i, const drake::math::RigidTransformd& X_WO) const;
  // Hides the goal until the next valid one (e.g. on an experiment restart).
  void Reset() const;

 private:
  drake::systems::EventStatus Publish(
      const drake::systems::Context<double>& context) const;

  std::shared_ptr<drake::geometry::Meshcat> meshcat_;
  std::string path_;
  int num_objects_;
  int object_start_;
};

}  // namespace dairlib::systems
