#pragma once

#include "dairlib/lcmt_object_state.hpp"
#include "multibody/multipose_visualizer.h"
#include "systems/visualization/meshcat_hide.h"
#include "drake/systems/framework/leaf_system.h"

namespace dairlib::systems {

/// Draws the controller's published noisy measurement, never a resampled pose.
/// Supports either a diagram input port or explicit Draw calls in an LCM loop.
/// Without a valid measurement it is shrunk to nothing (HideByScale); its
/// "visible" checkbox is left to the user.
class NoisyObjectStateVisualizer final
    : public drake::systems::LeafSystem<double> {
 public:
  NoisyObjectStateVisualizer(
      std::shared_ptr<drake::geometry::Meshcat> meshcat,
      const std::string& model_file, const std::string& path,
      double publish_period = 1.0 / 30.0,
      bool preserve_model_colors = false)
      : meshcat_(std::move(meshcat)), path_(path),
        visualizer_(model_file, 1, Eigen::VectorXd::Constant(1, .35), "",
                    meshcat_, path,
                    preserve_model_colors ? Eigen::VectorXd()
                                          : Eigen::VectorXd(Eigen::Vector3d(1, .55, 0)),
                    path) {
    DeclareAbstractInputPort("noisy_object_state",
                             drake::Value<lcmt_object_state>{});
    DeclarePeriodicPublishEvent(publish_period, 0,
                               &NoisyObjectStateVisualizer::Publish);
    // Drake's MeshcatVisualizer sets the path's "visible" on its first
    // draw: do that now, at creation, never after the user may have
    // unchecked it.
    Eigen::VectorXd identity = Eigen::VectorXd::Zero(7);
    identity[0] = 1;
    visualizer_.DrawPoses(identity);
    HideByScale(meshcat_.get(), path_);
  }

  void Draw(const lcmt_object_state& message) const {
    bool valid = message.position.size() == 7;
    Eigen::VectorXd pose;
    if (valid) {
      pose = Eigen::Map<const Eigen::VectorXd>(message.position.data(), 7);
      valid = pose.allFinite() && pose.head<4>().norm() > 1e-8;
    }
    if (!valid) {
      // No (or no longer a) measurement, e.g. a run without pose noise.
      if (has_measurement_) Reset();
      return;
    }
    pose.head<4>().normalize();
    visualizer_.DrawPoses(pose);
    if (!has_measurement_)
      meshcat_->SetTransform(path_, drake::math::RigidTransformd());
    has_measurement_ = true;
  }

  // Shrinks the overlay away until the next valid measurement.
  void Reset() const {
    has_measurement_ = false;
    HideByScale(meshcat_.get(), path_);
  }

 private:
  drake::systems::EventStatus Publish(
      const drake::systems::Context<double>& context) const {
    Draw(get_input_port().Eval<lcmt_object_state>(context));
    return drake::systems::EventStatus::Succeeded();
  }

  std::shared_ptr<drake::geometry::Meshcat> meshcat_;
  std::string path_;
  mutable bool has_measurement_ = false;
  mutable multibody::MultiposeVisualizer visualizer_;
};

}  // namespace dairlib::systems
