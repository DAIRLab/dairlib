#pragma once

#include <array>
#include <memory>
#include <string>

#include "dairlib/lcmt_object_state.hpp"
#include "systems/visualization/meshcat_hide.h"
#include "drake/geometry/meshcat.h"
#include "drake/systems/framework/leaf_system.h"

namespace dairlib::systems {

/// Draws a frame directly from an object's published quaternion and position.
/// It is shrunk to nothing (HideByScale) until the first valid measurement
/// (or with show_on_first_measurement false, hidden by its checkbox once at
/// construction); its "visible" checkbox is otherwise left to the user.
class ObjectStateTriad final : public drake::systems::LeafSystem<double> {
 public:
  ObjectStateTriad(std::shared_ptr<drake::geometry::Meshcat> meshcat,
                   const std::string& path, double alpha = 1.0,
                   double publish_period = 1.0 / 30.0,
                   bool show_on_first_measurement = true)
      : meshcat_(std::move(meshcat)), path_(path),
        show_on_first_measurement_(show_on_first_measurement) {
    using drake::math::RigidTransformd;
    using drake::math::RotationMatrixd;
    const std::array<RotationMatrixd, 3> rotations{
        RotationMatrixd::MakeYRotation(M_PI / 2),
        RotationMatrixd::MakeXRotation(-M_PI / 2), RotationMatrixd()};
    for (int axis = 0; axis < 3; ++axis) {
      const std::string name = path_ + "/" + "xyz"[axis] + "-axis";
      meshcat_->SetObject(name, drake::geometry::Cylinder(.005, .1),
                         drake::geometry::Rgba(axis == 0, axis == 1, axis == 2,
                                               alpha));
      meshcat_->SetTransform(
          name, RigidTransformd(rotations[axis], .05 * Eigen::Vector3d::Unit(axis)));
    }
    if (show_on_first_measurement_) HideByScale(meshcat_.get(), path_);
    else meshcat_->SetProperty(path_, "visible", false);
    DeclareAbstractInputPort("object_state", drake::Value<lcmt_object_state>{});
    DeclarePeriodicPublishEvent(publish_period, 0, &ObjectStateTriad::Publish);
  }

  void Draw(const lcmt_object_state& message) const {
    bool valid = message.position.size() == 7;
    if (valid) {
      const Eigen::Map<const Eigen::VectorXd> pose(message.position.data(), 7);
      Eigen::Quaterniond q(pose[0], pose[1], pose[2], pose[3]);
      valid = pose.allFinite() && q.norm() > 1e-8;
      if (valid)
        meshcat_->SetTransform(
            path_, drake::math::RigidTransformd(q.normalized(), pose.tail<3>()));
    }
    if (valid) has_measurement_ = true;
  }

  // Shrinks the frame away until the next valid measurement.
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
  const bool show_on_first_measurement_;
  mutable bool has_measurement_ = false;
};

}  // namespace dairlib::systems
