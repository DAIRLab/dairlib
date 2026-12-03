#include "systems/visualization/goal_object_ghost.h"

#include "systems/visualization/meshcat_hide.h"

#include "drake/geometry/scene_graph.h"
#include "drake/geometry/shape_specification.h"
#include "drake/math/rigid_transform.h"
#include "drake/multibody/parsing/parser.h"
#include "drake/multibody/plant/multibody_plant.h"
#include "drake/systems/framework/diagram_builder.h"

namespace dairlib::systems {

using drake::geometry::Rgba;
using drake::geometry::Role;
using drake::geometry::Shape;
using drake::math::RigidTransformd;

GoalObjectGhost::GoalObjectGhost(
    std::shared_ptr<drake::geometry::Meshcat> meshcat,
    const std::vector<std::string>& model_files, const std::string& path,
    double alpha, double publish_period, int object_start)
    : meshcat_(std::move(meshcat)),
      path_(path),
      num_objects_(model_files.size()),
      object_start_(object_start) {
  for (int i = 0; i < num_objects_; ++i) {
    const std::string root = path_ + "/" + std::to_string(i);
    // Load the model on its own to read its visual geometry, posed in the
    // frame of its floating body (the default configuration).
    drake::systems::DiagramBuilder<double> builder;
    auto [plant, scene_graph] =
        drake::multibody::AddMultibodyPlantSceneGraph(&builder, 0.0);
    drake::multibody::Parser(&plant).AddModels(model_files[i]);
    plant.Finalize();
    auto diagram = builder.Build();
    auto context = diagram->CreateDefaultContext();
    const auto& plant_context = plant.GetMyContextFromRoot(*context);
    const auto& inspector = scene_graph.model_inspector();

    int k = 0;
    for (drake::multibody::BodyIndex b(0); b < plant.num_bodies(); ++b) {
      const auto& body = plant.get_body(b);
      if (body.index() == plant.world_body().index()) continue;
      const RigidTransformd X_OB = body.EvalPoseInWorld(plant_context);
      for (const auto id : inspector.GetGeometries(
               plant.GetBodyFrameIdOrThrow(b), Role::kIllustration)) {
        const RigidTransformd X_OG = X_OB * inspector.GetPoseInFrame(id);
        const Shape& shape = inspector.GetShape(id);
        Rgba color(0.9, 0.9, 0.9, 1);
        if (const auto* props = inspector.GetIllustrationProperties(id))
          color = props->GetPropertyOrDefault("phong", "diffuse", color);
        const std::string fill = root + "/fill/" + std::to_string(k++);
        meshcat_->SetObject(
            fill, shape, Rgba(color.r(), color.g(), color.b(), alpha));
        meshcat_->SetTransform(fill, X_OG);
        // Draw before other translucent drawings (e.g. workspace boxes):
        // Meshcat's translucent materials write depth, so a translucent box
        // drawn first would hide the goal inside it.
        meshcat_->SetProperty(fill + "/<object>", "renderOrder", -1.0);
      }
    }

    HideByScale(meshcat_.get(), root);
  }
  DeclareAbstractInputPort("final_target", drake::Value<lcmt_c3_state>{});
  DeclarePeriodicPublishEvent(publish_period, 0, &GoalObjectGhost::Publish);
}

void GoalObjectGhost::Draw(const lcmt_c3_state& final_target) const {
  for (int i = 0; i < num_objects_; ++i) {
    const int start = object_start_ + 7 * i;
    if (final_target.num_states < start + 7) continue;
    const auto& s = final_target.state;
    Eigen::Quaterniond q(s[start], s[start + 1], s[start + 2], s[start + 3]);
    const Eigen::Vector3d p(s[start + 4], s[start + 5], s[start + 6]);
    if (!(q.norm() > 1e-8) || !p.allFinite()) continue;
    DrawPose(i, RigidTransformd(q.normalized(), p));
  }
}

void GoalObjectGhost::DrawPose(int i, const RigidTransformd& X_WO) const {
  DRAKE_THROW_UNLESS(i >= 0 && i < num_objects_);
  const std::string root = path_ + "/" + std::to_string(i);
  meshcat_->SetTransform(root, X_WO);
}

void GoalObjectGhost::Reset() const {
  for (int i = 0; i < num_objects_; ++i)
    HideByScale(meshcat_.get(), path_ + "/" + std::to_string(i));
}

drake::systems::EventStatus GoalObjectGhost::Publish(
    const drake::systems::Context<double>& context) const {
  Draw(get_input_port().Eval<lcmt_c3_state>(context));
  return drake::systems::EventStatus::Succeeded();
}

}  // namespace dairlib::systems
