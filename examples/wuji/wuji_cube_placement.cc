#include "examples/wuji/wuji_cube_placement.h"

#include <filesystem>
#include <set>

#include <drake/geometry/collision_filter_declaration.h>
#include <drake/geometry/geometry_set.h>
#include <drake/geometry/query_object.h>
#include <drake/geometry/scene_graph.h>
#include <drake/math/roll_pitch_yaw.h>
#include <drake/multibody/parsing/parser.h>
#include <drake/multibody/plant/multibody_plant.h>
#include <drake/systems/framework/diagram.h>
#include <drake/systems/framework/diagram_builder.h>

namespace dairlib::wuji {

using Eigen::VectorXd;

struct CubePlacer::Impl {
  explicit Impl(const Settings& s) : settings(s) {}
  Settings settings;
  std::unique_ptr<drake::systems::Diagram<double>> diagram;
  std::unique_ptr<drake::systems::Context<double>> context;
  const drake::multibody::MultibodyPlant<double>* plant{};
  drake::multibody::ModelInstanceIndex cube;

  bool Touches(const VectorXd& pose) const {
    auto& pc = plant->GetMyMutableContextFromRoot(context.get());
    plant->SetPositions(&pc, cube, pose);
    return plant->get_geometry_query_input_port()
        .Eval<drake::geometry::QueryObject<double>>(pc)
        .HasCollisions();
  }
};

CubePlacer::CubePlacer(const Settings& settings, bool coarse_object)
    : impl_(std::make_unique<Impl>(settings)) {
  drake::systems::DiagramBuilder<double> builder;
  auto [plant, scene_graph] = drake::multibody::AddMultibodyPlantSceneGraph(&builder, 0.);
  const auto hand =
      AddHand(&plant, &scene_graph, settings.hand, HandModelPath(settings.hand), false);
  const auto cube =
      drake::multibody::Parser(&plant).AddModels(settings.sim.object_models.at(0)).at(0);
  // The palm, as wuji_sim: the wrist and the pads (cover links of no finger).
  std::set<std::string> palm_names;
  drake::geometry::GeometrySet palm, others, object;
  for (const auto body : plant.GetBodyIndices(hand)) {
    const std::string& name = plant.get_body(body).name();
    const bool is_palm = name == settings.hand.substr(0, 1) + "_wrist" ||
                         (FingerOfLink(name, settings.hand) < 0 && IsCoverLink(name));
    if (is_palm) palm_names.insert(name);
    const auto ids = plant.GetCollisionGeometriesForBody(plant.get_body(body));
    // With the glove covers the sim's palm touches the object only through
    // its contact pieces.
    (is_palm && !GloveCovers() ? palm : others).Add(ids);
  }
  if (GloveCovers()) {
    const auto contact = Load<GloveContactPieces>("examples/wuji/urdf/wuji/meshes/" +
                                                  settings.hand + "/cover/compliant/compliant.json");
    for (const auto& [name, list] : contact.bodies) {
      if (!palm_names.count(name)) continue;
      const auto& body = plant.GetBodyByName(name, hand);
      for (size_t k = 0; k < list.size(); ++k)
        palm.Add(plant.RegisterCollisionGeometry(
            body, drake::math::RigidTransformd(), drake::geometry::Convex(list[k].mesh),
            name + "_placement_" + std::to_string(k), drake::geometry::ProximityProperties()));
    }
  }
  const auto& inspector = scene_graph.model_inspector();
  for (const auto id : plant.GetCollisionGeometriesForBody(plant.GetBodyByName("cube", cube))) {
    const auto* convex = dynamic_cast<const drake::geometry::Convex*>(&inspector.GetShape(id));
    if (convex && coarse_object) {
      const std::string path = convex->source().path().string();
      if (path.size() > 4 && path.compare(path.size() - 4, 4, ".obj") == 0) {
        const std::string coarse = path.substr(0, path.size() - 4) + "_sim.obj";
        if (std::filesystem::exists(coarse))
          scene_graph.ChangeShape(*plant.get_source_id(), id, drake::geometry::Convex(coarse));
      }
    }
    object.Add(id);
  }
  plant.Finalize();
  // Only object/palm pairs count.
  drake::geometry::GeometrySet hand_all = palm;
  hand_all.Add(others);
  scene_graph.collision_filter_manager().Apply(drake::geometry::CollisionFilterDeclaration()
                                                   .ExcludeWithin(hand_all)
                                                   .ExcludeBetween(others, object));
  impl_->plant = &plant;
  impl_->cube = cube;
  impl_->diagram = builder.Build();
  impl_->context = impl_->diagram->CreateDefaultContext();
  plant.SetPositions(&plant.GetMyMutableContextFromRoot(impl_->context.get()), hand,
                     settings.initial_q);
}

CubePlacer::~CubePlacer() = default;

std::optional<VectorXd> CubePlacer::Place(double x, double y, double roll_deg,
                                          double pitch_deg, double yaw_deg,
                                          double drop) const {
  for (const double v : {x, y, roll_deg, pitch_deg, yaw_deg, drop})
    if (!std::isfinite(v)) return std::nullopt;
  const VectorXd& start_pose = impl_->settings.initial_cube;
  const Eigen::Quaterniond turn =
      drake::math::RollPitchYawd(roll_deg * M_PI / 180, pitch_deg * M_PI / 180,
                                 yaw_deg * M_PI / 180)
          .ToQuaternion();
  const Eigen::Quaterniond start(start_pose[0], start_pose[1], start_pose[2], start_pose[3]);
  const Eigen::Quaterniond turned = turn * start.normalized();
  VectorXd target = start_pose;
  target.head<4>() << turned.w(), turned.x(), turned.y(), turned.z();
  target[4] = x;
  target[5] = y;
  const auto touches_at = [&](double z) {
    target[6] = z;
    return impl_->Touches(target);
  };
  double high = start_pose[6] + .03, low = high - .1;
  if (touches_at(high) || !touches_at(low)) return std::nullopt;
  while (high - low > 2e-5) {
    const double middle = (high + low) / 2;
    (touches_at(middle) ? low : high) = middle;
  }
  target[6] = high + drop;
  return target;
}

}  // namespace dairlib::wuji
