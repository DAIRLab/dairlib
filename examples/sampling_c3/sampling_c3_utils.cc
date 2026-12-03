#include "sampling_c3_utils.h"

#include <fstream>
#include <iostream>
#include <limits>
#include <sstream>

#include "common/find_resource.h"

#include "drake/multibody/parsing/parser.h"
#include "drake/common/yaml/yaml_io.h"

namespace dairlib {

using drake::geometry::SceneGraph;
using drake::math::RigidTransform;
using drake::multibody::ModelInstanceIndex;
using drake::multibody::MultibodyPlant;
using drake::multibody::Parser;

namespace {
struct HolePoseParams {
  std::string model;
  std::string body;
  Eigen::Vector4d quaternion_wxyz;
  Eigen::Vector3d position_xyz;
  template <typename Archive>
  void Serialize(Archive* a) {
    a->Visit(DRAKE_NVP(model));
    a->Visit(DRAKE_NVP(body));
    a->Visit(DRAKE_NVP(quaternion_wxyz));
    a->Visit(DRAKE_NVP(position_xyz));
  }
};
struct BlockRampParams {
  std::string model;
  std::string body;
  Eigen::Vector4d quaternion_wxyz;
  Eigen::Vector3d position_xyz;
  double ground_friction;
  std::optional<double> ee_tilt_near_distance;
  template <typename Archive>
  void Serialize(Archive* a) {
    a->Visit(DRAKE_NVP(model));
    a->Visit(DRAKE_NVP(body));
    a->Visit(DRAKE_NVP(quaternion_wxyz));
    a->Visit(DRAKE_NVP(position_xyz));
    a->Visit(DRAKE_NVP(ground_friction));
    a->Visit(DRAKE_NVP(ee_tilt_near_distance));
  }
};
constexpr char kBlockRampParams[] =
    "examples/sampling_c3/block_ramp/parameters/ramp_pose.yaml";
}  // namespace

ModelInstanceIndex AddFrankaToPlant(MultibodyPlant<double>* plant,
                                    SceneGraph<double>* scene_graph,
                                    const bool& include_ee,
                                    const bool& include_ground_and_platform,
                                    const bool& include_walls) {
  Parser parser(plant, scene_graph);
  parser.SetAutoRenaming(true);

  ModelInstanceIndex franka_index = parser.AddModelsFromUrl(kFrankaModel)[0];
  RigidTransform<double> X_WI = RigidTransform<double>::Identity();
  plant->WeldFrames(plant->world_frame(), plant->GetFrameByName("panda_link0"),
                    X_WI);

  if (include_ee) {
    parser.AddModels(FindResourceOrThrow(kEndEffectorModel));
    RigidTransform<double> T_EE_W = RigidTransform<double>(
        drake::math::RotationMatrix<double>(
            drake::math::RollPitchYaw<double>(3.1415, 0, 0)),
        kToolAttachmentFrame);
    plant->WeldFrames(plant->GetFrameByName("panda_link7"),
                      plant->GetFrameByName("end_effector_flange"), T_EE_W);
  }

  if (include_ground_and_platform) {
    parser.AddModels(FindResourceOrThrow(kGroundModel));
    parser.AddModels(FindResourceOrThrow(kPlatformModel));

    RigidTransform<double> X_F_P = RigidTransform<double>(
        drake::math::RotationMatrix<double>(), kFrankaToPlatformOffset);
    RigidTransform<double> X_F_G_franka = RigidTransform<double>(
        drake::math::RotationMatrix<double>(), kFrankaToGroundOffset);

    plant->WeldFrames(plant->GetFrameByName("panda_link0"),
                      plant->GetFrameByName("ground"), X_F_G_franka);
    plant->WeldFrames(plant->GetFrameByName("panda_link0"),
                      plant->GetFrameByName("platform"), X_F_P);
  }

  if (include_walls) {
    AddWallsToPlant(plant, scene_graph);
  }

  return franka_index;
}

void AddWallsToPlant(drake::multibody::MultibodyPlant<double>* plant,
                     drake::geometry::SceneGraph<double>* scene_graph,
                     const bool& include_back_wall) {
  Eigen::Vector3d side_wall_size(kWallLengthX, kWallWidth, kWallHeight);
  AddBoxToPlant(plant, scene_graph, side_wall_size, "left_wall");
  AddBoxToPlant(plant, scene_graph, side_wall_size, "right_wall");
  Eigen::Vector3d wall_size(kWallWidth, kWallLengthY + 2 * kWallWidth,
                            kWallHeight);
  AddBoxToPlant(plant, scene_graph, wall_size, "front_wall");

  RigidTransform<double> X_G_LW = RigidTransform<double>(
      drake::math::RotationMatrix<double>(), kGroundToLeftWallOffset);
  RigidTransform<double> X_G_RW = RigidTransform<double>(
      drake::math::RotationMatrix<double>(), kGroundToRightWallOffset);
  RigidTransform<double> X_G_FW = RigidTransform<double>(
      drake::math::RotationMatrix<double>(), kGroundToFrontWallOffset);

  plant->WeldFrames(plant->GetFrameByName("ground"),
                    plant->GetFrameByName("left_wall"), X_G_LW);
  plant->WeldFrames(plant->GetFrameByName("ground"),
                    plant->GetFrameByName("right_wall"), X_G_RW);
  plant->WeldFrames(plant->GetFrameByName("ground"),
                    plant->GetFrameByName("front_wall"), X_G_FW);

  if (include_back_wall) {
    AddBoxToPlant(plant, scene_graph, wall_size, "back_wall");
    RigidTransform<double> X_G_BW = RigidTransform<double>(
        drake::math::RotationMatrix<double>(), kGroundToBackWallOffset);
    plant->WeldFrames(plant->GetFrameByName("ground"),
                      plant->GetFrameByName("back_wall"), X_G_BW);
  }
}

ModelInstanceIndex Add3DPrinterRampToFrankaPlant(
    MultibodyPlant<double>* plant, SceneGraph<double>* scene_graph) {
  Parser parser(plant, scene_graph);
  parser.SetAutoRenaming(true);
  ModelInstanceIndex ramp_index =
      parser.AddModels(FindResourceOrThrow(k3DPrinterRampModel))[0];
  RigidTransform<double> X_W_R(kFrankaRampAttachmentRotationMatrix,
                               kFrankaRampAttachmentFrame);
  plant->WeldFrames(plant->world_frame(),
                    plant->GetFrameByName("ramp_link", ramp_index), X_W_R);
  plant->set_gravity_enabled(ramp_index, false);
  return ramp_index;
}

ModelInstanceIndex AddTInHoleToFrankaPlant(
    MultibodyPlant<double>* plant, SceneGraph<double>* scene_graph) {
  const auto params = drake::yaml::LoadYamlFile<HolePoseParams>(
      FindResourceOrThrow("examples/sampling_c3/T_in_hole/parameters/hole_pose.yaml"));
  Parser parser(plant, scene_graph);
  const auto model = parser.AddModels(FindResourceOrThrow(params.model))[0];
  const auto& q = params.quaternion_wxyz;
  const Eigen::Quaterniond rotation(q[0], q[1], q[2], q[3]);
  plant->WeldFrames(plant->world_frame(),
                    plant->GetBodyByName(params.body, model).body_frame(),
                    RigidTransform<double>(rotation, params.position_xyz));
  plant->set_gravity_enabled(model, false);
  return model;
}

systems::TiltFootprint BlockRampTiltFootprint() {
  const auto params = drake::yaml::LoadYamlFile<BlockRampParams>(
      FindResourceOrThrow(kBlockRampParams));
  // ramp.obj sits next to the model file (no mesh scale in ramp.sdf).
  const std::string mesh =
      params.model.substr(0, params.model.find_last_of('/') + 1) + "ramp.obj";
  std::ifstream file(FindResourceOrThrow(mesh));
  DRAKE_THROW_UNLESS(file.good());
  const auto& q = params.quaternion_wxyz;
  const Eigen::Quaterniond rotation(q[0], q[1], q[2], q[3]);
  Eigen::Vector2d lo = Eigen::Vector2d::Constant(
      std::numeric_limits<double>::infinity());
  Eigen::Vector2d hi = -lo;
  std::string line;
  while (std::getline(file, line)) {
    if (line.size() < 2 || line[0] != 'v' || line[1] != ' ') continue;
    std::istringstream values(line.substr(2));
    Eigen::Vector3d v;
    values >> v.x() >> v.y() >> v.z();
    const Eigen::Vector3d world = rotation * v + params.position_xyz;
    lo = lo.cwiseMin(world.head<2>());
    hi = hi.cwiseMax(world.head<2>());
  }
  DRAKE_THROW_UNLESS(lo.allFinite() && hi.allFinite());
  return {lo, hi, params.ee_tilt_near_distance.value_or(0.10)};
}

ModelInstanceIndex AddBlockRampToFrankaPlant(MultibodyPlant<double>* plant,
                                             SceneGraph<double>* scene_graph) {
  const auto params = drake::yaml::LoadYamlFile<BlockRampParams>(
      FindResourceOrThrow(kBlockRampParams));
  Parser parser(plant, scene_graph);
  const auto model = parser.AddModels(FindResourceOrThrow(params.model))[0];
  const auto& q = params.quaternion_wxyz;
  const Eigen::Quaterniond rotation(q[0], q[1], q[2], q[3]);
  plant->WeldFrames(plant->world_frame(),
                    plant->GetBodyByName(params.body, model).body_frame(),
                    RigidTransform<double>(rotation, params.position_xyz));
  plant->set_gravity_enabled(model, false);
  if (scene_graph != nullptr) {
    // The shared ground.urdf has mu=1, the same as the end effector, so the
    // cube could not see different table and end-effector friction. Drake
    // reads friction from SceneGraph's proximity properties at simulation
    // time, so replacing them here changes the table for this demo only.
    for (const auto& id :
         plant->GetCollisionGeometriesForBody(plant->GetBodyByName("ground"))) {
      drake::geometry::ProximityProperties properties(
          *scene_graph->model_inspector().GetProximityProperties(id));
      const drake::multibody::CoulombFriction<double> friction(
          params.ground_friction, params.ground_friction);
      if (properties.HasProperty("material", "coulomb_friction")) {
        properties.UpdateProperty("material", "coulomb_friction", friction);
      } else {
        properties.AddProperty("material", "coulomb_friction", friction);
      }
      scene_graph->AssignRole(*plant->get_source_id(), id, properties,
                              drake::geometry::RoleAssign::kReplace);
    }
  }
  return model;
}

std::vector<std::vector<drake::SortedPair<drake::geometry::GeometryId>>>
BuildBlockRampContactPairs(const MultibodyPlant<double>& plant_lcs,
                           const std::vector<std::string>& base_names) {
  using drake::SortedPair;
  using drake::geometry::GeometryId;

  DRAKE_DEMAND(base_names.size() == 1);
  const auto params = drake::yaml::LoadYamlFile<BlockRampParams>(
      FindResourceOrThrow(kBlockRampParams));
  const GeometryId ee_geom = plant_lcs.GetCollisionGeometriesForBody(
      plant_lcs.GetBodyByName("end_effector_simple"))[0];
  const GeometryId ground_geom = plant_lcs.GetCollisionGeometriesForBody(
      plant_lcs.GetBodyByName("ground"))[0];
  const std::vector<GeometryId>& ramp_geoms =
      plant_lcs.GetCollisionGeometriesForBody(
          plant_lcs.GetBodyByName(params.body));
  const std::vector<GeometryId>& cube_geoms =
      plant_lcs.GetCollisionGeometriesForBody(
          plant_lcs.GetBodyByName(base_names[0]));

  // cube_controller.sdf contains the filleted cube (one convex mesh) followed
  // by its eight corner fillet spheres, which select the cube's ground
  // contacts.
  DRAKE_DEMAND(cube_geoms.size() == 9);
  DRAKE_DEMAND(!ramp_geoms.empty());

  // Contact groups: EE-environment (table and every ramp piece), EE-cube,
  // cube-ground, cube-ramp. Cube-ramp pairs each of the eight corner (fillet)
  // spheres with every exact convex ramp piece, so no convex-hull
  // approximation of the ramp is used. Resolve it with one contact per sphere
  // (LLMC3Controller::set_one_contact_per_object_geometry_groups) so a sphere
  // on a seam between two pieces is not resolved twice.
  std::vector<SortedPair<GeometryId>> ee_environment{
      SortedPair(ee_geom, ground_geom)};
  for (const GeometryId& ramp_geom : ramp_geoms) {
    ee_environment.emplace_back(ee_geom, ramp_geom);
  }
  std::vector<SortedPair<GeometryId>> ee_cube{
      SortedPair(ee_geom, cube_geoms[0])};
  std::vector<SortedPair<GeometryId>> cube_ground;
  for (auto it = cube_geoms.begin() + 1; it != cube_geoms.end(); ++it) {
    cube_ground.emplace_back(*it, ground_geom);
  }
  std::vector<SortedPair<GeometryId>> cube_ramp;
  for (auto it = cube_geoms.begin() + 1; it != cube_geoms.end(); ++it) {
    for (const GeometryId& ramp_geom : ramp_geoms) {
      cube_ramp.emplace_back(*it, ramp_geom);
    }
  }

  return {ee_environment, ee_cube, cube_ground, cube_ramp};
}

std::vector<std::vector<drake::SortedPair<drake::geometry::GeometryId>>>
BuildTInHoleContactPairs(const MultibodyPlant<double>& plant,
                         const std::vector<std::string>& base_names) {
  using drake::SortedPair;
  using drake::geometry::GeometryId;
  DRAKE_DEMAND(base_names.size() == 1);
  const auto ee = plant.GetCollisionGeometriesForBody(
      plant.GetBodyByName("end_effector_simple"))[0];
  const auto ground = plant.GetCollisionGeometriesForBody(
      plant.GetBodyByName("ground"))[0];
  const auto& peg = plant.GetCollisionGeometriesForBody(
      plant.GetBodyByName(base_names[0]));
  const auto& hole = plant.GetCollisionGeometriesForBody(
      plant.GetBodyByName("T_hole"));
  // Generated controller SDFs end with three bottom contact spheres.
  DRAKE_DEMAND(peg.size() > 3 && !hole.empty());
  std::vector<SortedPair<GeometryId>> ee_peg, ee_hole, peg_ground, peg_hole;
  for (auto it = peg.begin(); it != peg.end() - 3; ++it) {
    ee_peg.emplace_back(ee, *it);
    for (const auto& h : hole) peg_hole.emplace_back(*it, h);
  }
  for (const auto& h : hole) ee_hole.emplace_back(ee, h);
  for (auto it = peg.end() - 3; it != peg.end(); ++it) {
    peg_ground.emplace_back(*it, ground);
  }
  return {{{ee, ground}}, ee_peg, ee_hole, peg_ground, peg_hole};
}

std::vector<std::vector<drake::SortedPair<drake::geometry::GeometryId>>>
Build3DPrinterConeContactPairs(const MultibodyPlant<double>& plant_lcs,
                               const std::vector<std::string>& base_names) {
  using drake::SortedPair;
  using drake::geometry::GeometryId;

  DRAKE_DEMAND(base_names.size() == 1);
  const GeometryId ee_geom = plant_lcs.GetCollisionGeometriesForBody(
      plant_lcs.GetBodyByName("end_effector_simple"))[0];
  const GeometryId ground_geom = plant_lcs.GetCollisionGeometriesForBody(
      plant_lcs.GetBodyByName("ground"))[0];
  const std::vector<GeometryId>& ramp_geoms =
      plant_lcs.GetCollisionGeometriesForBody(
          plant_lcs.GetBodyByName("ramp_link"));
  const std::vector<GeometryId>& cone_geoms =
      plant_lcs.GetCollisionGeometriesForBody(
          plant_lcs.GetBodyByName(base_names[0]));

  // The controller cone model contains one full-cone collision mesh followed
  // by seven corner spheres used for ground contact selection.
  DRAKE_DEMAND(cone_geoms.size() == 8);
  DRAKE_DEMAND(!ramp_geoms.empty());

  // Contact groups: EE-environment (table and every ramp piece), EE-cone,
  // cone-ground, cone-ramp. The cone collision mesh is a convex hexagonal
  // pyramid; its seven corner spheres (six base corners and the apex) meet
  // the table and every exact convex ramp piece (see urdf/three_d_printer/
  // ramp/decompose_ramp.py), so no convex-hull approximation of the ramp is
  // used. Resolve cone-ramp with one contact per sphere
  // (LLMC3Controller::set_one_contact_per_object_geometry_groups) so a sphere
  // on a seam between two pieces is not resolved twice.
  std::vector<SortedPair<GeometryId>> ee_environment{
      SortedPair(ee_geom, ground_geom)};
  for (const GeometryId& ramp_geom : ramp_geoms) {
    ee_environment.emplace_back(ee_geom, ramp_geom);
  }
  std::vector<SortedPair<GeometryId>> ee_cone{
      SortedPair(ee_geom, cone_geoms[0])};
  std::vector<SortedPair<GeometryId>> cone_ground;
  for (auto it = cone_geoms.begin() + 1; it != cone_geoms.end(); ++it) {
    cone_ground.emplace_back(*it, ground_geom);
  }
  std::vector<SortedPair<GeometryId>> cone_ramp;
  for (auto it = cone_geoms.begin() + 1; it != cone_geoms.end(); ++it) {
    for (const GeometryId& ramp_geom : ramp_geoms) {
      cone_ramp.emplace_back(*it, ramp_geom);
    }
  }

  return {ee_environment, ee_cone, cone_ground, cone_ramp};
}

void AddBoxToPlant(drake::multibody::MultibodyPlant<double>* plant,
                   drake::geometry::SceneGraph<double>* scene_graph,
                   const Eigen::Vector3d& box_size,
                   const std::string& box_name) {
  ModelInstanceIndex model_instance_index = plant->AddModelInstance(box_name);
  const drake::multibody::RigidBody<double>& body = plant->AddRigidBody(
      box_name, model_instance_index,
      drake::multibody::SpatialInertia<double>::SolidBoxWithMass(
          1.0, box_size(0) / 2, box_size(1) / 2, box_size(2) / 2));

  plant->RegisterVisualGeometry(
      body, RigidTransform<double>::Identity(),
      drake::geometry::Box(box_size(0), box_size(1), box_size(2)), box_name,
      kWallColor);
  plant->RegisterCollisionGeometry(
      body, RigidTransform<double>::Identity(),
      drake::geometry::Box(box_size(0), box_size(1), box_size(2)), box_name,
      kWallFriction);
}

ModelInstanceIndex AddObjectToPlant(
    drake::multibody::MultibodyPlant<double>* plant,
    drake::geometry::SceneGraph<double>* scene_graph,
    const std::string& object_model) {
  Parser parser(plant, scene_graph);
  parser.SetAutoRenaming(true);
  return parser.AddModels(FindResourceOrThrow(object_model))[0];
}

std::vector<ModelInstanceIndex> AddObjectsToPlant(
    drake::multibody::MultibodyPlant<double>* plant,
    drake::geometry::SceneGraph<double>* scene_graph,
    std::vector<std::string> object_models) {
  Parser parser(plant, scene_graph);
  parser.SetAutoRenaming(true);

  std::vector<ModelInstanceIndex> models;
  for (const auto& model : object_models) {
    models.push_back(parser.AddModels(FindResourceOrThrow(model))[0]);
  }
  return models;
}

void AddLCSModelToPlant(MultibodyPlant<double>* plant,
                        SceneGraph<double>* scene_graph,
                        const std::string& object_model,
                        const bool& include_end_effector_orientation,
                        const bool& include_walls) {
  // Cannot currently handle end effector orientation (would just require new
  // EE simple model with orientation DOFs).
  DRAKE_DEMAND(!include_end_effector_orientation);

  Parser parser_lcs(plant);
  parser_lcs.SetAutoRenaming(true);
  parser_lcs.AddModels(kEndEffectorSimpleModel);
  parser_lcs.AddModels(kGroundModel);
  parser_lcs.AddModels(object_model);

  RigidTransform<double> X_WI = RigidTransform<double>::Identity();
  RigidTransform<double> X_W_G = RigidTransform<double>(
      drake::math::RotationMatrix<double>(), kWorldToGroundOffset);
  plant->WeldFrames(plant->world_frame(), plant->GetFrameByName("base_link"),
                    X_WI);
  plant->WeldFrames(plant->world_frame(), plant->GetFrameByName("ground"),
                    X_W_G);

  if (include_walls) {
    // TODO: may want to exclude the back wall for the LCS model.
    AddWallsToPlant(plant, scene_graph);  //, false);
  }
}

std::vector<ModelInstanceIndex> AddLCSModelsToPlant(
    MultibodyPlant<double>* plant, SceneGraph<double>* scene_graph,
    std::vector<std::string> object_models,
    const bool& include_end_effector_orientation, const bool& include_walls) {
  // Cannot currently handle end effector orientation (would just require new
  // EE simple model with orientation DOFs).
  DRAKE_ASSERT(!include_end_effector_orientation);

  std::vector<ModelInstanceIndex> obj_models;

  Parser parser_lcs(plant);
  parser_lcs.SetAutoRenaming(true);
  parser_lcs.AddModels(kEndEffectorSimpleModel);
  parser_lcs.AddModels(kGroundModel);

  for (const auto& model : object_models) {
    obj_models.push_back(parser_lcs.AddModels(FindResourceOrThrow(model))[0]);
  }

  RigidTransform<double> X_WI = RigidTransform<double>::Identity();
  RigidTransform<double> X_W_G = RigidTransform<double>(
      drake::math::RotationMatrix<double>(), kWorldToGroundOffset);
  plant->WeldFrames(plant->world_frame(), plant->GetFrameByName("base_link"),
                    X_WI);
  plant->WeldFrames(plant->world_frame(), plant->GetFrameByName("ground"),
                    X_W_G);

  if (include_walls) {
    // TODO: may want to exclude the back wall for the LCS model.
    AddWallsToPlant(plant, scene_graph);  //, false);
  }

  return obj_models;
}

}  // namespace dairlib
