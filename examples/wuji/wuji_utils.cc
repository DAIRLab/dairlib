#include "examples/wuji/wuji_utils.h"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <limits>
#include <regex>
#include <sstream>

#include <Eigen/SVD>

#include "drake/common/text_logging.h"
#include "drake/geometry/collision_filter_declaration.h"
#include "drake/math/roll_pitch_yaw.h"
#include "drake/multibody/parsing/parser.h"
#include "drake/multibody/tree/fixed_offset_frame.h"
#include "drake/multibody/plant/contact_results.h"
#include "drake/systems/framework/diagram_builder.h"

namespace dairlib::wuji {
using drake::math::RigidTransformd;
using drake::multibody::JacobianWrtVariable;
namespace {
struct ReducedParameterFiles {
  std::string reduced_c3_options_file, reduced_llm_params_file;
  template <class A>
  void Serialize(A* a) {
    a->Visit(DRAKE_NVP(reduced_c3_options_file));
    a->Visit(DRAKE_NVP(reduced_llm_params_file));
  }
};
}  // namespace
Settings::Settings(const std::string& side, const std::string& root) : hand(side) {
  DRAKE_THROW_UNLESS(hand == "left" || hand == "right");
  controller = Load<SamplingC3ControllerParams>(
      root + "sampling_c3_controller_params.yaml");
  const auto files =
      Load<ReducedParameterFiles>(root + "sampling_c3_controller_params.yaml");
  reduced_c3_options_file = files.reduced_c3_options_file;
  reduced_llm_params_file = files.reduced_llm_params_file;
  geometry = Load<Kinematics>("examples/wuji/calibration/" + hand +
                              "_kinematics.json");
  channels = Load<Channels>(controller.lcm_channels_simulation_file);
  sim = Load<SimParams>(controller.sim_params_file);
  osc = Load<OscParams>(controller.osc_params_file);
  initial_q = hand == "right" ? sim.q_init_wuji : sim.q_init_wuji_left;
  initial_cube = sim.q_init_objects.at(0);
  if (hand == "left") initial_cube[4] *= -1;
  DRAKE_THROW_UNLESS(initial_q.size() == 20 && initial_cube.size() == 7);
  DRAKE_THROW_UNLESS(osc.controller_frequency > 0 && sim.dt > 0 &&
                     sim.command_timeout > 0);
  DRAKE_THROW_UNLESS(osc.JointSpaceKp.size() == 20 &&
                     osc.JointSpaceKd.size() == 20 &&
                     osc.joint_pd_kp.size() == 20 &&
                     osc.joint_pd_kd.size() == 20 &&
                     osc.joint_pd_damping_limit >= 0 &&
                     osc.joint_pd_reference_speed >= 0);
  DRAKE_THROW_UNLESS(osc.W_posture.size() == 20);
  DRAKE_THROW_UNLESS(osc.max_plan_age > 0);
  DRAKE_THROW_UNLESS(osc.contact_torque_compensation >= 0 &&
                     osc.contact_torque_compensation < 1);
  DRAKE_THROW_UNLESS(sim.wuji_publish_rate >= osc.controller_frequency &&
                     sim.object_publish_rate <= sim.wuji_publish_rate);
  DRAKE_THROW_UNLESS(sim.actuator_delay >= 0 &&
                     sim.command_timeout > sim.actuator_delay);
  // w_elbow/elbow_kp/elbow_kd: the fingertip OSC's last-joint (curl) task.
  DRAKE_THROW_UNLESS(osc.w_elbow >= 0 && osc.elbow_kp >= 0 &&
                     osc.elbow_kd >= 0);
  DRAKE_THROW_UNLESS(
      osc.W_posture.allFinite() && (osc.W_posture.array() >= 0).all());
}
std::vector<FingerContactSphere> FittedFingerContacts(const std::string& side) {
  // With the glove (SetGloveCovers), the covered links' balls are inscribed
  // in the simulator's compliant glove pieces (fit_contact_spheres.py --glove).
  return Load<FingerContactFits>("examples/wuji/calibration/" + side +
                                 (GloveCovers() ? "_glove" : "") + "_contact_spheres.json")
      .spheres;
}
namespace {
RigidTransformd& MutableHandWorldPose() {
  static RigidTransformd pose;
  return pose;
}
}  // namespace
void SetHandWorldPose(const RigidTransformd& X_WH) { MutableHandWorldPose() = X_WH; }
const RigidTransformd& HandWorldPose() { return MutableHandWorldPose(); }
namespace {
bool& MutableGloveCovers() {
  static bool glove = false;
  return glove;
}
}  // namespace
void SetGloveCovers(bool glove) { MutableGloveCovers() = glove; }
bool GloveCovers() { return MutableGloveCovers(); }
std::string HandModelPath(const std::string& hand) {
  return GloveCovers() ? "examples/wuji/urdf/wuji/urdf/" + hand + "_glove.urdf" : "";
}
Index AddHand(Plant* plant, SceneGraph* sg, const std::string& hand,
              const std::string& model_path, bool model_contact_patches) {
  const std::string path =
      model_path.empty() ? "examples/wuji/urdf/wuji/urdf/" + hand + ".urdf"
                         : model_path;
  std::ifstream stream(path);
  const std::string xml((std::istreambuf_iterator<char>(stream)), {});
  DRAKE_THROW_UNLESS(!xml.empty());
  drake::multibody::Parser parser(plant, sg);
  const auto index = parser.AddModels(path).at(0);
  const std::string prefix = hand.substr(0, 1) + "_";
  const auto geometry =
      Load<Kinematics>("examples/wuji/calibration/" + hand + "_kinematics.json");
  const drake::math::RollPitchYawd rotation(geometry.mount_rpy);
  plant->WeldFrames(plant->world_frame(),
                    plant->GetFrameByName(prefix + "mount"),
                    HandWorldPose() * RigidTransformd(rotation, Vector3d::Zero()));
  // Drake has no joint effort field without a transmission. Preserve the
  // upstream URDF effort limits when explicitly adding its twenty actuators.
  const std::regex joint_re(
      R"re(<joint\b[^>]*name="([^"]+)"[^>]*>([\s\S]*?)</joint>)re");
  const std::regex effort_re(R"re(effort="([^"]+)")re");
  std::map<std::string, double> effort;
  for (auto it = std::sregex_iterator(xml.begin(), xml.end(), joint_re);
       it != std::sregex_iterator(); ++it) {
    std::smatch match;
    const std::string body = (*it)[2];
    if (std::regex_search(body, match, effort_re))
      effort[(*it)[1]] = std::stod(match[1]);
  }
  for (auto j : plant->GetJointIndices(index)) {
    const auto& joint = plant->get_joint(j);
    if (joint.num_positions())
      plant->AddJointActuator(joint.name(), joint, effort.at(joint.name()));
  }
  if (sg && model_contact_patches) {
    int count = 0;
    std::array<bool, 5> tips{};
    std::vector<drake::geometry::GeometryId> spheres, cad;
    for (auto bi : plant->GetBodyIndices(index))
      for (auto id : plant->GetCollisionGeometriesForBody(plant->get_body(bi)))
        cad.push_back(id);
    for (const auto& fit : FittedFingerContacts(hand)) {
      const auto& body = plant->GetBodyByName(fit.body, index);
      const std::string name = fit.fingertip
                                   ? kFingerNames.at(fit.finger) + "_tip_patch"
                                   : "finger_contact_" + std::to_string(count);
      DRAKE_THROW_UNLESS(fit.radius > 0 && fit.center.allFinite());
      const auto sphere = plant->RegisterCollisionGeometry(
          body, RigidTransformd(fit.center),
          drake::geometry::Sphere(fit.radius), name,
          drake::multibody::CoulombFriction<double>(.8, .7));
      spheres.push_back(sphere);
      if (fit.fingertip) {
        DRAKE_THROW_UNLESS(!tips.at(fit.finger));
        tips.at(fit.finger) = true;
        plant->AddFrame(
            std::make_unique<drake::multibody::FixedOffsetFrame<double>>(
                prefix + kFingerNames.at(fit.finger) + "_contact_tip",
                body.body_frame(), RigidTransformd(fit.center)));
      }
      ++count;
    }
    DRAKE_THROW_UNLESS(
        std::all_of(tips.begin(), tips.end(), [](bool x) { return x; }));
    // Keep original CAD for hardware safety queries. Planning spheres must
    // neither collide with that CAD nor create artificial self contacts.
    sg->collision_filter_manager().Apply(
        drake::geometry::CollisionFilterDeclaration()
            .ExcludeBetween(drake::geometry::GeometrySet(spheres),
                            drake::geometry::GeometrySet(cad))
            .ExcludeWithin(drake::geometry::GeometrySet(spheres)));
  }
  return index;
}
std::vector<drake::geometry::GeometryId> AddFixedUrdfPalm(
    Plant* plant, const Settings& settings) {
  // Parse the same URDF as the simulator. Clone only the welded wrist's
  // collision shapes for the standalone palm geometry regression.
  HandModel source(settings, false);
  const auto& wrist = source.plant->GetBodyByName(
      settings.hand.substr(0, 1) + "_wrist", source.hand_index);
  const auto& palm = plant->AddRigidBody(
      "palm", plant->AddModelInstance("palm"), wrist.default_spatial_inertia());
  plant->WeldFrames(plant->world_frame(), palm.body_frame(),
                    source.plant->EvalBodyPoseInWorld(*source.pc, wrist));
  const auto& inspector = source.scene_graph->model_inspector();
  std::vector<drake::geometry::GeometryId> geometries;
  for (auto id : source.plant->GetCollisionGeometriesForBody(wrist)) {
    const auto& shape = inspector.GetShape(id);
    // Drake's rigid Mesh collision uses the convex hull. Make that explicit
    // here to avoid C3's non-convex sphere/mesh query on the raw CAD triangles.
    std::unique_ptr<drake::geometry::Shape> collision = shape.Clone();
    if (const auto* mesh = dynamic_cast<const drake::geometry::Mesh*>(&shape))
      collision = std::make_unique<drake::geometry::Convex>(mesh->source(),
                                                            mesh->scale3());
    geometries.push_back(plant->RegisterCollisionGeometry(
        palm, inspector.GetPoseInFrame(id), *collision, inspector.GetName(id),
        *inspector.GetProximityProperties(id)));
  }
  DRAKE_THROW_UNLESS(!geometries.empty());
  return geometries;
}
ObjectShape LoadObjectShape(const Settings& settings) {
  std::ifstream stream(settings.controller.object_models.at(0));
  const std::string sdf((std::istreambuf_iterator<char>(stream)), {});
  DRAKE_THROW_UNLESS(!sdf.empty());
  ObjectShape shape;
  std::smatch match;
  if (std::regex_search(sdf, match,
                        std::regex(R"(<collision[\s\S]*?<sphere>\s*<radius>([^<]+)</radius>)"))) {
    shape.sphere = true;
    shape.half = std::stod(match[1]);
  }
  return shape;
}
void UseSphereObject(Settings* settings) {
  settings->sim.object_models = {kSphereObjectModel};
  settings->controller.object_models = {kSphereObjectModel};
}
std::string ObjectModelPath(const std::string& object) {
  if (object == "cube") return "examples/wuji/urdf/cube/cube.sdf";
  if (object == "jack") return "examples/wuji/urdf/jack/jack.sdf";
  if (object == "rod") return "examples/wuji/urdf/rod/rod.sdf";
  throw std::runtime_error("Unknown Wuji object: " + object);
}
namespace {
double FilletedBoxDistance(const Vector3d& p, const Vector3d& half, double fillet) {
  const Vector3d d = p.cwiseAbs() - (half - Vector3d::Constant(fillet));
  return d.cwiseMax(0).norm() + std::min(d.maxCoeff(), 0.0) - fillet;
}
}  // namespace
double ObjectSignedDistance(const std::string& object, const Vector3d& p) {
  if (object == "cube")
    return FilletedBoxDistance(p, Vector3d::Constant(kCubeSize / 2), kCubeFilletRadius);
  if (object == "rod") return FilletedBoxDistance(p, kRodHalf, kRodFilletRadius);
  DRAKE_THROW_UNLESS(object == "jack");
  double distance = std::numeric_limits<double>::infinity();
  for (int axis = 0; axis < 3; ++axis) {
    Vector3d closest = Vector3d::Zero();
    closest[axis] = std::clamp(p[axis], -kJackHalfLength, kJackHalfLength);
    distance = std::min(distance, (p - closest).norm() - kJackRadius);
  }
  return distance;
}
std::vector<std::pair<Vector3d, double>> ObjectContactSpheres(
    const std::string& object, bool palm_up) {
  std::vector<std::pair<Vector3d, double>> spheres;
  if (object == "jack") {
    for (int axis = 0; axis < 3; ++axis)
      for (int sign : {-1, 1})
        spheres.emplace_back(sign * kJackHalfLength * Vector3d::Unit(axis), kJackRadius);
  } else if (object == "rod") {
    const double r = kRodFilletRadius;
    std::vector<double> xs{-(kRodHalf.x() - r), kRodHalf.x() - r};
    if (palm_up) {
      // Section boundaries every kRodSectionLength from one end; the end
      // ones inset by the radius, so their spheres are the end fillets.
      const int sections = std::lround(2 * kRodHalf.x() / kRodSectionLength);
      DRAKE_THROW_UNLESS(std::abs(sections * kRodSectionLength - 2 * kRodHalf.x()) < 1e-9);
      xs.clear();
      for (int k = 0; k <= sections; ++k)
        xs.push_back(std::clamp(-kRodHalf.x() + k * kRodSectionLength,
                                -(kRodHalf.x() - r), kRodHalf.x() - r));
    }
    for (double x : xs)
      for (int y : {-1, 1})
        for (int z : {-1, 1})
          spheres.emplace_back(
              Vector3d(x, y * (kRodHalf.y() - r), z * (kRodHalf.z() - r)), r);
  } else {
    DRAKE_THROW_UNLESS(object == "cube");
  }
  return spheres;
}
ContactPairs AddLcsPalmContacts(Plant* plant, SceneGraph* scene_graph,
                                Index cube, const Settings& settings) {
  std::vector<drake::geometry::GeometryId> existing;
  for (int i = 0; i < plant->num_bodies(); ++i) {
    const auto geometries = plant->GetCollisionGeometriesForBody(
        plant->get_body(drake::multibody::BodyIndex(i)));
    existing.insert(existing.end(), geometries.begin(), geometries.end());
  }
  const auto& body = plant->GetBodyByName("cube", cube);
  const auto cube_box = plant->GetCollisionGeometriesForBody(body).at(0);
  // The cube is the convex filleted mesh (urdf/cube/cube.sdf, kCubeSize with
  // kCubeFilletRadius fillets); the sphere object is a Sphere.
  const bool sphere_object = dynamic_cast<const drake::geometry::Sphere*>(
                                 &scene_graph->model_inspector().GetShape(cube_box)) != nullptr;
  const drake::multibody::CoulombFriction<double> friction(.8, .7);
  std::vector<drake::geometry::GeometryId> palms;
  if (settings.lcs_palm == "tiles") {
    // The true wrist top surface as a union of small convex pieces
    // (fit_palm_tiles.py): Drake's signed distance treats a Mesh as its
    // convex hull, which would fill the palm's cup. With the glove
    // (SetGloveCovers) the tiles are the simulator's compliant palm pieces
    // (the wrist and its pads, make_glove_urdf.py), rigid here, at the welded
    // wrist's world pose.
    std::vector<std::string> paths;
    RigidTransformd X_WT;  // tile vertices -> world
    if (GloveCovers()) {
      const auto contact = Load<GloveContactPieces>(
          "examples/wuji/urdf/wuji/meshes/" + settings.hand + "/cover/compliant/compliant.json");
      const std::string wrist_name = settings.hand.substr(0, 1) + "_wrist";
      DRAKE_THROW_UNLESS(contact.bodies.count(wrist_name) > 0);
      for (const auto& piece : contact.bodies.at(wrist_name)) paths.push_back(piece.mesh);
      HandModel source(settings, false);
      X_WT = source.plant->EvalBodyPoseInWorld(
          *source.pc, source.plant->GetBodyByName(wrist_name, source.hand_index));
    } else {
      std::ifstream list("examples/wuji/calibration/" + settings.hand + "_palm_tiles.txt");
      for (std::string path; list >> path;) paths.push_back(path);
    }
    std::vector<Eigen::Vector3d> centroid, top;  // per tile: centroid, max z
    double x_min = 1e9, x_max = -1e9, y_min = 1e9, y_max = -1e9;
    for (const auto& path : paths) {
      std::ifstream obj(path);
      DRAKE_THROW_UNLESS(obj.good());
      std::string line;
      Eigen::Vector3d sum = Eigen::Vector3d::Zero(), hi = Eigen::Vector3d::Constant(-1e9);
      int n = 0;
      while (std::getline(obj, line)) {
        if (line.rfind("v ", 0) != 0) continue;
        std::istringstream in(line.substr(2));
        Eigen::Vector3d v;
        in >> v.x() >> v.y() >> v.z();
        v = X_WT * v;
        sum += v;
        hi = hi.cwiseMax(v);
        x_min = std::min(x_min, v.x()), x_max = std::max(x_max, v.x());
        y_min = std::min(y_min, v.y()), y_max = std::max(y_max, v.y());
        ++n;
      }
      DRAKE_THROW_UNLESS(n > 0);
      centroid.push_back(sum / n);
      top.push_back(hi);
    }
    const bool skirt = settings.palm_skirt_inset >= 0;
    const double x_left = x_min + settings.palm_skirt_inset;
    const double x_right = x_max - settings.palm_skirt_inset;
    double z_left = -1e9, z_right = -1e9;
    int dropped = 0;
    for (size_t i = 0; i < paths.size(); ++i) {
      const double x = centroid[i].x();
      if (skirt && (x < x_left || x > x_right)) {
        ++dropped;
        continue;
      }
      // The local palm height at each inset line: the highest kept tile top
      // within 10 mm inside it.
      if (skirt && x < x_left + .01) z_left = std::max(z_left, top[i].z());
      if (skirt && x > x_right - .01) z_right = std::max(z_right, top[i].z());
      palms.push_back(plant->RegisterCollisionGeometry(
          plant->world_body(), RigidTransformd(Vector3d(0, 0, settings.lcs_palm_offset)) * X_WT,
          drake::geometry::Convex(paths[i]), "lcs_palm_tile_" + std::to_string(palms.size()),
          friction));
    }
    DRAKE_THROW_UNLESS(!palms.empty());
    if (skirt) {
      DRAKE_THROW_UNLESS(z_left > -1e8 && z_right > -1e8);
      const double angle = settings.palm_skirt_angle_deg * M_PI / 180;
      const double length = settings.palm_skirt_length, thickness = .01;
      const double y_center = (y_min + y_max) / 2;
      const Vector3d size(length, y_max - y_min, thickness);
      for (const int side : {-1, 1}) {
        // Top face: starts at the inset line, slopes down and outward.
        const Vector3d start(side > 0 ? x_right : x_left, y_center,
                             (side > 0 ? z_right : z_left) + settings.lcs_palm_offset);
        const Vector3d outward(side * std::cos(angle), 0, -std::sin(angle));
        const Vector3d normal(side * std::sin(angle), 0, std::cos(angle));
        const drake::math::RotationMatrixd R =
            drake::math::RotationMatrixd::MakeYRotation(side * angle);
        palms.push_back(plant->RegisterCollisionGeometry(
            plant->world_body(),
            RigidTransformd(R, start + length / 2 * outward - thickness / 2 * normal),
            drake::geometry::Box(size),
            std::string("lcs_palm_skirt_") + (side > 0 ? "plus_x" : "minus_x"), friction));
      }
      drake::log()->info(
          "LCS palm skirt: dropped {} of {} tiles; inset lines x = {:.4f} / {:.4f} m "
          "(palm z {:.4f} / {:.4f}); slabs slope {:.0f} deg over {:.3f} m",
          dropped, paths.size(), x_left, x_right, z_left, z_right,
          settings.palm_skirt_angle_deg, length);
    }
  } else if (settings.lcs_palm == "table") {
    // The table scene's table top (top face at world z = 0).
    palms.push_back(plant->RegisterCollisionGeometry(
        plant->world_body(), RigidTransformd(Vector3d(0, 0, -kTableSize.z() / 2)),
        drake::geometry::Box(kTableSize), "lcs_table", friction));
  } else if (settings.lcs_palm == "urdf") {
    // The true (non-convex) wrist mesh top surface, resampled by fit_palm.py
    // into a clean watertight mesh. Drake's sphere/mesh signed distance uses
    // its convex hull, which fills the cup (use "tiles" for the cup).
    palms.push_back(plant->RegisterCollisionGeometry(
        plant->world_body(), RigidTransformd(Vector3d(0, 0, settings.lcs_palm_offset)),
        drake::geometry::Mesh("examples/wuji/calibration/" + settings.hand +
                              "_palm_surface.obj"),
        "lcs_palm_mesh", friction));
  } else {
    std::vector<PalmBox> fits;
    if (settings.lcs_palm == "boxes") {
      fits = Load<PalmBoxes>("examples/wuji/calibration/" + settings.hand +
                             "_palm_boxes.json")
                 .boxes;
    } else {
      DRAKE_THROW_UNLESS(settings.lcs_palm == "box");
      fits = {Load<PalmBox>("examples/wuji/calibration/" + settings.hand +
                            "_palm_box.json")};
    }
    DRAKE_THROW_UNLESS(!fits.empty());
    for (const auto& fit : fits) {
      DRAKE_THROW_UNLESS(fit.center.allFinite() && fit.size.allFinite() &&
                         fit.rpy.allFinite() && (fit.size.array() > 0).all());
      palms.push_back(plant->RegisterCollisionGeometry(
          plant->world_body(),
          RigidTransformd(drake::math::RollPitchYawd(fit.rpy),
                          fit.center + Vector3d(0, 0, settings.lcs_palm_offset)),
          drake::geometry::Box(fit.size),
          "lcs_palm_box_" + std::to_string(palms.size()), friction));
    }
  }
  ContactPairs pairs;
  if (settings.object != "cube") {
    // The jack's capsule-end spheres / the rod's corner spheres against each
    // palm (table) geometry.
    std::vector<drake::geometry::GeometryId> spheres;
    for (const auto& [center, radius] :
         ObjectContactSpheres(settings.object, !settings.table)) {
      const auto sphere = plant->RegisterCollisionGeometry(
          body, RigidTransformd(center), drake::geometry::Sphere(radius),
          "lcs_object_sphere_" + std::to_string(spheres.size()), friction);
      spheres.push_back(sphere);
      for (const auto palm : palms) pairs.emplace_back(sphere, palm);
    }
    DRAKE_THROW_UNLESS(!spheres.empty());
    auto proxies = spheres;
    proxies.insert(proxies.end(), palms.begin(), palms.end());
    scene_graph->collision_filter_manager().Apply(
        drake::geometry::CollisionFilterDeclaration()
            .ExcludeBetween(drake::geometry::GeometrySet(proxies),
                            drake::geometry::GeometrySet(existing))
            .ExcludeWithin(drake::geometry::GeometrySet(spheres)));
    return pairs;
  }
  DRAKE_THROW_UNLESS(settings.lcs_cube_palm == "spheres" ||
                     settings.lcs_cube_palm == "mesh");
  if (sphere_object || settings.lcs_cube_palm == "mesh") {
    // The object's own collision geometry (sphere, or the cube mesh) against
    // each palm geometry.
    DRAKE_THROW_UNLESS(palms.size() >= kPalmContacts);
    for (const auto palm : palms) pairs.emplace_back(cube_box, palm);
    existing.erase(std::remove(existing.begin(), existing.end(), cube_box),
                   existing.end());
    scene_graph->collision_filter_manager().Apply(
        drake::geometry::CollisionFilterDeclaration().ExcludeBetween(
            drake::geometry::GeometrySet(palms),
            drake::geometry::GeometrySet(existing)));
    return pairs;
  }
  const Vector3d half = Vector3d::Constant(kCubeSize / 2);
  DRAKE_THROW_UNLESS((half.array() > kCubeCornerRadius).all());
  std::vector<drake::geometry::GeometryId> corners;
  for (int x : {-1, 1})
    for (int y : {-1, 1})
      for (int z : {-1, 1}) {
        // Inset by the radius on each axis: the sphere is tangent to all
        // three incident cube faces, preserving the real resting height. With
        // kCubeCornerRadius = kCubeFilletRadius it is the corner's fillet
        // sphere, so it is the true rounded corner.
        const Vector3d point = Vector3d(x, y, z).cwiseProduct(
            half - Vector3d::Constant(kCubeCornerRadius));
        const auto corner = plant->RegisterCollisionGeometry(
            body, RigidTransformd(point),
            drake::geometry::Sphere(kCubeCornerRadius),
            "lcs_cube_corner_" + std::to_string(corners.size()), friction);
        corners.push_back(corner);
        for (const auto palm : palms) pairs.emplace_back(corner, palm);
      }
  for (int axis = 0; axis < 3 && settings.lcs_cube_edge_spheres; ++axis)
    for (int a : {-1, 1})
      for (int b : {-1, 1}) {
        // The midpoint of the edge along `axis`, inset as the corners.
        Vector3d point = Vector3d::Zero();
        point[(axis + 1) % 3] = a * (half[(axis + 1) % 3] - kCubeCornerRadius);
        point[(axis + 2) % 3] = b * (half[(axis + 2) % 3] - kCubeCornerRadius);
        const auto edge = plant->RegisterCollisionGeometry(
            body, RigidTransformd(point), drake::geometry::Sphere(kCubeCornerRadius),
            "lcs_cube_edge_" + std::to_string(corners.size()), friction);
        corners.push_back(edge);
        for (const auto palm : palms) pairs.emplace_back(edge, palm);
      }
  auto proxies = corners;
  proxies.insert(proxies.end(), palms.begin(), palms.end());
  scene_graph->collision_filter_manager().Apply(
      drake::geometry::CollisionFilterDeclaration()
          .ExcludeBetween(drake::geometry::GeometrySet(proxies),
                          drake::geometry::GeometrySet(existing))
          .ExcludeWithin(drake::geometry::GeometrySet(corners)));
  DRAKE_THROW_UNLESS(pairs.size() == corners.size() * palms.size());
  return pairs;
}
VectorXd JointState(const VectorXd& q, const VectorXd& v,
                    const VectorXd& cube) {
  DRAKE_THROW_UNLESS(q.size() == 20 && v.size() == 20 && cube.size() == 13 &&
                     q.allFinite() && v.allFinite() && cube.allFinite());
  VectorXd state(53);
  state << q, cube.head(7), v, cube.tail(6);
  DRAKE_THROW_UNLESS(state.segment<4>(20).norm() > 1e-12);
  state.segment<4>(20).normalize();
  return state;
}
VectorXd ImplicitJointServo(const Plant& plant, Context* pc, const VectorXd& q,
                            const VectorXd& v, const VectorXd& command,
                            const VectorXd& stiffness, double period,
                            double speed_fraction, double damping_ratio) {
  DRAKE_THROW_UNLESS(
      q.size() == plant.num_positions() && v.size() == plant.num_velocities() &&
      command.size() == 20 && stiffness.size() == 20 && q.allFinite() &&
      v.allFinite() && command.allFinite() && stiffness.allFinite() &&
      (stiffness.array() > 0).all() && period > 0 && speed_fraction > 0 &&
      speed_fraction <= 1 && damping_ratio > 0);
  plant.SetPositions(pc, q);
  plant.SetVelocities(pc, VectorXd::Zero(plant.num_velocities()));
  MatrixXd mass(plant.num_velocities(), plant.num_velocities());
  plant.CalcMassMatrix(*pc, &mass);
  MatrixXd effective = mass.topLeftCorner(20, 20);
  VectorXd drive(20);
  const VectorXd lower = plant.GetPositionLowerLimits().head(20),
                 upper = plant.GetPositionUpperLimits().head(20);
  for (int j = 0; j < 20; ++j) {
    const double damping =
        2 * damping_ratio * std::sqrt(stiffness[j] * mass(j, j));
    effective(j, j) += period * damping + period * period * stiffness[j];
    drive[j] =
        stiffness[j] * (std::clamp(command[j], lower[j], upper[j]) - q[j]) -
        (damping + period * stiffness[j]) * v[j];
  }
  // Implicit PD has the requested static stiffness even when explicit PD
  // would be unstable on a tiny distal inertia at the servo sample period.
  VectorXd acceleration = effective.ldlt().solve(drive);
  // A spring release must not accelerate a small distal inertia beyond its
  // URDF speed bound in one sample. Reserve room for contact impulses.
  const VectorXd speed = speed_fraction * plant.GetVelocityUpperLimits().head(20);
  for (int j = 0; j < 20; ++j) {
    // Brake before a mechanical stop, rather than arriving at the stop with
    // finite speed and relying on its compliant collision impulse. This
    // velocity envelope tends to zero at the exact URDF bound; it does not
    // remove any portion of the permitted joint range.
    const double braking_time = std::max(.04, period);
    const double lower_speed =
        std::clamp((lower[j] - q[j]) / braking_time, -speed[j], speed[j]);
    const double upper_speed =
        std::clamp((upper[j] - q[j]) / braking_time, -speed[j], speed[j]);
    acceleration[j] =
        std::clamp(acceleration[j], (lower_speed - v[j]) / period,
                    (upper_speed - v[j]) / period);
  }
  VectorXd torque = mass.topLeftCorner(20, 20) * acceleration -
                    plant.CalcGravityGeneralizedForces(*pc).head(20);
  for (int j = 0; j < 20; ++j) {
    const double effort =
        plant.get_joint_actuator(drake::multibody::JointActuatorIndex(j))
            .effort_limit();
    torque[j] = std::clamp(torque[j], -effort, effort);
  }
  return torque;
}
ContactGroups HandCubeContactPairs(
    const Plant& plant, Index hand, Index cube, const std::string& side,
    const ContactPairs& palm_contacts) {
  // The object's own collision shapes (the cube or rod mesh, the jack's
  // three capsules): its geometries that are not LCS environment proxies
  // (those appear in palm_contacts). With the cube mesh itself against the
  // palm ("mesh"), every geometry is in palm_contacts: then all of them.
  // The palm group holds the environment pairs, and C3 resolves the closest.
  std::vector<drake::geometry::GeometryId> cube_geometries;
  const auto all_geometries =
      plant.GetCollisionGeometriesForBody(plant.GetBodyByName("cube", cube));
  for (const auto id : all_geometries)
    if (std::none_of(palm_contacts.begin(), palm_contacts.end(),
                     [id](const auto& pair) { return pair.first() == id || pair.second() == id; }))
      cube_geometries.push_back(id);
  if (cube_geometries.empty()) cube_geometries = all_geometries;
  DRAKE_THROW_UNLESS(!cube_geometries.empty() && !palm_contacts.empty());
  ContactGroups groups(6);
  for (int finger = 0; finger < kFingers; ++finger) {
    const std::string prefix =
        side.substr(0, 1) + "_" + kFingerNames[finger] + "_";
    for (const auto& index : plant.GetBodyIndices(hand)) {
      const auto& body = plant.get_body(index);
      if (body.name().compare(0, prefix.size(), prefix) != 0) continue;
      const auto geometries = plant.GetCollisionGeometriesForBody(body);
      // The URDF's fingertip frames are bodies without collision geometry.
      if (geometries.empty()) continue;
      DRAKE_THROW_UNLESS(geometries.size() == 1);
      for (const auto object : cube_geometries)
        groups[finger].emplace_back(geometries.front(), object);
    }
    DRAKE_THROW_UNLESS(groups[finger].size() == 4 * cube_geometries.size());
  }
  groups[5] = palm_contacts;
  return groups;
}
HandModel::HandModel(const Settings& s, bool cube, const std::string& hand_path,
                     const std::string& cube_path)
    : settings_(s), with_cube_(cube) {
  drake::systems::DiagramBuilder<double> builder;
  auto pair = drake::multibody::AddMultibodyPlantSceneGraph(&builder, 0.0);
  plant = &pair.plant;
  scene_graph = &pair.scene_graph;
  hand_index = AddHand(plant, scene_graph, s.hand,
                       hand_path.empty() ? HandModelPath(s.hand) : hand_path, true);
  if (GloveCovers() && hand_path.empty()) {
    // The simulator's glove surfaces (compliant.json pieces) on the covered
    // finger links, for the object clearance checks; they never touch the hand.
    const auto contact = Load<GloveContactPieces>("examples/wuji/urdf/wuji/meshes/" + s.hand +
                                                  "/cover/compliant/compliant.json");
    drake::geometry::GeometrySet pieces, hand_geometry;
    for (auto bi : plant->GetBodyIndices(hand_index))
      hand_geometry.Add(plant->GetCollisionGeometriesForBody(plant->get_body(bi)));
    for (const auto& [name, list] : contact.bodies) {
      if (name.find("wrist") != std::string::npos) continue;
      glove_pieces_.insert(name);
      for (size_t k = 0; k < list.size(); ++k)
        pieces.Add(plant->RegisterCollisionGeometry(
            plant->GetBodyByName(name, hand_index), RigidTransformd(),
            drake::geometry::Convex(list[k].mesh), name + "_glove_" + std::to_string(k),
            drake::multibody::CoulombFriction<double>(.8, .7)));
    }
    scene_graph->collision_filter_manager().Apply(
        drake::geometry::CollisionFilterDeclaration()
            .ExcludeBetween(pieces, hand_geometry)
            .ExcludeWithin(pieces));
  }
  if (cube)
    cube_index = drake::multibody::Parser(plant)
                     .AddModels(cube_path.empty() ? s.sim.object_models.at(0)
                                                  : cube_path)
                     .at(0);
  plant->Finalize();
  diagram = builder.Build();
  context = diagram->CreateDefaultContext();
  pc = &plant->GetMyMutableContextFromRoot(context.get());
  lower = plant->GetPositionLowerLimits().head(20);
  upper = plant->GetPositionUpperLimits().head(20);
  velocity_limits = plant->GetVelocityUpperLimits().head(20);
  effort_limits.resize(20);
  for (auto ai : plant->GetJointActuatorIndices(hand_index))
    effort_limits[plant->get_joint_actuator(ai).input_start()] =
        plant->get_joint_actuator(ai).effort_limit();
  for (int i = 0; i < 5; ++i)
    tips[i] = &plant->GetFrameByName(s.hand.substr(0, 1) + "_" +
                                     kFingerNames[i] + "_contact_tip");
  palm_geometries_ = plant->GetCollisionGeometriesForBody(
      plant->GetBodyByName(s.hand.substr(0, 1) + "_wrist", hand_index));
  for (int i = 0; i < 5; ++i)
    for (auto id : plant->GetCollisionGeometriesForBody(tips[i]->body()))
      if (scene_graph->model_inspector().GetName(id).find("_tip_patch") !=
          std::string::npos)
        {
          tip_geometries_[i] = id;
          tip_radii_[i] = dynamic_cast<const drake::geometry::Sphere&>(
              scene_graph->model_inspector().GetShape(id)).radius();
        }
  // The links' surfaces against the object. With the glove (SetGloveCovers)
  // the covered links are their compliant glove pieces (registered in the
  // constructor, as in wuji_sim) and the cover meshes are skipped: Drake uses
  // a mesh's convex hull here, which would fill the curved cover shells.
  for (auto bi : plant->GetBodyIndices(hand_index)) {
    const auto& body = plant->get_body(bi);
    if (body.name().find("wrist") != std::string::npos || IsCoverLink(body.name())) continue;
    const bool gloved = glove_pieces_.count(body.name()) > 0;
    for (auto geom : plant->GetCollisionGeometriesForBody(body)) {
      const std::string name = scene_graph->model_inspector().GetName(geom);
      if (name.find("_tip_patch") != std::string::npos) continue;
      if (gloved && name.find("_glove_") == std::string::npos) continue;
      non_tip_.emplace_back(geom, &body);
    }
  }
  if (cube) {
    cube_geometries_ = plant->GetCollisionGeometriesForBody(
        plant->GetBodyByName("cube", cube_index));
    DRAKE_THROW_UNLESS(!cube_geometries_.empty());
    SetCube(s.initial_cube);
  }
  SetState(s.initial_q);
}
void HandModel::SetState(const VectorXd& q, const VectorXd& v) {
  plant->SetPositions(pc, hand_index, q);
  plant->SetVelocities(pc, hand_index, v);
}
void HandModel::SetCube(const VectorXd& cube) {
  plant->SetPositions(pc, cube_index, cube.head(7));
  plant->SetVelocities(
      pc, cube_index,
      cube.size() == 13 ? VectorXd(cube.tail(6)) : VectorXd::Zero(6));
}
MatrixXd HandModel::Positions(const VectorXd& q) {
  SetState(q);
  MatrixXd xyz(5, 3);
  for (int i = 0; i < 5; ++i)
    xyz.row(i) = tips[i]->CalcPoseInWorld(*pc).translation().transpose();
  return xyz;
}
MatrixXd HandModel::Jacobian(const VectorXd& q) {
  SetState(q);
  MatrixXd J(15, 20);
  for (int i = 0; i < 5; ++i) {
    MatrixXd full(3, plant->num_velocities());
    plant->CalcJacobianTranslationalVelocity(
        *pc, JacobianWrtVariable::kV, *tips[i], Vector3d::Zero(),
        plant->world_frame(), plant->world_frame(), &full);
    J.middleRows(3 * i, 3) = full.leftCols(20);
  }
  return J;
}
VectorXd HandModel::TipCubeClearances(const VectorXd& q) {
  VectorXd result = VectorXd::Constant(5, 1e6);
  if (!with_cube_) return result;
  const auto X =
      plant->EvalBodyPoseInWorld(*pc, plant->GetBodyByName("cube", cube_index));
  const auto points = Positions(q);
  for (int i = 0; i < 5; ++i)
    result[i] = ObjectSignedDistance(settings_.object, X.inverse() * points.row(i).transpose()) -
                tip_radii_[i];
  return result;
}
double HandModel::TipCubeClearance(const VectorXd& q) {
  return TipCubeClearances(q).minCoeff();
}
bool HandModel::Safe(const VectorXd& q, double clearance) {
  if (clearance < 0) clearance = settings_.osc.non_tip_clearance;
  if (!q.allFinite() || (q.array() < lower.array()).any() ||
      (q.array() > upper.array()).any())
    return false;
  const MatrixXd xyz = Positions(q);
  const auto& query = scene_graph->get_query_output_port()
                          .Eval<drake::geometry::QueryObject<double>>(
                              scene_graph->GetMyContextFromRoot(*context));
  for (int i = 0; i < 5; ++i) {
    for (auto palm : palm_geometries_)
      if (query.ComputeSignedDistancePairClosestPoints(tip_geometries_[i], palm)
              .distance < -.0002)
        return false;
    for (int j = 0; j < i; ++j)
      if ((xyz.row(i) - xyz.row(j)).norm() < tip_radii_[i] + tip_radii_[j] - .0002)
        return false;
  }
  for (const auto& pair : query.ComputePointPairPenetration()) {
    const auto* a =
        plant->GetBodyFromFrameId(query.inspector().GetFrameId(pair.id_A));
    const auto* b =
        plant->GetBodyFromFrameId(query.inspector().GetFrameId(pair.id_B));
    if (a->model_instance() == hand_index &&
        b->model_instance() == hand_index && pair.depth > 1e-5)
      return false;
  }
  if (!with_cube_) return true;
  const auto X =
      plant->EvalBodyPoseInWorld(*pc, plant->GetBodyByName("cube", cube_index));
  for (int i = 0; i < 5; ++i)
    if (ObjectSignedDistance(settings_.object, X.inverse() * xyz.row(i).transpose()) <
        tip_radii_[i] - .0002)
      return false;
  for (const auto& [geom, body] : non_tip_)
    for (const auto object : cube_geometries_)
      if (query.ComputeSignedDistancePairClosestPoints(geom, object).distance < clearance)
        return false;
  return true;
}
bool HandModel::JointSelfSafe(const VectorXd& q) {
  if (q.size() != 20 || !q.allFinite() || (q.array() < lower.array()).any() ||
      (q.array() > upper.array()).any())
    return false;
  SetState(q);
  const auto& query = scene_graph->get_query_output_port()
                          .Eval<drake::geometry::QueryObject<double>>(
                              scene_graph->GetMyContextFromRoot(*context));
  for (const auto& pair : query.ComputePointPairPenetration()) {
    if (dynamic_cast<const drake::geometry::Sphere*>(
            &query.inspector().GetShape(pair.id_A)) ||
        dynamic_cast<const drake::geometry::Sphere*>(
            &query.inspector().GetShape(pair.id_B)))
      continue;
    const auto* a =
        plant->GetBodyFromFrameId(query.inspector().GetFrameId(pair.id_A));
    const auto* b =
        plant->GetBodyFromFrameId(query.inspector().GetFrameId(pair.id_B));
    if (a->model_instance() == hand_index &&
        b->model_instance() == hand_index && pair.depth > 1e-5)
      return false;
  }
  return true;
}
bool HandModel::SolveIk(const MatrixXd& target, const VectorXd& seed,
                        VectorXd* result, double clearance, double tolerance) {
  if (clearance < 0) clearance = settings_.osc.non_tip_clearance;
  if (target.rows() != 5 || target.cols() != 3 || !target.allFinite())
    return false;
  VectorXd q = seed;
  const MatrixXd seed_xyz = Positions(seed);
  for (int i = 0; i < 5; ++i) {
    if ((target.row(i) - seed_xyz.row(i)).norm() <= tolerance) continue;
    // Seed straight chains on their curled side of the IK singularity. Drake
    // permits distal hyperextension; starting on that branch can drive both
    // distal joints into their lower limits before reaching a nearby target.
    q[4 * i + 2] = std::max(q[4 * i + 2], .1);
    q[4 * i + 3] = std::max(q[4 * i + 3], .1);
  }
  for (int iter = 0; iter < 70; ++iter) {
    const MatrixXd xyz = Positions(q), J = Jacobian(q);
    VectorXd delta = VectorXd::Zero(20);
    for (int i = 0; i < 5; ++i) {
      const auto Ji = J.block(3 * i, 4 * i, 3, 4);
      const Vector3d error = (target.row(i) - xyz.row(i)).transpose();
      delta.segment(4 * i, 4) =
          Ji.transpose() *
          (Ji * Ji.transpose() + 1e-6 * Eigen::Matrix3d::Identity())
              .ldlt()
              .solve(error);
      // Prefer the calibrated curled branch when the nearly straight open
      // chain admits two bends. The opposite branch can fold through an
      // adjacent finger despite reaching the same fingertip position.
      if (error.norm() > tolerance) {
        const Eigen::JacobiSVD<MatrixXd> svd(Ji, Eigen::ComputeFullV);
        const Eigen::Vector4d null = svd.matrixV().col(3);
        delta.segment(4 * i, 4) +=
            .02 * null *
            null.dot(settings_.initial_q.segment(4 * i, 4) -
                     q.segment(4 * i, 4));
      }
    }
    const double scale =
        std::min(1.0, .08 / std::max(delta.cwiseAbs().maxCoeff(), 1e-12));
    q = (q + scale * delta).cwiseMax(lower).cwiseMin(upper);
    if ((Positions(q) - target).rowwise().norm().maxCoeff() < tolerance) {
      if (Safe(q, clearance)) {
        *result = q;
        return true;
      }
      if (!with_cube_) return false;
      // Each fingertip leaves one redundant joint DOF. Use that freedom to
      // clear the real palm's closely spaced mounting housings while retaining
      // the Cartesian target, rather than rejecting a feasible IK branch.
      const MatrixXd target_J = Jacobian(q);
      const auto& query = scene_graph->get_query_output_port()
                              .Eval<drake::geometry::QueryObject<double>>(
                                  scene_graph->GetMyContextFromRoot(*context));
      MatrixXd projector = MatrixXd::Identity(20, 20);
      for (int i = 0; i < 5; ++i) {
        const auto Ji = target_J.block(3 * i, 4 * i, 3, 4);
        projector.block(4 * i, 4 * i, 4, 4) -=
            Ji.transpose() *
            (Ji * Ji.transpose() + 1e-9 * Eigen::Matrix3d::Identity())
                .ldlt()
                .solve(Ji);
      }
      VectorXd correction = VectorXd::Zero(20);
      for (const auto& [geom, body] : non_tip_)
      for (const auto object : cube_geometries_) {
        const auto pair = query.ComputeSignedDistancePairClosestPoints(geom, object);
        if (pair.distance >= clearance) continue;
        MatrixXd point_J(3, plant->num_velocities());
        plant->CalcJacobianTranslationalVelocity(
            *pc, JacobianWrtVariable::kV, body->body_frame(), pair.p_ACa,
            plant->world_frame(), plant->world_frame(), &point_J);
        const VectorXd gradient =
            point_J.leftCols(20).transpose() * pair.nhat_BA_W;
        const VectorXd direction = projector * gradient;
        const double gain = gradient.dot(direction);
        if (gain > 1e-12)
          correction +=
              direction * std::min((clearance + 1e-5 - pair.distance) / gain,
                                   .04 / std::max(direction.norm(), 1e-12));
      }
      for (const auto& pair : query.ComputePointPairPenetration()) {
        const auto* a =
            plant->GetBodyFromFrameId(query.inspector().GetFrameId(pair.id_A));
        const auto* b =
            plant->GetBodyFromFrameId(query.inspector().GetFrameId(pair.id_B));
        if (a->model_instance() != hand_index ||
            b->model_instance() != hand_index || pair.depth <= 1e-5)
          continue;
        MatrixXd JA(3, plant->num_velocities()), JB = JA;
        plant->CalcJacobianTranslationalVelocity(
            *pc, JacobianWrtVariable::kV, a->body_frame(),
            plant->EvalBodyPoseInWorld(*pc, *a).inverse() * pair.p_WCa,
            plant->world_frame(), plant->world_frame(), &JA);
        plant->CalcJacobianTranslationalVelocity(
            *pc, JacobianWrtVariable::kV, b->body_frame(),
            plant->EvalBodyPoseInWorld(*pc, *b).inverse() * pair.p_WCb,
            plant->world_frame(), plant->world_frame(), &JB);
        const VectorXd gradient =
            (JA - JB).leftCols(20).transpose() * pair.nhat_BA_W;
        const VectorXd direction = projector * gradient;
        const double gain = gradient.dot(direction);
        if (gain > 1e-12)
          correction +=
              direction * std::min((pair.depth + .0001) / gain,
                                   .04 / std::max(direction.norm(), 1e-12));
      }
      if (correction.norm() < 1e-8)
        correction = .02 * projector * (settings_.initial_q - q);
      if (correction.norm() < 1e-8) return false;
      q = (q + correction).cwiseMax(lower).cwiseMin(upper);
    }
  }
  return false;
}
VectorXd HandModel::State(const VectorXd& q, const VectorXd& v,
                          const VectorXd& cube) {
  return JointState(q, v, cube);
}

VectorXd FingerContactForces(const Plant& plant, const Context& context,
                             Index hand, const std::string& side) {
  const auto& results =
      plant.get_contact_results_output_port()
          .Eval<drake::multibody::ContactResults<double>>(context);
  return FingerContactForces(plant, results, hand, side);
}
VectorXd FingerContactForces(
    const Plant& plant, const drake::multibody::ContactResults<double>& results,
    Index hand, const std::string& side) {
  VectorXd forces = VectorXd::Zero(15);
  for (int k = 0; k < results.num_point_pair_contacts(); ++k) {
    const auto& contact = results.point_pair_contact_info(k);
    for (int i = 0; i < 5; ++i) {
      std::vector<drake::geometry::GeometryId> geometries;
      for (const auto& index : plant.GetBodyIndices(hand)) {
        const auto& body = plant.get_body(index);
        if (FingerOfLink(body.name(), side) != i) continue;
        const auto shapes = plant.GetCollisionGeometriesForBody(body);
        geometries.insert(geometries.end(), shapes.begin(), shapes.end());
      }
      const bool is_a =
          std::find(geometries.begin(), geometries.end(),
                    contact.point_pair().id_A) != geometries.end();
      const bool is_b =
          std::find(geometries.begin(), geometries.end(),
                    contact.point_pair().id_B) != geometries.end();
      if (is_a &&
          plant.get_body(contact.bodyB_index()).model_instance() != hand)
        forces.segment(3 * i, 3) -= contact.contact_force();
      if (is_b &&
          plant.get_body(contact.bodyA_index()).model_instance() != hand)
        forces.segment(3 * i, 3) += contact.contact_force();
    }
  }
  return forces;
}
}  // namespace dairlib::wuji

namespace dairlib::wuji {
Settings OptunaSettings(const std::string& side, const OptunaScenario& scenario,
                        const std::string& c3_options_file) {
  Settings settings(side);
  DRAKE_THROW_UNLESS(scenario.duration == 20 && scenario.settling_duration > 0);
  DRAKE_THROW_UNLESS(scenario.fall_penalty > M_PI &&
                     scenario.fall_drop_below_palm > 0 &&
                     scenario.max_cube_distance > kCubeSize);
  if (!c3_options_file.empty())
    settings.controller.sampling_c3_options =
        Load<SamplingC3Options>(c3_options_file);
  settings.initial_q =
      side == "right" ? scenario.q_init_right : scenario.q_init_left;
  settings.initial_cube.resize(7);
  settings.initial_cube << 1, 0, 0, 0,
      (side == "right" ? scenario.cube_center_right
                       : scenario.cube_center_left);
  DRAKE_THROW_UNLESS(settings.initial_q.size() == 20 &&
                     settings.initial_q.allFinite() &&
                     settings.initial_cube.allFinite());
  HandModel model(settings);
  // The scenario was calibrated on the bare hand; with the glove its cube can
  // overlap the thicker covers (task folders replace this start: UseTask).
  if (GloveCovers()) {
    if (!model.Safe(settings.initial_q))
      drake::log()->warn("OptunaSettings: the bare-hand scenario start is not clear of the glove");
  } else {
    DRAKE_THROW_UNLESS(model.Safe(settings.initial_q));
  }
  const MatrixXd tips = model.Positions(settings.initial_q);
  for (int i = 0; i < 5; ++i)
    settings.geometry.initial_positions[i] = tips.row(i).transpose();
  return settings;
}

double QuaternionError(const Eigen::Vector4d& goal,
                       const Eigen::Vector4d& actual) {
  DRAKE_THROW_UNLESS(goal.allFinite() && actual.allFinite() &&
                     goal.norm() > 1e-12 && actual.norm() > 1e-12);
  return 2 *
         std::acos(std::clamp(
             std::abs(goal.normalized().dot(actual.normalized())), 0.0, 1.0));
}
Eigen::Vector4d YawGoal(const Eigen::Vector4d& initial, double yaw) {
  DRAKE_THROW_UNLESS(initial.allFinite() && initial.norm() > 1e-12);
  const Eigen::Quaterniond q(initial[0], initial[1], initial[2], initial[3]);
  const Eigen::Quaterniond goal =
      Eigen::Quaterniond(Eigen::AngleAxisd(yaw, Vector3d::UnitZ())) *
      q.normalized();
  return {goal.w(), goal.x(), goal.y(), goal.z()};
}
Eigen::Vector4d RollGoal(const Eigen::Vector4d& initial, double roll) {
  DRAKE_THROW_UNLESS(initial.allFinite() && initial.norm() > 1e-12);
  const Eigen::Quaterniond q(initial[0], initial[1], initial[2], initial[3]);
  const Eigen::Quaterniond goal =
      Eigen::Quaterniond(Eigen::AngleAxisd(roll, Vector3d::UnitX())) *
      q.normalized();
  return {goal.w(), goal.x(), goal.y(), goal.z()};
}
bool CubeHasFallen(const Settings& settings, const OptunaScenario& scenario,
                   const Vector3d& position) {
  return !position.allFinite() ||
         position.z() <
             settings.geometry.palm_top - scenario.fall_drop_below_palm ||
         (position - settings.initial_cube.tail<3>()).norm() >
             scenario.max_cube_distance;
}
}  // namespace dairlib::wuji

namespace dairlib::wuji {
WujiKinematics::WujiKinematics(const Settings& settings)
    : initial_cube_(settings.initial_cube) {
  set_name("wuji_kinematics");
  DeclareVectorInputPort("x_hand", systems::OutputVector<double>(20, 20, 20));
  DeclareVectorInputPort("x_object", systems::StateVector<double>(7, 6));
  DeclareVectorOutputPort("x_lcs", systems::TimestampedVector<double>(53),
                          &WujiKinematics::Output);
}
void WujiKinematics::Output(const Context& context,
                            systems::TimestampedVector<double>* output) const {
  const auto* hand = EvalVectorInput<systems::OutputVector>(context, 0);
  const auto* object = EvalVectorInput<systems::StateVector>(context, 1);
  VectorXd cube(13);
  cube << object->GetPositions(), object->GetVelocities();
  if (cube.head<4>().norm() < 1e-12) cube.head(7) = initial_cube_;
  cube.head<4>().normalize();
  output->get_mutable_data() =
      JointState(hand->GetPositions(), hand->GetVelocities(), cube);
  output->set_timestamp(hand->get_timestamp());
}
WujiStateSender::WujiStateSender(int size, const std::string& prefix) {
  DeclareVectorInputPort("state", systems::TimestampedVector<double>(size));
  for (int i = 0; i < size; ++i)
    names_.push_back(prefix + "_" + std::to_string(i));
  DeclareAbstractOutputPort("lcmt_c3_state", &WujiStateSender::Output);
}
void WujiStateSender::Output(const Context& context,
                             lcmt_c3_state* output) const {
  const auto* state = EvalVectorInput<systems::TimestampedVector>(context, 0);
  output->utime = std::llround(state->get_timestamp() * 1e6);
  output->num_states = names_.size();
  output->state_names = names_;
  const auto& value = state->get_data();
  output->state.assign(value.data(), value.data() + value.size());
}
}  // namespace dairlib::wuji

namespace dairlib::wuji {
void MergeBaseFingerLinksForContactResolution(
    const drake::multibody::MultibodyPlant<double>& plant,
    const std::string& hand, systems::LLMC3Controller* controller) {
  const std::string prefix = hand.substr(0, 1) + "_";
  for (int f = 1; f < kFingers; ++f) {
    const std::string base = prefix + kFingerNames[f] + "_proximal";
    DRAKE_THROW_UNLESS(plant.HasBodyNamed(base) &&
                       plant.HasBodyNamed(base + "_abd"));
    controller->set_contact_resolution_body_alias(
        plant.GetBodyByName(base + "_abd").index(),
        plant.GetBodyByName(base).index());
  }
}
}  // namespace dairlib::wuji

namespace dairlib::wuji {
systems::LLMC3Controller::StateConstraint CubeCenterlineConstraint(
    double max_dx, const VectorXd& x, int cube_position_index) {
  return CubeBandConstraint(0, max_dx, x, cube_position_index);
}
systems::LLMC3Controller::StateConstraint CubeMinConstraint(
    double min, const VectorXd& x, int index) {
  DRAKE_THROW_UNLESS(std::isfinite(min) && index >= 0 && index < x.size());
  Eigen::RowVectorXd row = Eigen::RowVectorXd::Zero(x.size());
  row[index] = 1;
  return {row, std::min(min, x[index]), 1e3};
}
systems::LLMC3Controller::StateConstraint CubeBandConstraint(
    double center, double half_width, const VectorXd& x, int index) {
  DRAKE_THROW_UNLESS(half_width >= 0 && index >= 0 && index < x.size());
  Eigen::RowVectorXd row = Eigen::RowVectorXd::Zero(x.size());
  row[index] = 1;
  const double now = x[index];
  return {row, std::min(center - half_width, now),
          std::max(center + half_width, now)};
}
double SupportDepth(const std::string& object, const Eigen::Matrix3d& R_WB) {
  const Vector3d up = R_WB.row(2).transpose().cwiseAbs();  // world z, body frame
  if (object == "cube")
    return (kCubeSize / 2 - kCubeFilletRadius) * up.sum() + kCubeFilletRadius;
  if (object == "rod")
    return (kRodHalf - Vector3d::Constant(kRodFilletRadius)).dot(up) + kRodFilletRadius;
  DRAKE_THROW_UNLESS(object == "jack");
  return kJackHalfLength * up.maxCoeff() + kJackRadius;
}
double MinSupportDepth(const std::string& object) {
  if (object == "cube") return kCubeSize / 2;  // a face down
  if (object == "rod") return kRodHalf.minCoeff();  // a long side down
  DRAKE_THROW_UNLESS(object == "jack");
  return kJackHalfLength / std::sqrt(3.) + kJackRadius;  // three capsule ends down
}
systems::LLMC3Controller::StateConstraint PalmDepthConstraint(
    const Settings& settings, const VectorXd& x, int cube_position_index,
    double* support_level) {
  DRAKE_THROW_UNLESS(settings.palm_max_penetration >= 0 && support_level != nullptr &&
                     cube_position_index >= 4 && cube_position_index + 3 <= x.size());
  const RigidTransformd& X_WH = HandWorldPose();
  const Vector3d n = X_WH.rotation() * Vector3d::UnitZ();  // out of the palm
  // The support level of an object pose (quaternion wxyz, then position).
  auto level_of = [&](const VectorXd& pose) {
    const Eigen::Quaterniond q(pose[0], pose[1], pose[2], pose[3]);
    return n.dot(pose.tail<3>()) -
           SupportDepth(settings.object, q.normalized().toRotationMatrix());
  };
  if (settings.table) {
    *support_level = n.dot(X_WH * Vector3d(0, 0, settings.geometry.palm_top));
  } else {
    if (std::isnan(*support_level)) {
      DRAKE_THROW_UNLESS(settings.initial_cube.size() == 7);
      *support_level = level_of(settings.initial_cube);
    }
    const VectorXd pose = x.segment<7>(cube_position_index - 4);
    if (pose.head<4>().norm() > .5)
      *support_level = std::min(*support_level, level_of(pose));
  }
  Eigen::RowVectorXd row = Eigen::RowVectorXd::Zero(x.size());
  row.segment<3>(cube_position_index) = n.transpose();
  const double bound =
      *support_level + MinSupportDepth(settings.object) - settings.palm_max_penetration;
  const double now = row.dot(x);
  return {row, std::min(bound, now), 1e3};
}
}  // namespace dairlib::wuji
