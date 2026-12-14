#include "systems/visualization/c3_inspector.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <iostream>
#include <sstream>

#include <gflags/gflags.h>

#include "systems/visualization/meshcat_hide.h"

#include "drake/geometry/scene_graph.h"
#include "drake/geometry/shape_specification.h"
#include "drake/math/rigid_transform.h"
#include "drake/math/rotation_matrix.h"
#include "drake/multibody/parsing/parser.h"
#include "drake/multibody/plant/multibody_plant.h"
#include "drake/systems/framework/diagram_builder.h"

DEFINE_string(c3_inspection_channel, "",
              "C3 inspector: draw every C3 solve's ADMM QPs, C3 solution, LCS "
              "rollout and mode-fixed QP from this lcmt_c3_inspection channel "
              "(the controller's --c3_inspection_channel); empty: off. See "
              "systems/visualization/c3_inspector.h.");
DEFINE_string(c3_inspection_freeze, "",
              "C3 inspector: comma-separated freeze_experiment.py programs "
              "(simulator first) its 'freeze / resume (C3 inspector)' button "
              "(key P) stops and continues; empty: no button.");
DEFINE_double(c3_inspection_force_scale, -1,
              "C3 inspector: initial force arrow length per newton (m/N); <= 0 "
              "keeps the robot's default.");

namespace dairlib::systems {

using drake::geometry::Cylinder;
using drake::geometry::Rgba;
using drake::geometry::Role;
using drake::geometry::Sphere;
using drake::math::RigidTransformd;
using drake::math::RotationMatrixd;
using Eigen::Matrix4d;
using Eigen::Vector3d;
using Eigen::VectorXd;

namespace {
constexpr char kStepSlider[] = "C3 inspector step";
constexpr char kPrevButton[] = "previous C3 step (J)";
constexpr char kNextButton[] = "next C3 step (K)";
constexpr char kForceSlider[] = "C3 force scale (m/N)";
constexpr char kFreezeButton[] = "freeze / resume (C3 inspector)";
constexpr char kFreezeScript[] = "systems/visualization/freeze_experiment.py";
// Overlay layers, by lcmt_c3_inspection_layer kind, then the selected step.
constexpr int kNumOverlays = 3;
const char* const kLayerNames[] = {"C3 solution", "LCS rollout",
                                   "mode-fixed QP", "selected step"};
const int kLayerKinds[] = {1, 2, 3, -1};

double Now() {
  return std::chrono::duration<double>(
             std::chrono::steady_clock::now().time_since_epoch())
      .count();
}

Matrix4d Hidden() {
  Matrix4d X = Matrix4d::Identity();
  X.topLeftCorner<3, 3>() *= 1e-9;
  return X;
}

// A transform taking the unit z axis to `dir`, scaled (sx, sy, sz), at `p`.
Matrix4d Scaled(const Vector3d& p, const Vector3d& dir, double sx, double sy,
                double sz) {
  Matrix4d X = Matrix4d::Identity();
  X.topLeftCorner<3, 3>() = RotationMatrixd::MakeFromOneVector(dir, 2).matrix() *
                            Vector3d(sx, sy, sz).asDiagonal();
  X.topRightCorner<3, 1>() = p;
  return X;
}

std::string Quote(const std::string& s) {
  std::string out = "'";
  for (char c : s) out += c == '\'' ? std::string("'\\''") : std::string(1, c);
  return out + "'";
}

std::vector<std::string> SplitCommas(const std::string& s) {
  std::vector<std::string> out;
  std::stringstream ss(s);
  std::string item;
  while (std::getline(ss, item, ','))
    if (!item.empty()) out.push_back(item);
  return out;
}
}  // namespace

C3Inspector::C3Inspector(std::shared_ptr<drake::geometry::Meshcat> meshcat,
                         Config config)
    : meshcat_(std::move(meshcat)),
      config_(std::move(config)),
      lcm_(config_.lcm_url),
      subscriber_(&lcm_, config_.channel),
      force_scale_(config_.force_scale) {
  // Each object's illustration geometry in its model frame (default pose).
  for (const auto& file : config_.object_model_files) {
    drake::systems::DiagramBuilder<double> builder;
    auto [plant, scene_graph] =
        drake::multibody::AddMultibodyPlantSceneGraph(&builder, 0.0);
    drake::multibody::Parser(&plant).AddModels(file);
    plant.Finalize();
    auto diagram = builder.Build();
    auto context = diagram->CreateDefaultContext();
    const auto& plant_context = plant.GetMyContextFromRoot(*context);
    const auto& inspector = scene_graph.model_inspector();
    std::vector<ObjectShape> shapes;
    for (drake::multibody::BodyIndex b(0); b < plant.num_bodies(); ++b) {
      if (b == plant.world_body().index()) continue;
      const RigidTransformd X_OB = plant.get_body(b).EvalPoseInWorld(plant_context);
      for (const auto id : inspector.GetGeometries(
               plant.GetBodyFrameIdOrThrow(b), Role::kIllustration)) {
        ObjectShape shape;
        shape.shape = inspector.GetShape(id).Clone();
        shape.X_OG = (X_OB * inspector.GetPoseInFrame(id)).GetAsMatrix4();
        shapes.push_back(std::move(shape));
      }
    }
    object_shapes_.push_back(std::move(shapes));
  }
  const Rgba colors[] = {Rgba(0.15, 0.45, 1.0), Rgba(1.0, 0.55, 0.0),
                         Rgba(0.1, 0.75, 0.25), Rgba(0.85, 0.15, 0.85)};
  for (int i = 0; i < kNumOverlays + 1; ++i) {
    Layer layer;
    layer.name = kLayerNames[i];
    layer.path = "/" + config_.path + "/" + layer.name;
    layer.color = colors[i];
    layers_.push_back(layer);
  }
  meshcat_->AddButton(kPrevButton, "KeyJ");
  meshcat_->AddButton(kNextButton, "KeyK");
  meshcat_->AddSlider(kForceSlider, 0, 20 * config_.force_scale,
                      config_.force_scale / 100, config_.force_scale);
  if (!config_.freeze_programs.empty())
    meshcat_->AddButton(kFreezeButton, "KeyP");
  std::cout << "[C3 inspector] listening on " << config_.channel << std::endl;
}

void C3Inspector::Poll() {
  lcm_.HandleSubscriptions(0);
  if (subscriber_.count() != handled_count_) {
    handled_count_ = subscriber_.count();
    last_ = subscriber_.message();
    dirty_ = true;
  }
  // Controls.
  if (num_steps_ > 0) {
    const double value = meshcat_->GetSliderValue(kStepSlider);
    double target = value;
    const int prev = meshcat_->GetButtonClicks(kPrevButton);
    const int next = meshcat_->GetButtonClicks(kNextButton);
    if (prev != prev_clicks_) target = std::max(1.0, target - (prev - prev_clicks_));
    if (next != next_clicks_)
      target = std::min<double>(num_steps_, target + (next - next_clicks_));
    prev_clicks_ = prev;
    next_clicks_ = next;
    if (target != value) meshcat_->SetSliderValue(kStepSlider, target);
    if (target != slider_value_) {
      slider_value_ = target;
      dirty_ = true;
    }
  }
  const double scale = meshcat_->GetSliderValue(kForceSlider);
  if (scale != force_scale_) {
    force_scale_ = scale;
    dirty_ = true;
  }
  if (!config_.freeze_programs.empty()) {
    const int clicks = meshcat_->GetButtonClicks(kFreezeButton);
    if (clicks != freeze_clicks_) {
      freeze_clicks_ = clicks;
      std::string command = std::string("python3 ") + kFreezeScript + " toggle";
      for (const auto& program : config_.freeze_programs)
        command += " " + Quote(program);
      if (std::system(command.c_str()) != 0)
        std::cerr << "[C3 inspector] freeze_experiment.py failed" << std::endl;
    }
  }
  const double now = Now();
  if (dirty_ && last_ && now - last_redraw_ >= config_.min_redraw_period) {
    Draw(*last_);
    last_redraw_ = now;
  }
}

void C3Inspector::UpdateSlider(int num_steps) {
  if (num_steps == num_steps_) return;
  // The slider's range is fixed when it is added: re-add it for a different
  // number of steps (do_final_rollout changed), keeping the selection.
  if (num_steps_ > 0) meshcat_->DeleteSlider(kStepSlider);
  num_steps_ = num_steps;
  slider_value_ = std::clamp<double>(slider_value_, 1, std::max(num_steps, 1));
  if (num_steps > 0)
    meshcat_->AddSlider(kStepSlider, 1, std::max(num_steps, 2), 1,
                        slider_value_);
}

void C3Inspector::Draw(const lcmt_c3_inspection& message) {
  dirty_ = false;
  if (!built_) Build(message);
  UpdateSlider(message.num_layers);
  // Overlays: the layer of each kind (none without the final rollout).
  for (int i = 0; i < kNumOverlays; ++i) {
    const lcmt_c3_inspection_layer* data = nullptr;
    for (const auto& layer : message.layers)
      if (layer.kind == kLayerKinds[i]) data = &layer;
    DrawLayer(&layers_[i], data, message);
  }
  const int selected = std::clamp<int>(std::lround(slider_value_) - 1, 0,
                                       std::max(message.num_layers - 1, 0));
  const lcmt_c3_inspection_layer* data =
      message.num_layers > 0 ? &message.layers[selected] : nullptr;
  if (data && (selected != selected_ || message.solve_count != printed_solve_)) {
    if (selected != selected_)
      std::cout << "[C3 inspector] step " << selected + 1 << "/"
                << message.num_layers << ": " << data->name
                << (data->ok ? "" : " (QP failed)")
                << (data->kind == 3
                        ? " slack " + std::to_string(data->slack_norm)
                        : std::string())
                << std::endl;
    printed_solve_ = message.solve_count;
  }
  selected_ = selected;
  DrawLayer(&layers_[kNumOverlays], data, message);
}

void C3Inspector::Build(const lcmt_c3_inspection&) {
  built_ = true;
  // The layers' "visible" is set once, here; afterwards it is the user's.
  for (int i = 0; i < kNumOverlays + 1; ++i) {
    meshcat_->SetTransform(layers_[i].path, RigidTransformd());
    meshcat_->SetProperty(layers_[i].path, "visible", i < kNumOverlays);
  }
}

void C3Inspector::EnsureNodes(Layer* layer, int knots, int contacts,
                              int actor_points, int num_objects) {
  const auto& c = layer->color;
  const Rgba object_color(c.r(), c.g(), c.b(), config_.object_alpha);
  const Rgba solid(c.r(), c.g(), c.b(), 0.9);
  const std::string& root = layer->path;
  const int segments = config_.actor_points ? config_.actor_segments.size() : 0;
  // Unit cone (base radius 1 at z = 0, tip at z = 1) for arrow heads.
  constexpr int kSides = 16;
  Eigen::Matrix3Xd cone(3, kSides + 2);
  Eigen::Matrix3Xi faces(3, 2 * kSides);
  for (int i = 0; i < kSides; ++i) {
    const double a = 2 * M_PI * i / kSides;
    cone.col(i) = Vector3d(std::cos(a), std::sin(a), 0);
    faces.col(i) = Eigen::Vector3i(i, (i + 1) % kSides, kSides);
    faces.col(kSides + i) = Eigen::Vector3i((i + 1) % kSides, i, kSides + 1);
  }
  cone.col(kSides) = Vector3d(0, 0, 1);
  cone.col(kSides + 1) = Vector3d::Zero();

  const auto make = [&](const std::string& path, auto&& create) {
    if (!created_.insert(path).second) return;
    create();
    meshcat_->SetTransform(path, Hidden());
    sent_[path] = Hidden();
  };
  for (int k = layer->knots; k < knots; ++k) {
    const std::string knot = root + "/knot_" + std::to_string(k);
    for (int i = 0; i < num_objects && i < static_cast<int>(object_shapes_.size());
         ++i) {
      const std::string object = knot + "/object_" + std::to_string(i);
      make(object, [&] {
        for (size_t j = 0; j < object_shapes_[i].size(); ++j) {
          const std::string fill = object + "/" + std::to_string(j);
          meshcat_->SetObject(fill, *object_shapes_[i][j].shape, object_color);
          meshcat_->SetTransform(fill, object_shapes_[i][j].X_OG);
        }
      });
    }
  }
  for (int k = 0; k < knots; ++k) {
    const std::string knot = root + "/knot_" + std::to_string(k);
    for (int p = 0; p < actor_points; ++p)
      make(knot + "/actor/" + std::to_string(p), [&] {
        meshcat_->SetObject(knot + "/actor/" + std::to_string(p),
                            Sphere(config_.actor_radius), solid);
      });
    for (int s = 0; s < segments; ++s)
      make(knot + "/actor/link_" + std::to_string(s), [&] {
        meshcat_->SetObject(knot + "/actor/link_" + std::to_string(s),
                            Cylinder(1, 1), solid);
      });
  }
  // Trajectories through the knots: Cartesian actor points and objects.
  for (int k = 0; k + 1 < knots; ++k) {
    if (!config_.actor_points)
      for (int p = 0; p < actor_points; ++p) {
        const std::string path = root + "/paths/actor_" + std::to_string(p) +
                                 "/" + std::to_string(k);
        make(path, [&] { meshcat_->SetObject(path, Cylinder(1, 1), solid); });
      }
    for (int i = 0; i < num_objects; ++i) {
      const std::string path = root + "/paths/object_" + std::to_string(i) +
                               "/" + std::to_string(k);
      make(path, [&] { meshcat_->SetObject(path, Cylinder(1, 1), solid); });
    }
  }
  for (int k = 0; k + 1 < knots; ++k)
    for (int contact = 0; contact < contacts; ++contact) {
      const std::string arrow = root + "/forces/knot_" + std::to_string(k) +
                                "/contact_" + std::to_string(contact);
      make(arrow + "/shaft",
           [&] { meshcat_->SetObject(arrow + "/shaft", Cylinder(1, 1), solid); });
      make(arrow + "/head", [&] {
        meshcat_->SetTriangleMesh(arrow + "/head", cone, faces, solid);
      });
    }
  layer->knots = std::max(layer->knots, knots);
  layer->contacts = std::max(layer->contacts, contacts);
  layer->actor_points = std::max(layer->actor_points, actor_points);
  layer->objects = std::max(layer->objects, num_objects);
  layer->segments = segments;
}

std::vector<Vector3d> C3Inspector::ActorPoints(
    const lcmt_c3_inspection& message, const VectorXd& x) const {
  if (config_.actor_points) return config_.actor_points(x.head(message.n_actor));
  std::vector<Vector3d> points;
  for (int e = 0; 3 * e + 2 < message.n_actor; ++e)
    points.push_back(x.segment<3>(3 * e));
  return points;
}

void C3Inspector::Show(const std::string& path, const Matrix4d& X) {
  const auto it = sent_.find(path);
  if (it != sent_.end() && it->second == X) return;
  meshcat_->SetTransform(path, X);
  sent_[path] = X;
}

void C3Inspector::Hide(const std::string& path) { Show(path, Hidden()); }

void C3Inspector::SetSegment(const std::string& path, const Vector3d& a,
                             const Vector3d& b, double radius) {
  const Vector3d d = b - a;
  const double length = d.norm();
  if (!(length > 1e-6) || !a.allFinite() || !b.allFinite()) {
    Hide(path);
    return;
  }
  Show(path, Scaled((a + b) / 2, d / length, radius, radius, length));
}

void C3Inspector::SetArrow(const std::string& path, const Vector3d& p,
                           const Vector3d& f) {
  const Vector3d v = force_scale_ * f;
  const double length = v.norm();
  if (!(length > 1e-5) || !p.allFinite()) {
    Hide(path + "/shaft");
    Hide(path + "/head");
    return;
  }
  const Vector3d dir = v / length;
  const double r = config_.force_radius;
  const double head = std::min(0.35 * length, 6 * r);
  const double shaft = length - head;
  if (shaft > 1e-6)
    Show(path + "/shaft",
         Scaled(p + dir * shaft / 2, dir, r, r, shaft));
  else
    Hide(path + "/shaft");
  Show(path + "/head", Scaled(p + dir * shaft, dir, 2.5 * r, 2.5 * r, head));
}

void C3Inspector::HideLayer(Layer* layer) { Hide(layer->path); }

void C3Inspector::DrawLayer(Layer* layer, const lcmt_c3_inspection_layer* data,
                            const lcmt_c3_inspection& message) {
  if (data == nullptr || data->num_states < 1) {
    HideLayer(layer);
    return;
  }
  Show(layer->path, Matrix4d::Identity());
  const int knots = data->num_states;
  const int steps = data->num_steps;
  const int contacts = data->num_contacts;
  // Actor point count from the first knot.
  const auto state = [&](int k) {
    VectorXd x(data->n_x);
    for (int j = 0; j < data->n_x; ++j) x[j] = data->x[k][j];
    return x;
  };
  std::vector<std::vector<Vector3d>> actor(knots);
  for (int k = 0; k < knots; ++k) actor[k] = ActorPoints(message, state(k));
  const int actor_points = actor[0].size();
  EnsureNodes(layer, knots, contacts, actor_points, message.num_objects);
  const std::string& root = layer->path;

  std::vector<std::vector<Vector3d>> object_position(message.num_objects);
  for (int k = 0; k < layer->knots; ++k) {
    const std::string knot = root + "/knot_" + std::to_string(k);
    for (int i = 0; i < layer->objects; ++i) {
      const std::string object = knot + "/object_" + std::to_string(i);
      if (k >= knots || i >= message.num_objects ||
          i >= static_cast<int>(object_shapes_.size())) {
        if (created_.count(object)) Hide(object);
        continue;
      }
      const int start = message.object_pose_start[i];
      Eigen::Quaterniond q(data->x[k][start], data->x[k][start + 1],
                           data->x[k][start + 2], data->x[k][start + 3]);
      const Vector3d p(data->x[k][start + 4], data->x[k][start + 5],
                       data->x[k][start + 6]);
      if (!(q.norm() > 1e-8) || !p.allFinite()) {
        Hide(object);
        continue;
      }
      Show(object, RigidTransformd(q.normalized(), p).GetAsMatrix4());
      object_position[i].push_back(p);
    }
    for (int a = 0; a < layer->actor_points; ++a) {
      const std::string path = knot + "/actor/" + std::to_string(a);
      if (k < knots && a < static_cast<int>(actor[k].size()) &&
          actor[k][a].allFinite()) {
        Matrix4d X = Matrix4d::Identity();
        X.topRightCorner<3, 1>() = actor[k][a];
        Show(path, X);
      } else {
        Hide(path);
      }
    }
    for (int s = 0; s < layer->segments; ++s) {
      const std::string path = knot + "/actor/link_" + std::to_string(s);
      const auto [i, j] = config_.actor_segments[s];
      if (k < knots && i < static_cast<int>(actor[k].size()) &&
          j < static_cast<int>(actor[k].size()))
        SetSegment(path, actor[k][i], actor[k][j], config_.line_radius);
      else
        Hide(path);
    }
  }
  for (int k = 0; k + 1 < layer->knots; ++k) {
    if (!config_.actor_points)
      for (int a = 0; a < layer->actor_points; ++a) {
        const std::string path = root + "/paths/actor_" + std::to_string(a) +
                                 "/" + std::to_string(k);
        if (k + 1 < knots && a < static_cast<int>(actor[k].size()))
          SetSegment(path, actor[k][a], actor[k + 1][a], config_.line_radius);
        else
          Hide(path);
      }
    for (int i = 0; i < layer->objects; ++i) {
      const std::string path = root + "/paths/object_" + std::to_string(i) +
                               "/" + std::to_string(k);
      if (i < message.num_objects &&
          k + 1 < static_cast<int>(object_position[i].size()))
        SetSegment(path, object_position[i][k], object_position[i][k + 1],
                   config_.line_radius);
      else if (created_.count(path))
        Hide(path);
    }
    for (int contact = 0; contact < layer->contacts; ++contact) {
      const std::string arrow = root + "/forces/knot_" + std::to_string(k) +
                                "/contact_" + std::to_string(contact);
      if (k < steps && contact < contacts) {
        const auto& point = data->contact_point[k][contact];
        const auto& force = data->contact_force[k][contact];
        SetArrow(arrow, Vector3d(point[0], point[1], point[2]),
                 Vector3d(force[0], force[1], force[2]));
      } else {
        Hide(arrow + "/shaft");
        Hide(arrow + "/head");
      }
    }
  }
}

C3InspectorSystem::C3InspectorSystem(std::shared_ptr<C3Inspector> inspector,
                                     double period)
    : inspector_(std::move(inspector)) {
  DeclarePeriodicPublishEvent(period, 0, &C3InspectorSystem::Poll);
}

drake::systems::EventStatus C3InspectorSystem::Poll(
    const drake::systems::Context<double>&) const {
  inspector_->Poll();
  return drake::systems::EventStatus::Succeeded();
}

std::shared_ptr<C3Inspector> MakeC3InspectorFromFlags(
    std::shared_ptr<drake::geometry::Meshcat> meshcat,
    C3Inspector::Config config) {
  if (FLAGS_c3_inspection_channel.empty()) return nullptr;
  config.channel = FLAGS_c3_inspection_channel;
  config.freeze_programs = SplitCommas(FLAGS_c3_inspection_freeze);
  if (FLAGS_c3_inspection_force_scale > 0)
    config.force_scale = FLAGS_c3_inspection_force_scale;
  return std::make_shared<C3Inspector>(std::move(meshcat), std::move(config));
}

}  // namespace dairlib::systems
