#include "systems/visualization/c3_inspector.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <iomanip>
#include <iostream>
#include <sstream>

#include <gflags/gflags.h>

#include "drake/geometry/proximity/obj_to_surface_mesh.h"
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
constexpr char kKnotSlider[] = "C3 plan knot (-1: all)";
constexpr char kKnotPrevButton[] = "previous C3 knot (N)";
constexpr char kKnotNextButton[] = "next C3 knot (M)";
constexpr char kForceSlider[] = "C3 force scale (m/N)";
constexpr char kFreezeButton[] = "freeze / resume (C3 inspector)";
constexpr char kRecordButton[] = "start / stop recording (R)";
constexpr char kPlayButton[] = "play / pause recording (Space)";
constexpr char kLiveButton[] = "back to live (L)";
constexpr char kRecordedSlider[] = "C3 recorded solve";
constexpr char kSpeedSlider[] = "C3 playback speed";
constexpr char kFreezeScript[] = "systems/visualization/freeze_experiment.py";
// Overlay layers, by lcmt_c3_inspection_layer kind, then the selected step
// and the recorded state.
constexpr int kNumOverlays = 3;
constexpr int kSelected = 3;
constexpr int kRecorded = 4;
const char* const kLayerNames[] = {"C3 solution", "LCS rollout",
                                   "mode-fixed QP", "selected step",
                                   "recorded state"};
const int kLayerKinds[] = {1, 2, 3};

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

Matrix4d At(const Vector3d& p) {
  Matrix4d X = Matrix4d::Identity();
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

const lcmt_c3_inspection_layer* LayerOfKind(const lcmt_c3_inspection& m,
                                            int kind) {
  for (const auto& layer : m.layers)
    if (layer.kind == kind) return &layer;
  return nullptr;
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
        // Its bounding box in the geometry frame, for the outline.
        std::optional<std::pair<Vector3d, Vector3d>> bounds;
        const auto& g = inspector.GetShape(id);
        if (const auto* box = dynamic_cast<const drake::geometry::Box*>(&g)) {
          bounds = std::pair(-box->size() / 2, box->size() / 2);
        } else {
          const drake::geometry::MeshSource* source = nullptr;
          Vector3d scale = Vector3d::Ones();
          if (const auto* mesh = dynamic_cast<const drake::geometry::Mesh*>(&g)) {
            source = &mesh->source();
            scale = mesh->scale3();
          } else if (const auto* convex = dynamic_cast<const drake::geometry::Convex*>(&g)) {
            source = &convex->source();
            scale = convex->scale3();
          }
          if (source && source->is_path() && source->extension() == ".obj") {
            const auto surface =
                drake::geometry::ReadObjToTriangleSurfaceMesh(source->path().string());
            Vector3d lo = Vector3d::Constant(1e9), hi = -lo;
            for (int v = 0; v < surface.num_vertices(); ++v) {
              lo = lo.cwiseMin(surface.vertex(v));
              hi = hi.cwiseMax(surface.vertex(v));
            }
            if (surface.num_vertices() > 0)
              bounds = std::pair(Vector3d(lo.cwiseProduct(scale)),
                                 Vector3d(hi.cwiseProduct(scale)));
          }
        }
        if (bounds) {
          const auto& [lo, hi] = *bounds;
          const auto corner = [&](int c) {
            return Vector3d(c & 1 ? hi.x() : lo.x(), c & 2 ? hi.y() : lo.y(),
                            c & 4 ? hi.z() : lo.z());
          };
          shape.outline_start.resize(3, 12);
          shape.outline_end.resize(3, 12);
          int e = 0;
          for (int c = 0; c < 8; ++c)
            for (int bit : {1, 2, 4})
              if (!(c & bit)) {
                shape.outline_start.col(e) = corner(c);
                shape.outline_end.col(e) = corner(c | bit);
                ++e;
              }
        }
        shapes.push_back(std::move(shape));
      }
    }
    object_shapes_.push_back(std::move(shapes));
  }
  const Rgba colors[] = {Rgba(0.15, 0.45, 1.0), Rgba(1.0, 0.55, 0.0),
                         Rgba(0.1, 0.75, 0.25), Rgba(0.85, 0.15, 0.85),
                         Rgba(0.35, 0.35, 0.35)};
  for (int i = 0; i <= kRecorded; ++i) {
    Layer layer;
    layer.name = kLayerNames[i];
    layer.path = "/" + config_.path + "/" + layer.name;
    layer.color = colors[i];
    layer.forces = i < kNumOverlays;
    layers_.push_back(layer);
  }
  meshcat_->AddButton(kPrevButton, "KeyJ");
  meshcat_->AddButton(kNextButton, "KeyK");
  meshcat_->AddButton(kKnotPrevButton, "KeyN");
  meshcat_->AddButton(kKnotNextButton, "KeyM");
  meshcat_->AddSlider(kForceSlider, 0, 20 * config_.force_scale,
                      config_.force_scale / 100, config_.force_scale);
  if (!config_.freeze_programs.empty())
    meshcat_->AddButton(kFreezeButton, "KeyP");
  meshcat_->AddButton(kRecordButton, "KeyR");
  meshcat_->AddButton(kPlayButton, "Space");
  meshcat_->AddButton(kLiveButton, "KeyL");
  meshcat_->AddSlider(kSpeedSlider, 0.02, 2, 0.01, 0.25);
  std::cout << "[C3 inspector] listening on " << config_.channel << std::endl;
}

const lcmt_c3_inspection* C3Inspector::Shown() const {
  if (playback_ && !recording_.empty()) return &recording_[recorded_index_];
  return live_ ? &*live_ : nullptr;
}

void C3Inspector::Poll() {
  lcm_.HandleSubscriptions(0);
  if (subscriber_.count() != handled_count_) {
    handled_count_ = subscriber_.count();
    live_ = subscriber_.message();
    if (recording_on_ &&
        static_cast<int>(recording_.size()) < config_.max_recorded_solves)
      recording_.push_back(*live_);
    if (!playback_) dirty_ = true;
  }
  const double now = Now();
  PollControls();
  PollRecording(now);
  const lcmt_c3_inspection* shown = Shown();
  if (dirty_ && shown && now - last_redraw_ >= config_.min_redraw_period) {
    Draw(*shown);
    last_redraw_ = now;
    if (print_pending_) {
      PrintSelection(*shown);
      print_pending_ = false;
    }
  }
}

void C3Inspector::PollControls() {
  // Clicks and slider values the visualizer did not cause itself.
  const auto clicks = [&](const char* name, int* last) {
    const int n = meshcat_->GetButtonClicks(name);
    const int d = n - *last;
    *last = n;
    return d;
  };
  if (num_steps_ > 0) {
    double value = meshcat_->GetSliderValue(kStepSlider);
    const int d = clicks(kNextButton, &next_clicks_) -
                  clicks(kPrevButton, &prev_clicks_);
    if (d != 0) {
      value = std::clamp<double>(value + d, 1, num_steps_);
      meshcat_->SetSliderValue(kStepSlider, value);
    }
    if (value != step_value_) {
      step_value_ = value;
      dirty_ = print_pending_ = true;
    }
  }
  if (knot_max_ >= 0) {
    double value = meshcat_->GetSliderValue(kKnotSlider);
    const int d = clicks(kKnotNextButton, &knot_next_clicks_) -
                  clicks(kKnotPrevButton, &knot_prev_clicks_);
    if (d != 0) {
      value = std::clamp<double>(value + d, -1, knot_max_);
      meshcat_->SetSliderValue(kKnotSlider, value);
    }
    if (value != knot_value_) {
      knot_value_ = value;
      dirty_ = print_pending_ = true;
    }
  }
  const double scale = meshcat_->GetSliderValue(kForceSlider);
  if (scale != force_scale_) {
    force_scale_ = scale;
    dirty_ = true;
  }
  if (!config_.freeze_programs.empty() && clicks(kFreezeButton, &freeze_clicks_)) {
    std::string command = std::string("python3 ") + kFreezeScript + " toggle";
    for (const auto& program : config_.freeze_programs)
      command += " " + Quote(program);
    if (std::system(command.c_str()) != 0)
      std::cerr << "[C3 inspector] freeze_experiment.py failed" << std::endl;
  }
  if (clicks(kRecordButton, &record_clicks_)) {
    if (!recording_on_) {
      recording_.clear();
      recording_on_ = true;
      playback_ = playing_ = false;
      UpdateSlider(kRecordedSlider, &recorded_max_, 0, 1, &recorded_value_);
      std::cout << "[C3 inspector] recording..." << std::endl;
    } else {
      recording_on_ = false;
      const int n = recording_.size();
      std::cout << "[C3 inspector] recorded " << n << " solves";
      if (n > 0) {
        std::cout << " (" << recording_.front().utime * 1e-6 << " to "
                  << recording_.back().utime * 1e-6
                  << " s): playback; 'play / pause recording' plays it, "
                     "'back to live' leaves";
        playback_ = true;
        recorded_index_ = 0;
        recorded_value_ = 1;
        UpdateSlider(kRecordedSlider, &recorded_max_, n, 1, &recorded_value_);
        meshcat_->SetSliderValue(kRecordedSlider, 1);
        print_pending_ = true;
      }
      std::cout << std::endl;
    }
    dirty_ = true;
  }
  if (clicks(kLiveButton, &live_clicks_) && playback_) {
    playback_ = playing_ = false;
    dirty_ = true;
    std::cout << "[C3 inspector] live" << std::endl;
  }
  if (!recording_.empty() && !recording_on_ && recorded_max_ > 0) {
    if (clicks(kPlayButton, &play_clicks_)) {
      playback_ = true;
      playing_ = !playing_;
      if (playing_ && recorded_index_ + 1 >= static_cast<int>(recording_.size()))
        recorded_index_ = 0;  // replay from the start
      std::cout << "[C3 inspector] playback " << (playing_ ? "playing" : "paused")
                << std::endl;
      play_wall_start_ = -1;  // re-anchor in PollRecording
      dirty_ = true;
    }
    const double value = meshcat_->GetSliderValue(kRecordedSlider);
    if (value != recorded_value_) {
      // Moved by the user: show that solve (and keep playing from it).
      recorded_value_ = value;
      recorded_index_ = std::clamp<int>(std::lround(value) - 1, 0,
                                        recording_.size() - 1);
      playback_ = true;
      play_wall_start_ = -1;
      dirty_ = print_pending_ = true;
    }
  } else {
    clicks(kPlayButton, &play_clicks_);
  }
}

void C3Inspector::PollRecording(double now) {
  if (!playback_ || !playing_ || recording_.empty()) return;
  static double speed = 0;
  const double s = meshcat_->GetSliderValue(kSpeedSlider);
  if (play_wall_start_ < 0 || s != speed) {
    speed = s;
    play_wall_start_ = now;
    play_utime_start_ = recording_[recorded_index_].utime;
  }
  const double target =
      play_utime_start_ + (now - play_wall_start_) * std::max(speed, 1e-3) * 1e6;
  int index = recorded_index_;
  while (index + 1 < static_cast<int>(recording_.size()) &&
         recording_[index + 1].utime <= target)
    ++index;
  if (index + 1 >= static_cast<int>(recording_.size())) {
    playing_ = false;
    std::cout << "[C3 inspector] playback reached the end" << std::endl;
  }
  if (index != recorded_index_) {
    recorded_index_ = index;
    recorded_value_ = index + 1;
    meshcat_->SetSliderValue(kRecordedSlider, recorded_value_);
    dirty_ = true;
  }
}

void C3Inspector::UpdateSlider(const char* name, int* current_max, int new_max,
                               int min, double* value) {
  if (new_max == *current_max) return;
  // A slider's range is fixed when it is added: re-add it, keeping the value.
  if (*current_max >= min) meshcat_->DeleteSlider(name);
  *current_max = new_max;
  if (new_max < min) return;
  *value = std::clamp<double>(*value, min, new_max);
  meshcat_->AddSlider(name, min, std::max(new_max, min + 1), 1, *value);
}

std::string C3Inspector::FormatContacts(const lcmt_c3_inspection& message,
                                        const lcmt_c3_inspection_layer& layer,
                                        int knot) {
  std::ostringstream os;
  os << std::setprecision(3);
  const int steps = layer.num_steps;
  std::vector<int> knots;
  if (knot < 0)
    for (int k = 0; k < steps; ++k) knots.push_back(k);
  else if (knot < steps)
    knots.push_back(knot);
  else
    os << "  knot " << knot << ": the terminal state (no contact forces)\n";
  const bool typed = message.num_contacts == layer.num_contacts &&
                     static_cast<int>(message.lambda_contact.size()) ==
                         layer.n_lambda;
  for (int k : knots) {
    os << "  knot " << k << ":\n";
    if (!typed) {  // no contact information: the raw vector
      os << "    lambda [";
      for (int j = 0; j < layer.n_lambda; ++j)
        os << (j ? " " : "") << layer.lambda_sol[k][j];
      os << "]\n";
      continue;
    }
    std::vector<float> slack;
    for (int j = 0; j < layer.n_lambda; ++j)
      if (message.lambda_contact[j] < 0) slack.push_back(layer.lambda_sol[k][j]);
    for (int t = 0; t < message.num_contact_types; ++t) {
      os << "    " << message.contact_type_names[t] << ":\n";
      for (int c = 0; c < message.num_contacts; ++c) {
        if (message.contact_type[c] != t) continue;
        const auto& f = layer.contact_force[k][c];
        os << "      c" << c << " " << message.contact_names[c] << "  lambda [";
        bool first = true;
        for (int j = 0; j < layer.n_lambda; ++j) {
          if (message.lambda_contact[j] != c) continue;
          os << (first ? "" : " ") << layer.lambda_sol[k][j];
          first = false;
        }
        os << "]  f [" << f[0] << " " << f[1] << " " << f[2] << "] |f| "
           << std::sqrt(f[0] * f[0] + f[1] * f[1] + f[2] * f[2]) << " N\n";
      }
    }
    if (!slack.empty()) {
      os << "    slack [";
      for (size_t i = 0; i < slack.size(); ++i) os << (i ? " " : "") << slack[i];
      os << "]\n";
    }
  }
  return os.str();
}

void C3Inspector::PrintSelection(const lcmt_c3_inspection& message) {
  if (message.num_layers == 0) return;
  const auto& data = message.layers[selected_];
  const int knot = std::lround(knot_value_);
  std::cout << "[C3 inspector] step " << selected_ + 1 << "/"
            << message.num_layers << ": " << data.name
            << (data.ok ? "" : " (QP failed)");
  if (data.kind == 3)
    std::cout << ", slack eta " << data.slack_norm << " lambda " << data.lambda_slack_norm;
  std::cout << ", solve " << message.solve_count << " at "
            << message.utime * 1e-6 << " s"
            << (playback_ ? " (recorded)" : "") << ", knot "
            << (knot < 0 ? std::string("all") : std::to_string(knot)) << "\n"
            << FormatContacts(message, data, knot) << std::flush;
}

void C3Inspector::Draw(const lcmt_c3_inspection& message) {
  dirty_ = false;
  if (!built_) Build();
  int steps_max = num_steps_;
  double steps_value = step_value_;
  UpdateSlider(kStepSlider, &steps_max, message.num_layers, 1, &steps_value);
  num_steps_ = steps_max;
  step_value_ = steps_value;
  UpdateSlider(kKnotSlider, &knot_max_, message.N, -1, &knot_value_);
  selected_ = std::clamp<int>(std::lround(step_value_) - 1, 0,
                              std::max(message.num_layers - 1, 0));
  const int only_knot = std::lround(knot_value_);
  for (int i = 0; i < kNumOverlays; ++i)
    DrawLayer(&layers_[i], LayerOfKind(message, kLayerKinds[i]), message,
              only_knot);
  DrawLayer(&layers_[kSelected],
            message.num_layers > 0 ? &message.layers[selected_] : nullptr,
            message, only_knot);
  // Playback: the measured state of the solve (the plans' first knot).
  const lcmt_c3_inspection_layer* c3 = LayerOfKind(message, 1);
  if (playback_ && c3 && c3->num_states > 0) {
    lcmt_c3_inspection_layer state;
    state.n_x = c3->n_x;
    state.n_lambda = c3->n_lambda;
    state.n_u = c3->n_u;
    state.num_states = 1;
    state.num_steps = 0;
    state.num_contacts = 0;
    state.x = {c3->x[0]};
    DrawLayer(&layers_[kRecorded], &state, message, -1);
  } else {
    Hide(layers_[kRecorded].path);
  }
}

void C3Inspector::Build() {
  built_ = true;
  // The layers' "visible" is set once, here; afterwards it is the user's.
  // The C3 solution and the selected step start off.
  for (int i = 0; i <= kRecorded; ++i) {
    meshcat_->SetTransform(layers_[i].path, RigidTransformd());
    meshcat_->SetProperty(layers_[i].path, "visible", i != kSelected && i != 0);
  }
  Hide(layers_[kRecorded].path);
}

void C3Inspector::EnsureNodes(Layer* layer, int knots, int contacts,
                              int actor_points, int num_objects) {
  const auto& c = layer->color;
  const Rgba object_color(c.r(), c.g(), c.b(), config_.object_alpha);
  const Rgba solid(c.r(), c.g(), c.b(), 0.9);
  const Rgba outline_color(c.r(), c.g(), c.b(), config_.outline_alpha);
  const bool outline = config_.object_outline;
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
  for (int k = 0; k < knots; ++k) {
    const std::string knot = root + "/knot_" + std::to_string(k);
    for (int i = 0; i < num_objects && i < static_cast<int>(object_shapes_.size());
         ++i) {
      const std::string object = knot + "/object_" + std::to_string(i);
      make(object, [&] {
        for (size_t j = 0; j < object_shapes_[i].size(); ++j) {
          const std::string fill = object + "/" + std::to_string(j);
          const auto& shape = object_shapes_[i][j];
          if (outline && shape.outline_start.cols() > 0) {
            // Thin cylinders: WebGL draws lines 1 px wide whatever their width.
            for (int e = 0; e < shape.outline_start.cols(); ++e) {
              const Vector3d a = shape.outline_start.col(e), b = shape.outline_end.col(e);
              const std::string edge = fill + "/edge_" + std::to_string(e);
              meshcat_->SetObject(edge, Cylinder(1, 1), outline_color);
              meshcat_->SetTransform(edge, Scaled((a + b) / 2, (b - a).normalized(),
                                                  config_.outline_radius,
                                                  config_.outline_radius, (b - a).norm()));
            }
          } else
            meshcat_->SetObject(fill, *shape.shape, object_color);
          meshcat_->SetTransform(fill, object_shapes_[i][j].X_OG);
        }
      });
    }
    for (size_t m = 0; m < config_.actor_meshes.size(); ++m) {
      const std::string path = knot + "/actor_mesh/" + std::to_string(m);
      make(path, [&] {
        meshcat_->SetObject(path, *config_.actor_meshes[m].mesh,
                            Rgba(c.r(), c.g(), c.b(), config_.actor_mesh_alpha));
      });
    }
    for (int p = 0; p < actor_points; ++p) {
      const std::string path = knot + "/actor/" + std::to_string(p);
      make(path, [&] {
        meshcat_->SetObject(path, Sphere(config_.actor_radius), solid);
      });
    }
    for (int s = 0; s < segments; ++s) {
      const std::string path = knot + "/actor/link_" + std::to_string(s);
      make(path, [&] { meshcat_->SetObject(path, Cylinder(1, 1), solid); });
    }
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
  // Every contact point at every step: a marker and the force arrow.
  for (int k = 0; k + 1 < knots; ++k)
    for (int contact = 0; contact < contacts; ++contact) {
      const std::string arrow = root + "/forces/knot_" + std::to_string(k) +
                                "/contact_" + std::to_string(contact);
      make(arrow + "/point", [&] {
        meshcat_->SetObject(arrow + "/point",
                            Sphere(1.8 * config_.force_radius), solid);
      });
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
  if (!config_.actor_meshes.empty()) return points;  // Drawn as meshes.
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
  // The contact point is always marked; the arrow only for a nonzero force.
  // The force acts on the object at p, so it points into the object: the
  // arrow ends at p (its tail outside, where it can be seen).
  if (p.allFinite())
    Show(path + "/point", At(p));
  else
    Hide(path + "/point");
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
  const Vector3d tail = p - v;
  if (shaft > 1e-6)
    Show(path + "/shaft", Scaled(tail + dir * shaft / 2, dir, r, r, shaft));
  else
    Hide(path + "/shaft");
  Show(path + "/head", Scaled(tail + dir * shaft, dir, 2.5 * r, 2.5 * r, head));
}

void C3Inspector::DrawLayer(Layer* layer, const lcmt_c3_inspection_layer* data,
                            const lcmt_c3_inspection& message, int only_knot) {
  if (data == nullptr || data->num_states < 1) {
    Hide(layer->path);
    return;
  }
  Show(layer->path, Matrix4d::Identity());
  const int knots = data->num_states;
  const int steps = data->num_steps;
  // Contact markers and force arrows: the overlays' lambda (layer->forces).
  const int contacts = layer->forces ? data->num_contacts : 0;
  const auto on = [&](int k) { return only_knot < 0 || k == only_knot; };
  const auto state = [&](int k) {
    VectorXd x(data->n_x);
    for (int j = 0; j < data->n_x; ++j) x[j] = data->x[k][j];
    return x;
  };
  std::vector<std::vector<Vector3d>> actor(knots);
  for (int k = 0; k < knots; ++k) actor[k] = ActorPoints(message, state(k));
  EnsureNodes(layer, knots, contacts, actor[0].size(), message.num_objects);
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
      object_position[i].push_back(p);
      if (on(k))
        Show(object, RigidTransformd(q.normalized(), p).GetAsMatrix4());
      else
        Hide(object);
    }
    if (!config_.actor_meshes.empty()) {
      std::vector<Matrix4d> bodies;
      if (k < knots && on(k) && config_.actor_body_poses)
        bodies = config_.actor_body_poses(state(k).head(message.n_actor));
      for (size_t m = 0; m < config_.actor_meshes.size(); ++m) {
        const auto& mesh = config_.actor_meshes[m];
        const std::string path = knot + "/actor_mesh/" + std::to_string(m);
        if (mesh.body < static_cast<int>(bodies.size()) && bodies[mesh.body].allFinite())
          Show(path, bodies[mesh.body] * mesh.X_BG);
        else if (created_.count(path))
          Hide(path);
      }
    }
    for (int a = 0; a < layer->actor_points; ++a) {
      const std::string path = knot + "/actor/" + std::to_string(a);
      if (k < knots && on(k) && a < static_cast<int>(actor[k].size()) &&
          actor[k][a].allFinite())
        Show(path, At(actor[k][a]));
      else
        Hide(path);
    }
    for (int s = 0; s < layer->segments; ++s) {
      const std::string path = knot + "/actor/link_" + std::to_string(s);
      const auto [i, j] = config_.actor_segments[s];
      if (k < knots && on(k) && i < static_cast<int>(actor[k].size()) &&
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
      if (k < steps && on(k) && contact < contacts) {
        const auto& point = data->contact_point[k][contact];
        const auto& force = data->contact_force[k][contact];
        SetArrow(arrow, Vector3d(point[0], point[1], point[2]),
                 Vector3d(force[0], force[1], force[2]));
      } else {
        Hide(arrow + "/point");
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
