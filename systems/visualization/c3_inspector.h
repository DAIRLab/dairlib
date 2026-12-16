#pragma once

#include <functional>
#include <map>
#include <memory>
#include <optional>
#include <set>
#include <string>
#include <utility>
#include <vector>

#include <Eigen/Core>

#include "dairlib/lcmt_c3_inspection.hpp"

#include "drake/geometry/meshcat.h"
#include "drake/geometry/proximity/triangle_surface_mesh.h"
#include "drake/lcm/drake_lcm.h"
#include "drake/lcm/lcm_messages.h"
#include "drake/systems/framework/leaf_system.h"

namespace dairlib::systems {

/// Draws what one C3 solve computed (lcmt_c3_inspection, published by
/// controllers built on LLMC3Controller with --c3_inspection_channel): the
/// state plan of each solution (object poses and actor at every knot) and,
/// at every resolved contact point, a marker and its contact force as an
/// arrow from the point.
///
/// Meshcat Scene tree, under `path` (default /c3_inspector):
///   C3 solution     the C3 solution before the final rollout   (blue)
///   LCS rollout     C3's inputs rolled out through the LCS     (orange)
///   mode-fixed QP   the QP with the rollout's contact mode     (green)
///   selected step   the solution the "C3 inspector step" slider selects:
///                   each ADMM QP in turn, the final QP, then the three
///                   above (magenta)
///   recorded state  playback only: the measured state of the played-back
///                   solve (gray)
/// each with knot_<k>/{object_<i>, actor}, paths (the actor's and objects'
/// trajectories through the knots) and forces/knot_<k>/contact_<c>/{point,
/// shaft, head}. Without do_final_rollout, LCS rollout and mode-fixed QP draw
/// nothing (and the slider has no steps for them).
///
/// Every Scene checkbox belongs to the user: each node is created once, the
/// layers' "visible" is set once at creation (selected step starts
/// unchecked), and redraws only move or scale nodes (HideByScale for missing
/// data), so nothing ever turns a box back on or off.
///
/// Controls (Meshcat panel):
///  - "C3 inspector step" slider, previous/next buttons (keys J/K). Each
///    change prints the step's contact variables (λ) and net forces, grouped
///    by contact pair type, at the selected knot.
///  - "C3 plan knot (-1: all)" slider, previous/next buttons (keys N/M): draw
///    one knot of the plans (or all).
///  - "C3 force scale (m/N)".
///  - "freeze / resume (C3 inspector)" (key P), with freeze_programs: runs
///    systems/visualization/freeze_experiment.py toggle on them.
///  - "start / stop recording (R)": records every solve received; stopping
///    switches to playback of the recording: "C3 recorded solve" slider,
///    "play / pause recording (Space)", "C3 playback speed" (fraction of the
///    recorded time), "back to live (L)".
class C3Inspector {
 public:
  struct Config {
    std::string lcm_url = "udpm://239.255.76.67:7667?ttl=0";
    std::string channel = "C3_INSPECTION";
    std::string path = "c3_inspector";
    // Visual models (resolved paths) of the objects, in state order.
    std::vector<std::string> object_model_files;
    double object_alpha = 0.3;
    // Every layer draws each object as the translucent edges of its shape's
    // bounding box (a box's outline; mesh models with their own material
    // ignore object_alpha and draw opaque) instead of a fill.
    bool object_outline = true;
    double outline_alpha = 0.8;
    double outline_radius = 0.0006;  // m: the edges are thin cylinders
    // Joint-space actors: world points of the actor at its coordinates (the
    // first n_actor entries of x), e.g. finger links, and segments between
    // them. Cartesian actors (empty actor_points): one point per XYZ block.
    std::function<std::vector<Eigen::Vector3d>(const Eigen::VectorXd&)>
        actor_points;
    std::vector<std::pair<int, int>> actor_segments;
    // Optional: the actor drawn as translucent meshes in the layer's color
    // (e.g. a hand's links) instead of points and segments. Each mesh is in
    // its body's frame (X_BG: the geometry in the body); actor_body_poses
    // gives every body's world pose (4x4) at the actor's coordinates.
    struct ActorMesh {
      std::shared_ptr<const drake::geometry::TriangleSurfaceMesh<double>> mesh;
      int body = 0;
      Eigen::Matrix4d X_BG = Eigen::Matrix4d::Identity();
    };
    std::vector<ActorMesh> actor_meshes;
    std::function<std::vector<Eigen::Matrix4d>(const Eigen::VectorXd&)>
        actor_body_poses;
    double actor_mesh_alpha = 0.25;
    double actor_radius = 0.005;
    double line_radius = 0.0012;
    double force_scale = 0.02;  // arrow length per newton (m/N)
    double force_radius = 0.0015;
    // freeze_experiment.py PROGRAMs (empty: no freeze button).
    std::vector<std::string> freeze_programs;
    // Redraws at most this often (s).
    double min_redraw_period = 0.05;
    // Most solves kept by a recording.
    int max_recorded_solves = 20000;
  };

  C3Inspector(std::shared_ptr<drake::geometry::Meshcat> meshcat,
              Config config);

  /// Handles new messages and the controls, and redraws. Call from the
  /// thread that created the Meshcat (the visualizer's main loop).
  void Poll();

  /// Draws a message directly (tests; Poll draws the received ones).
  void Draw(const lcmt_c3_inspection& message);

  /// The λ and net force of each contact of a layer at a knot (-1: every
  /// knot), grouped by contact pair type, as printed on step changes.
  static std::string FormatContacts(const lcmt_c3_inspection& message,
                                    const lcmt_c3_inspection_layer& layer,
                                    int knot);

  int selected_step() const { return selected_; }
  int num_steps() const { return num_steps_; }
  bool playback() const { return playback_; }
  int num_recorded() const { return recording_.size(); }

 private:
  struct Layer {
    std::string name;
    std::string path;
    drake::geometry::Rgba color;
    int knots = 0, contacts = 0, actor_points = 0, objects = 0;
    int segments = 0;
    // The overlays (C3 solution, LCS rollout, mode-fixed QP) draw their
    // contact forces; the selected step and the recorded state do not.
    bool forces = false;
  };
  void Build();
  void EnsureNodes(Layer* layer, int knots, int contacts, int actor_points,
                   int num_objects);
  void DrawLayer(Layer* layer, const lcmt_c3_inspection_layer* data,
                 const lcmt_c3_inspection& message, int only_knot);
  void UpdateSlider(const char* name, int* current_max, int new_max,
                    int min, double* value);
  void PollControls();
  void PollRecording(double now);
  void PrintSelection(const lcmt_c3_inspection& message);
  const lcmt_c3_inspection* Shown() const;
  std::vector<Eigen::Vector3d> ActorPoints(const lcmt_c3_inspection& message,
                                           const Eigen::VectorXd& x) const;
  void SetSegment(const std::string& path, const Eigen::Vector3d& a,
                  const Eigen::Vector3d& b, double radius);
  void SetArrow(const std::string& path, const Eigen::Vector3d& p,
                const Eigen::Vector3d& f);
  void Hide(const std::string& path);
  void Show(const std::string& path, const Eigen::Matrix4d& X);

  std::shared_ptr<drake::geometry::Meshcat> meshcat_;
  Config config_;
  drake::lcm::DrakeLcm lcm_;
  drake::lcm::Subscriber<lcmt_c3_inspection> subscriber_;
  int64_t handled_count_ = 0;

  // Object visual geometry, in the object's frame.
  struct ObjectShape {
    std::unique_ptr<drake::geometry::Shape> shape;
    Eigen::Matrix4d X_OG;
    // The bounding box's 12 edges in the geometry frame (empty: no box
    // outline for this shape, e.g. a sphere; it is filled instead).
    Eigen::Matrix3Xd outline_start, outline_end;
  };
  std::vector<std::vector<ObjectShape>> object_shapes_;

  // C3 solution, LCS rollout, mode-fixed QP, selected step, recorded state.
  std::vector<Layer> layers_;

  std::optional<lcmt_c3_inspection> live_;
  bool dirty_ = false;
  bool print_pending_ = false;
  double last_redraw_ = -1;
  bool built_ = false;

  // Step and knot selection.
  int num_steps_ = 0, selected_ = 0;
  double step_value_ = 1;
  int knot_max_ = -2;
  double knot_value_ = -1;
  int prev_clicks_ = 0, next_clicks_ = 0, knot_prev_clicks_ = 0,
      knot_next_clicks_ = 0, freeze_clicks_ = 0;
  double force_scale_;

  // Recording and playback.
  bool recording_on_ = false, playback_ = false, playing_ = false;
  std::vector<lcmt_c3_inspection> recording_;
  int record_clicks_ = 0, play_clicks_ = 0, live_clicks_ = 0;
  int recorded_max_ = 0;
  double recorded_value_ = 1;
  int recorded_index_ = 0;
  double play_wall_start_ = 0, play_utime_start_ = 0;

  // Last transform sent per path (skip unchanged ones), nodes created.
  std::map<std::string, Eigen::Matrix4d> sent_;
  std::set<std::string> created_;
};

/// Polls a C3Inspector from a visualizer's diagram (visualizers run by a
/// Simulator), on a periodic publish event.
class C3InspectorSystem final : public drake::systems::LeafSystem<double> {
 public:
  C3InspectorSystem(std::shared_ptr<C3Inspector> inspector,
                    double period = 1.0 / 30.0);

 private:
  drake::systems::EventStatus Poll(
      const drake::systems::Context<double>&) const;
  std::shared_ptr<C3Inspector> inspector_;
};

/// The visualizers' shared flags: --c3_inspection_channel (empty: no
/// inspector), --c3_inspection_freeze (comma-separated freeze_experiment.py
/// programs) and --c3_inspection_force_scale (m/N; <= 0 keeps the robot's
/// default). Returns nullptr without a channel.
std::shared_ptr<C3Inspector> MakeC3InspectorFromFlags(
    std::shared_ptr<drake::geometry::Meshcat> meshcat,
    C3Inspector::Config config);

}  // namespace dairlib::systems
