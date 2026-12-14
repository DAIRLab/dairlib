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
#include "drake/lcm/drake_lcm.h"
#include "drake/lcm/lcm_messages.h"
#include "drake/systems/framework/leaf_system.h"

namespace dairlib::systems {

/// Draws what one C3 solve computed (lcmt_c3_inspection, published by
/// controllers built on LLMC3Controller with --c3_inspection_channel): the
/// state plan of each solution (object poses and actor at every knot) and its
/// contact forces as arrows from the contact points.
///
/// Meshcat Scene tree, under `path` (default /c3_inspector):
///   C3 solution    the C3 solution before the final rollout   (blue)
///   LCS rollout    C3's inputs rolled out through the LCS     (orange)
///   mode-fixed QP  the QP with the rollout's contact mode     (green)
///   selected step  the solution the "C3 inspector step" slider selects:
///                  each ADMM QP in turn, the final QP, then the three above
///                  (magenta)
/// each with knot_<k>/{object_<i>, actor}, paths (the actor's and objects'
/// trajectories through the knots) and forces/knot_<k>/contact_<c>. Without
/// do_final_rollout, LCS rollout and mode-fixed QP draw nothing (and the
/// slider has no steps for them).
///
/// Every Scene checkbox belongs to the user: each node is created once, the
/// four layers' "visible" is set once at creation (selected step starts
/// unchecked), and redraws only move or scale nodes (HideByScale for missing
/// data), so nothing ever turns a box back on or off.
///
/// Controls (Meshcat panel): "C3 inspector step" slider and previous/next
/// buttons (keys J/K), "C3 force scale (m/N)", and, with freeze_programs, a
/// "freeze / resume (C3 inspector)" button (key P) that runs
/// systems/visualization/freeze_experiment.py toggle on them, so the last
/// solve can be inspected step by step with the experiment stopped.
class C3Inspector {
 public:
  struct Config {
    std::string lcm_url = "udpm://239.255.76.67:7667?ttl=0";
    std::string channel = "C3_INSPECTION";
    std::string path = "c3_inspector";
    // Visual models (resolved paths) of the objects, in state order.
    std::vector<std::string> object_model_files;
    double object_alpha = 0.3;
    // Joint-space actors: world points of the actor at its coordinates (the
    // first n_actor entries of x), e.g. fingertips and finger joints, and
    // segments between them. Cartesian actors (empty actor_points): one
    // point per XYZ block.
    std::function<std::vector<Eigen::Vector3d>(const Eigen::VectorXd&)>
        actor_points;
    std::vector<std::pair<int, int>> actor_segments;
    double actor_radius = 0.005;
    double line_radius = 0.0012;
    double force_scale = 0.02;  // arrow length per newton (m/N)
    double force_radius = 0.0015;
    // freeze_experiment.py PROGRAMs (empty: no freeze button).
    std::vector<std::string> freeze_programs;
    // Redraws at most this often (s).
    double min_redraw_period = 0.05;
  };

  C3Inspector(std::shared_ptr<drake::geometry::Meshcat> meshcat,
              Config config);

  /// Handles new messages and the controls, and redraws. Call from the
  /// thread that created the Meshcat (the visualizer's main loop).
  void Poll();

  /// Draws a message directly (tests; Poll draws the received ones).
  void Draw(const lcmt_c3_inspection& message);

  /// The layer index the slider selects in the last message (tests).
  int selected_step() const { return selected_; }
  int num_steps() const { return num_steps_; }

 private:
  struct Layer;
  void Build(const lcmt_c3_inspection& message);
  void EnsureNodes(Layer* layer, int knots, int contacts, int actor_points,
                   int num_objects);
  void DrawLayer(Layer* layer, const lcmt_c3_inspection_layer* data,
                 const lcmt_c3_inspection& message);
  void HideLayer(Layer* layer);
  void UpdateSlider(int num_steps);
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
  };
  std::vector<std::vector<ObjectShape>> object_shapes_;

  struct Layer {
    std::string name;
    std::string path;
    drake::geometry::Rgba color;
    int knots = 0, contacts = 0, actor_points = 0, objects = 0;
    int segments = 0;
  };
  std::vector<Layer> layers_;  // C3 solution, LCS rollout, mode-fixed QP, selected step

  std::optional<lcmt_c3_inspection> last_;
  bool dirty_ = false;
  double last_redraw_ = -1;
  int num_steps_ = 0;
  int selected_ = 0;
  double slider_value_ = 1;
  int prev_clicks_ = 0, next_clicks_ = 0, freeze_clicks_ = 0;
  double force_scale_;
  // Last transform sent per path (skip unchanged ones).
  std::map<std::string, Eigen::Matrix4d> sent_;
  std::set<std::string> created_;
  bool built_ = false;
  int printed_solve_ = -1;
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
