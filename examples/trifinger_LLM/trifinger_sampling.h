#pragma once

#include <condition_variable>
#include <deque>
#include <memory>
#include <mutex>
#include <optional>
#include <random>
#include <thread>
#include <vector>

#include <Eigen/Dense>

#include "examples/trifinger_LLM/trifinger_utils.h"

namespace dairlib::trifinger_llm {

/// The jack's surface for sampling: its capsule collision geometry (in the
/// jack's base-body frame, read from the reduced model) and a dense triangle
/// mesh of the capsules' union, so samples can be drawn with sampling_c3's
/// mesh-normal strategy (area-weighted face, uniform barycentric point,
/// projected along the face normal). Faces inside another capsule (where the
/// capsules cross) are dropped.
class JackSurface {
 public:
  struct Capsule {
    Eigen::Vector3d center, axis;  // base-body frame; axis is unit
    double half_length, radius;    // half_length of the cylinder part
  };
  struct Face {
    Eigen::Vector3d v0, v1, v2, normal;  // outward unit normal
    double area;
  };

  explicit JackSurface(const ReducedModel& model, int around = 32,
                       int along = 12, int cap_rings = 8);
  /// Signed distance from a base-frame point to the jack's surface (union of
  /// capsules; negative inside).
  double SignedDistance(const Eigen::Vector3d& p) const;
  /// An area-weighted random surface point and its outward normal.
  std::pair<Eigen::Vector3d, Eigen::Vector3d> RandomPoint(std::mt19937&) const;
  const std::vector<Face>& faces() const { return faces_; }
  const std::vector<Capsule>& capsules() const { return capsules_; }

 private:
  std::vector<Capsule> capsules_;
  std::vector<Face> faces_;
  std::vector<double> cumulative_area_;
};

/// sampling_c3 (the sampling-based C3 controller) for the trifinger jack, as a
/// replacement for the LLM: it chooses the 9D fingertip samples (one XYZ per
/// fingertip) and a naive lookahead subgoal and steers TrifingerLlmController,
/// which repositions to the sample and runs C3 as in the LLM pipeline.
///
/// The evaluation runs on a background thread (as the LLM runs asynchronously),
/// so the control loop keeps its rate: Step hands the worker the latest state
/// and applies the worker's latest decision if it was computed for the same
/// mode and target. Each evaluation covers the current fingertip locations, the current
/// repositioning target (while repositioning), and new samples by solving C3
/// from each (in parallel, on separate LLMC3Controller instances configured
/// like the planner's), with the cost type, travel cost and hysteresis of
/// progress_params, as sampling_c3 does:
///  - in C3 mode, it requests repositioning to the best new sample when that
///    sample beats the current location's cost by hyst_c3_to_repos(_frac);
///    the planner also leaves C3 on its own when C3 makes too little progress;
///  - while repositioning, it switches to a new sample only when it beats the
///    current target by hyst_repos_to_repos(_frac). C3 starts when the
///    fingertips settle on the sample (the planner's rule).
/// New samples: for each fingertip, a mesh-normal point projected
/// to a distance of the fingertip radius plus kSurfaceGap from the jack.
/// Points outside the finger's workspace or within kTipSeparation of an earlier
/// fingertip's sample are rejected. Articulated IK and stalk clearance are checked along
/// the three reposition legs. If no point passes within max_attempts, the
/// finger keeps its current location if its reposition path is clear.
/// Candidate sets are checked for stalk collisions between fingers in the
/// staggered schedule used by the planner.
class TrifingerSamplingC3 {
 public:
  static constexpr double kSurfaceGap = 0.005;    // m, beyond the tip radius
  static constexpr double kTipSeparation = 0.02;  // m, between tip centers

  explicit TrifingerSamplingC3(const Settings& settings,
                               unsigned seed = std::random_device{}());
  ~TrifingerSamplingC3();
  /// Sets the lookahead subgoal, applies the worker's latest decision (sample
  /// or switch request) to the planner, and hands the worker this state; call
  /// before planner.Update with the same measured state.
  void Step(TrifingerLlmController& planner, const Eigen::VectorXd& x,
            const Eigen::VectorXd& joint_positions, double time);
  /// The sample being repositioned to (all zeros in C3 mode or before one is
  /// chosen), for logging and visualization.
  Eigen::VectorXd chosen_sample() const;
  /// The latest evaluation, for visualization: the candidate fingertip sets
  /// (current fingertips first, then the reposition target while
  /// repositioning, then the new samples) with their C3 costs, and a display
  /// buffer of the most recent N_sample_buffer new samples with their costs
  /// when evaluated. The buffer does not affect the sampler's decisions.
  struct Evaluation {
    int count{0};  // increments with each evaluation
    std::vector<Eigen::VectorXd> candidates;
    std::vector<double> costs;
    std::deque<std::pair<Eigen::VectorXd, double>> buffer;  // newest first
  };
  Evaluation evaluation() const;
  const Eigen::VectorXd& subgoal() const { return subgoal_; }

 private:
  class Evaluator;
  class RepositionCheck;
  // What the worker evaluates, and what it decides.
  struct Snapshot {
    Eigen::VectorXd x, joint_positions, subgoal, target;
    double time;
    bool active, keep_target;
  };
  struct Decision {
    bool active, keep_target;
    Eigen::VectorXd compared_target;  // target_ when keep_target
    std::optional<Eigen::VectorXd> target;
    bool request_reposition{false};
  };
  Decision Decide(const Snapshot&);
  void Work();
  Eigen::VectorXd Lookahead(const Eigen::VectorXd& x);
  std::vector<Eigen::VectorXd> NewSamples(const Snapshot&, int count);
  std::vector<double> Costs(const std::vector<Eigen::VectorXd>& states,
                            const Eigen::VectorXd& x,
                            const Eigen::VectorXd& subgoal, double time);

  Settings settings_;
  std::unique_ptr<ReducedModel> geometry_model_;
  std::unique_ptr<JackSurface> surface_;
  double tip_radius_;
  // Separate mutable Drake contexts for the worker and the control loop.
  std::unique_ptr<RepositionCheck> worker_check_, live_check_;
  std::vector<std::unique_ptr<Evaluator>> evaluators_;
  std::mt19937 rng_;
  Eigen::VectorXd subgoal_, target_;
  bool have_target_{false}, was_active_{false}, target_needs_check_{false};
  Eigen::Vector3d last_rotation_axis_{Eigen::Vector3d::Zero()};
  std::mutex mutex_;
  std::condition_variable wake_;
  std::optional<Snapshot> pending_;
  std::optional<Decision> decision_;
  bool stop_{false};
  mutable std::mutex evaluation_mutex_;
  Evaluation evaluation_;
  std::thread worker_;
};

}  // namespace dairlib::trifinger_llm
