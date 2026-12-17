#pragma once

#include <optional>

#include <array>
#include <functional>
#include <memory>

#include "dairlib/lcmt_osc_output.hpp"
#include "dairlib/lcmt_saved_traj.hpp"
#include "dairlib/lcmt_timestamped_saved_traj.hpp"
#include "examples/sampling_c3/parameter_headers/franka_sim_params.h"
#include "examples/sampling_c3/parameter_headers/lcm_channels.h"
#include "examples/sampling_c3/parameter_headers/osc_params.h"
#include "examples/sampling_c3/parameter_headers/sampling_c3_controller_params.h"
#include "examples/sampling_c3/reposition.h"
#include "examples/sampling_c3/parameter_headers/visualizer_params.h"
#include "systems/controllers/LLM_c3_controller.h"
#include "systems/controllers/LLM_pd_controller.h"
#include "systems/controllers/osc/operational_space_control.h"

#include "c3/systems/lcmt_generators/c3_output_generator.h"
#include "c3/systems/lcmt_generators/contact_force_generator.h"

#include "drake/geometry/scene_graph.h"
#include "drake/lcm/drake_lcm_interface.h"
#include "drake/multibody/plant/multibody_plant.h"
#include "drake/systems/framework/diagram.h"

namespace dairlib::trifinger_llm {
using Eigen::MatrixXd;
using Eigen::Vector3d;
using Eigen::VectorXd;
using Plant = drake::multibody::MultibodyPlant<double>;
using Context = drake::systems::Context<double>;
inline constexpr char kRoot[] = "examples/trifinger_LLM/";
inline const std::array<std::string, 3> kTips{"fingertip_1", "fingertip_2",
                                              "fingertip_3"};
template <typename T>
T Load(const std::string& path) {
  return drake::yaml::LoadYamlFile<T>(path);
}

// Keep the sampling_c3 schemas, including legacy Franka field names. Robot
// joint vectors have nine entries; each Cartesian task uses the shared 3x3
// gains.
using SimParams = FrankaSimParams;
using OscParams = SamplingC3OSCParams;
using VisParams = SamplingC3VisualizerParams;
using Channels = SamplingC3LcmChannels;

// Execution guards are separate from the shared OSC parameter schema.
struct ExecutionParams {
  double max_plan_age, workspace_horizon;
  bool force_tracking;
  // C3 force targets are sent only for fingertips measured within this
  // surface distance of the object (m).
  double force_contact_distance;
  // false: send every fingertip's C3 force regardless of distance. Each
  // fingertip is gated independently. Omitted: true.
  std::optional<bool> force_contact_gating;
  template <class A>
  void Serialize(A* a) {
    a->Visit(DRAKE_NVP(max_plan_age));
    a->Visit(DRAKE_NVP(workspace_horizon));
    a->Visit(DRAKE_NVP(force_tracking));
    a->Visit(DRAKE_NVP(force_contact_distance));
    a->Visit(DRAKE_NVP(force_contact_gating));
  }
};
// outward_distance: XY offset of the translated current-to-sample segment
// (TrifingerLlmController's rectangular reposition path). tolerance and
// settled_velocity: when the fingertips have settled on a knot or the sample.
struct RepositionParams {
  double outward_distance, tolerance, settled_velocity;
  template <class A>
  void Serialize(A* a) {
    a->Visit(DRAKE_NVP(outward_distance));
    a->Visit(DRAKE_NVP(tolerance));
    a->Visit(DRAKE_NVP(settled_velocity));
  }
};
// Task geometry and workspace offsets, shared with the Python query client.
// tip_contacts and ground_contacts are the contacts C3 resolves per fingertip
// group and for the object/ground group. Every OSC reference is clamped to the
// offset workspace; C3's fingertip position constraints are that workspace
// expanded by c3_workspace_expansion (XYZ, m), as in the iC3 trifinger example.
// With c3_position_constraints false, C3's QP has no position constraints at
// all (no per-finger boxes, no global workspace_limits on the fingertips or
// object; LLMC3Controller::set_position_constraints_enabled), as in the iC3
// trifinger controllers; ClampToWorkspace still clamps every executed
// position knot. With c3_velocity_constraints false, C3's QP also has no
// fingertip velocity constraints (ee_velocity_limits).
struct TaskParams {
  VectorXd lower_offsets, upper_offsets, c3_workspace_expansion;
  bool c3_position_constraints, c3_velocity_constraints;
  int tip_contacts, ground_contacts;
  template <class A>
  void Serialize(A* a) {
    a->Visit(DRAKE_NVP(lower_offsets));
    a->Visit(DRAKE_NVP(upper_offsets));
    a->Visit(DRAKE_NVP(c3_workspace_expansion));
    a->Visit(DRAKE_NVP(c3_position_constraints));
    a->Visit(DRAKE_NVP(c3_velocity_constraints));
    a->Visit(DRAKE_NVP(tip_contacts));
    a->Visit(DRAKE_NVP(ground_contacts));
  }
};
std::string TaskRoot(const std::string& task);
struct Settings {
  explicit Settings(const std::string& controller_file = "",
                    const std::string& task = "yaw_180");
  std::string task_name;
  TaskParams task;
  SamplingC3ControllerParams controller;
  SimParams sim;
  OscParams osc;
  ExecutionParams execution;
  RepositionParams reposition;
  Channels channels;
  // lower/upper bound every OSC reference; c3_lower/c3_upper are C3's limits.
  VectorXd initial_tips, lower, upper, c3_lower, c3_upper, final;
  // Nominal orientation index of the final goal, published like sampling_c3's
  // goal generator target info (0 for a fixed goal).
  int final_orientation_index{0};
};
// The anything task's resting poses (parameters/stable_poses.yaml, written by
// anything/object_rewrite.py): stable WXYZ orientations (any world yaw is also
// stable) and the object-origin height when resting in each.
struct StablePoses {
  std::vector<Eigen::Vector4d> orientations;
  std::vector<double> heights, probabilities;
  std::optional<std::vector<int>> goal_pose_indices;
  template <class A>
  void Serialize(A* a) {
    a->Visit(DRAKE_NVP(orientations));
    a->Visit(DRAKE_NVP(heights));
    a->Visit(DRAKE_NVP(probabilities));
    a->Visit(DRAKE_NVP(goal_pose_indices));
  }
};
// In goal_params' kRandom mode, replace the final object pose following
// sampling_c3's jack goal generator: a stable nominal orientation with a
// random world yaw, resting at a random XY. The jack uses goal_generator.h's
// eight orientations; the anything task draws uniformly from its StablePoses.
// Other goal modes are unchanged.
void RandomizeFinalGoal(Settings*, unsigned seed);
// Override only the requested components after the usual seeded goal draw.
// A negative height preserves the original resting height.
void OverrideFinalGoal(Settings*, double height, bool initial_orientation);
// Replace the final goal's world XY with "x,y" (m), keeping its orientation and
// height; an empty string keeps the generated XY.
void OverrideFinalGoalXY(Settings*, const std::string& xy);
// Replace the final object pose with one of the three single topples of the
// jack's initial stance (sim q_init_objects): the jack rolls over the edge
// between two of its three ground-contacting capsule ends onto the opposite end
// of its third arm. The topple is chosen at random by seed; the goal's pose is
// the exact pivot about that edge, so it keeps the start's support height.
// arm >= 0 (0-2) picks the toppling arm instead of the seed.
void ToppleFinalGoal(Settings*, unsigned seed, int arm = -1);
// The pose after toppling `start` (WXYZ quaternion, XYZ) over the edge opposite
// its ground arm `arm` (0..2: the jack body's x, y, z capsule).
// Surface clearance (m) between a fingertip sphere (radius 0.01) centered at
// Elbow-out kinematics. Each finger's base-to-upper and upper-to-middle joint
// axes meet at its shoulder, and the middle and lower links are 0.16 m, so
// |tip - shoulder| = 0.32 cos(knee / 2), where knee is the middle-to-lower
// joint (the joint closest to the tip). A negative knee angle points that joint
// away from the workspace center (every task starts near -1.4 to -1.6 rad); it
// can change sign only by straightening the finger at |tip - shoulder| = 0.32 m.
// Keeping every commanded fingertip within ElbowOutReach() of the shoulder
// keeps the knee at or below kElbowOutKneeLimit, so the elbow stays out.
inline constexpr double kElbowOutKneeLimit = -0.2;  // rad
Vector3d FingerShoulder(int finger);  // world, from urdf/trifinger.urdf
double ElbowOutReach();               // 0.32 cos(kElbowOutKneeLimit / 2) m
// The knee (middle-to-lower joint) center for a fingertip below the shoulders
// at `tip` with the elbow out: the finger's plane holds its shoulder, the tip and the base
// joint's radial axis, and the knee lies 0.16 m from both, on the outward side.
Vector3d ElbowOutKnee(int finger, const Vector3d& tip);
// Surface clearance (m; negative when overlapping) between two fingers' lower
// links ("stalks", fingertip spheres included) with their elbows out. Each
// stalk is the convex hull Drake uses for the lower link's mesh, bounded by
// four capsules along the knee-to-tip axis whose radii taper from 18.4 mm at
// the knee to 10.7 mm at the tip.
double StalkClearance(int finger_a, const Vector3d& tip_a, int finger_b,
                      const Vector3d& tip_b);
// Each entry packs the three XYZ fingertip centers at one path corner. Each
// finger's outward offset is shortened (to zero at the least) where the full
// offset would take a corner beyond ElbowOutReach() of its shoulder.
using RepositionPath = std::array<VectorXd, 4>;
RepositionPath MakeRepositionPath(const Settings&, const VectorXd& measured,
                                  const VectorXd& sample);
// Batches of corner moves. Within a batch, moving fingers may progress at
// independent rates. Every pair of fingers must keep 0.02 m fingertip-center
// separation and nonnegative StalkClearance throughout each batch (stalks are
// checked at most 2 mm of tip travel apart). A pair whose stalks already
// overlap at the start may not overlap further. Empty when no ordering of
// corners keeps every pair clear.
std::vector<std::array<int, 3>> ScheduleReposition(const RepositionPath&);

// `tip` and the jack at `pose` (WXYZ, XYZ); negative when they overlap.
double JackClearance(const Eigen::Matrix<double, 7, 1>& pose, const Vector3d& tip);
// trifinger_manual_start streams its slider fingertip positions here
// (lcmt_c3_state, 9 values) for the visualizer's live preview.
inline constexpr char kManualPreviewChannel[] = "TRIFINGER_MANUAL_PREVIEW";
Eigen::Matrix<double, 7, 1> ToppleJack(const Eigen::Matrix<double, 7, 1>& start,
                                       int arm);

drake::multibody::ModelInstanceIndex AddRobot(
    Plant*, drake::geometry::SceneGraph<double>* = nullptr,
    const std::string& fingertips_file = "");
drake::multibody::ModelInstanceIndex AddCubeAndGround(
    Plant*, bool reduced, const std::string& cube_file = "");
class RobotModel {
 public:
  RobotModel();
  VectorXd State(const VectorXd& q, const VectorXd& v, const VectorXd& cube);
  VectorXd Positions(const VectorXd& q);
  Plant plant{0.0};
  std::unique_ptr<Context> context;
};

// The object is the cube, sampling_c3's jack (bodies capsule_1..3), or any
// generated object (the anything task): convex pieces plus ground spheres.
class ReducedModel {
 public:
  explicit ReducedModel(const std::string& cube_file = "",
                        int ground_contacts = 4);
  Plant* plant;
  std::unique_ptr<drake::systems::Diagram<double>> diagram;
  std::unique_ptr<Context> root_context;
  Context* context;
  std::unique_ptr<drake::multibody::MultibodyPlant<drake::AutoDiffXd>> autodiff;
  std::unique_ptr<drake::systems::Context<drake::AutoDiffXd>> ad_context;
  std::vector<std::vector<drake::SortedPair<drake::geometry::GeometryId>>>
      pairs;
};
bool InWorkspace(const Settings&, const VectorXd&, double tolerance = 0);
bool ValidTrajectoryMessage(const lcmt_saved_traj&, int rows);
}  // namespace dairlib::trifinger_llm

namespace dairlib::trifinger_llm {
class Control {
 public:
  explicit Control(const Settings&);
  bool SetReference(const lcmt_timestamped_saved_traj&);
  VectorXd Compute(const VectorXd& q, const VectorXd& v, double time);
  const auto& debug() const { return debug_; }
  bool success() const { return osc_->last_solution_success(); }
  RobotModel model;

 private:
  Settings settings_;
  std::unique_ptr<systems::controllers::OperationalSpaceControl> osc_;
  std::unique_ptr<Context> context_;
  std::shared_ptr<drake::solvers::BoundingBoxConstraint> acceleration_;
  VectorXd times_;
  MatrixXd positions_, velocities_, forces_;
  VectorXd hold_;
  double stamp_{-1};
  lcmt_osc_output debug_{};
};
}  // namespace dairlib::trifinger_llm

namespace dairlib::trifinger_llm {
// Owns the reference's three-XYZ reduced model and the shared LLM controller.
// Repositioning uses measured fingertip positions and is independent of the generic
// Franka repositioner. Each finger traverses three sides of a rectangle: the
// current-to-sample segment, translated in XY by outward_distance along its
// perpendicular on the side away from the object, has two knots (the current
// location and the sample, offset). Every finger moves out to its first knot,
// along the translated segment to its second, then back in to its sample.
// Fingers advance in batches with disjoint swept paths, settling between batches.
class TrifingerLlmController {
 public:
  // spline (PD only): LLMPDController::UseCubicSpline.
  explicit TrifingerLlmController(const Settings&, bool pd = false,
                                  bool spline = false);
  bool SetSample(const VectorXd&);
  bool SetSubgoal(const VectorXd&);
  bool SetManualGoal(const VectorXd&);
  const VectorXd& final_goal() const { return settings_.final; }
  bool SetTrajectory(const lcmt_saved_traj&);
  // C3 only: the hybrid LQR low-level controller in place of C3, about the
  // LLM's predicted LCS positions (SetLQRReference, from query_LLM_lqr.py).
  void EnableHybridLQR(const systems::LLMC3Controller::HybridLQROptions& options) {
    DRAKE_THROW_UNLESS(c3_ != nullptr);
    c3_->set_hybrid_lqr(options);
  }
  void SetLQRReference(const lcmt_saved_traj& reference) {
    lqr_reference_ = reference;
  }
  // With a manual start, C3 begins only after Start() once the fingertips
  // have settled on the sample; leaving C3 requires another Start().
  void RequireStart() { require_start_ = true; }
  // C3 only: leave C3 mode at the next update (sampling C3's switch to a
  // lower-cost sample).
  void RequestReposition() {
    if (c3_) c3_->RequestReposition();
  }
  void Start() { start_requested_ = true; }
  bool start_requested() const { return start_requested_; }
  // Publish repositioning before the C3 solve can delay this measured-time
  // reference. The optional callback is used by the live LCM executable.
  void Update(const VectorXd& measured, double time,
              const std::function<void(const lcmt_timestamped_saved_traj&)>&
                  publish_reposition = {});
  const auto& tracking() const { return tracking_; }
  const auto& debug() const { return debug_; }
  const auto& mode_message() const { return mode_message_; }
  const VectorXd& target() const { return subgoal_; }
  bool active() const { return active_; }
  bool ready() const { return ready_; }
  // The current reposition leg: kOut (to the first knot), kAcross (to the
  // second knot), kIn (to the sample).
  enum RepositionLeg { kOut = 0, kAcross = 1, kIn = 2 };
  RepositionLeg leg() const { return leg_; }
  // True until all fingers have settled on the second knot.
  bool withdrawing() const { return leg_ != kIn; }
  // The knot the current leg moves to (the second knot during kIn).
  const VectorXd& waypoint() const { return knots_[leg_ == kOut ? 0 : 1]; }
  // The rectangle's two knots (9D), frozen when the sample arrives.
  const VectorXd& knot(int i) const { return knots_[i]; }
  // Publishes the planner channels of sampling_c3's LLM controllers not
  // published by RunController: execution trajectories and target-generator
  // info, plus, for C3, its current and dynamically feasible plans, contact
  // forces and debug output.
  void PublishPlannerChannels(drake::lcm::DrakeLcmInterface*) const;
  // C3 only: record and publish every solve's ADMM QPs, rollout and
  // mode-fixed QP (lcmt_c3_inspection) on this channel, after the planner
  // channels (empty: off).
  void set_c3_inspection_channel(const std::string& channel) {
    inspection_channel_ = channel;
    if (c3_) c3_->set_c3_inspection(!channel.empty());
  }
  ReducedModel model;

 private:
  template <class T>
  void Advance(T&, const VectorXd&, double);
  lcmt_timestamped_saved_traj Reposition(const VectorXd&, double);
  Settings settings_;
  std::string inspection_channel_;
  std::unique_ptr<systems::LLMC3Controller> c3_;
  std::unique_ptr<systems::LLMPDController> pd_;
  std::unique_ptr<Context> context_;
  VectorXd sample_, subgoal_;
  std::array<VectorXd, 2> knots_;
  RepositionLeg leg_{kOut};
  VectorXd reposition_start_;
  std::vector<std::array<int, 3>> reposition_schedule_;
  std::array<int, 3> reposition_progress_{};
  size_t reposition_batch_{0};
  bool have_sample_{false}, new_sample_{false}, ready_{false},
      active_{false}, require_start_{false}, start_requested_{false};
  lcmt_saved_traj trajectory_{};
  lcmt_saved_traj lqr_reference_{};
  lcmt_timestamped_saved_traj tracking_{}, mode_message_{}, reposition_{};
  lcmt_sampling_c3_debug debug_{};
  bool clear_c3_sample_{false};
  systems::RepositionTimer reposition_timer_;
  bool reposition_complete_{false}, reposition_timed_out_{false}, await_sample_clear_{false};
  VectorXd rejected_sample_, timeout_hold_;
  // Generalized gravity forces on C3's floating fingertips (constant).
  c3::systems::lcmt_generators::C3OutputGenerator c3_output_;
  c3::systems::lcmt_generators::ContactForceGenerator c3_forces_;
  std::unique_ptr<Context> c3_output_context_, c3_forces_context_;
};
// Clamps a reference's position knots into the workspace (Settings::lower/upper).
void ClampToWorkspace(const Settings&, lcmt_timestamped_saved_traj*);
lcmt_timestamped_saved_traj MakeReference(const VectorXd& p,
                                          const VectorXd& velocity, double time,
                                          double duration = .05);
}  // namespace dairlib::trifinger_llm

namespace dairlib::trifinger_llm {
// With manual_start, C3 waits for a rising edge on radio channel 12 (the Xbox
// Y button, or trifinger_manual_start's "Start C3" button).
// With sampling (jack C3 only), TrifingerSamplingC3 chooses the samples and
// subgoals instead of the LLM channels, and the chosen sample is published on
// SAMPLING_C3_REPOSITION_TARGET.
// A non-empty inspection_channel publishes lcmt_c3_inspection there (C3 only;
// TrifingerLlmController::set_c3_inspection_channel).
int RunController(const Settings&, const std::string& lcm_url, int steps,
                  bool pd, bool manual_start = false, bool spline = false,
                  bool sampling = false,
                  const std::string& inspection_channel = "",
                  const systems::LLMC3Controller::HybridLQROptions* lqr = nullptr,
                  const std::string& lqr_channel = "");
}
