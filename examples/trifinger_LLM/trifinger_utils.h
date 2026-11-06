#pragma once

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
  template <class A>
  void Serialize(A* a) {
    a->Visit(DRAKE_NVP(max_plan_age));
    a->Visit(DRAKE_NVP(workspace_horizon));
    a->Visit(DRAKE_NVP(force_tracking));
    a->Visit(DRAKE_NVP(force_contact_distance));
  }
};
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
  template <class A>
  void Serialize(A* a) {
    a->Visit(DRAKE_NVP(orientations));
    a->Visit(DRAKE_NVP(heights));
    a->Visit(DRAKE_NVP(probabilities));
  }
};
// In goal_params' kRandom mode, replace the final object pose following
// sampling_c3's jack goal generator: a stable nominal orientation with a
// random world yaw, resting at a random XY. The jack uses goal_generator.h's
// eight orientations; the anything task draws uniformly from its StablePoses.
// Other goal modes are unchanged.
void RandomizeFinalGoal(Settings*, unsigned seed);
// Replace the final object pose with one of the three single topples of the
// jack's initial stance (sim q_init_objects): the jack rolls over the edge
// between two of its three ground-contacting capsule ends onto the opposite end
// of its third arm. The topple is chosen at random by seed; the goal's pose is
// the exact pivot about that edge, so it keeps the start's support height.
void ToppleFinalGoal(Settings*, unsigned seed);
// The pose after toppling `start` (WXYZ quaternion, XYZ) over the edge opposite
// its ground arm `arm` (0..2: the jack body's x, y, z capsule).
// Surface clearance (m) between a fingertip sphere (radius 0.01) centered at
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
// Repositioning is measured, synchronized, and independent of the generic
// Franka repositioner: move all fingers to bisector waypoints opposite the cube,
// then approach all samples.
class TrifingerLlmController {
 public:
  // spline (PD only): LLMPDController::UseCubicSpline.
  explicit TrifingerLlmController(const Settings&, bool pd = false,
                                  bool spline = false);
  bool SetSample(const VectorXd&);
  bool SetSubgoal(const VectorXd&);
  bool SetTrajectory(const lcmt_saved_traj&);
  // With a manual start, C3 begins only after Start() once the fingertips
  // have settled on the sample; leaving C3 requires another Start().
  void RequireStart() { require_start_ = true; }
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
  bool withdrawing() const { return withdraw_; }
  const VectorXd& waypoint() const { return outward_; }
  // Publishes the planner channels of sampling_c3's LLM controllers not
  // published by RunController: execution trajectories and target-generator
  // info, plus, for C3, its current and dynamically feasible plans, contact
  // forces and debug output.
  void PublishPlannerChannels(drake::lcm::DrakeLcmInterface*) const;
  ReducedModel model;

 private:
  template <class T>
  void Advance(T&, const VectorXd&, double);
  lcmt_timestamped_saved_traj Reposition(const VectorXd&, double);
  Settings settings_;
  std::unique_ptr<systems::LLMC3Controller> c3_;
  std::unique_ptr<systems::LLMPDController> pd_;
  std::unique_ptr<Context> context_;
  VectorXd sample_, subgoal_, outward_;
  bool have_sample_{false}, new_sample_{false}, withdraw_{true}, ready_{false},
      active_{false}, require_start_{false}, start_requested_{false};
  lcmt_saved_traj trajectory_{};
  lcmt_timestamped_saved_traj tracking_{}, mode_message_{}, reposition_{};
  lcmt_sampling_c3_debug debug_{};
  bool clear_c3_sample_{false};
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
int RunController(const Settings&, const std::string& lcm_url, int steps,
                  bool pd, bool manual_start = false, bool spline = false);
}
