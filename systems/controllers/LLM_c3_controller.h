#pragma once

#include <array>
#include <map>
#include <queue>
#include <string>
#include <vector>

#include <drake/common/yaml/yaml_io.h>

#include "c3/core/c3.h"
#include "systems/controllers/end_effector_tilt.h"
#include "systems/controllers/hybrid_lqr.h"
#include "c3/core/c3_options.h"
#include "c3/core/lcs.h"
#include "c3/core/solver_options_io.h"
#include "c3/multibody/lcs_factory.h"
#include "c3/multibody/lcs_factory_options.h"
#include "c3/systems/framework/c3_output.h"
#include "common/find_resource.h"
#include "common/update_context.h"
#include "dairlib/lcmt_c3_inspection.hpp"
#include "dairlib/lcmt_sampling_c3_debug.hpp"
#include "dairlib/lcmt_saved_traj.hpp"
#include "dairlib/lcmt_timestamped_saved_traj.hpp"
#include "examples/sampling_c3/parameter_headers/goal_params.h"
#include "examples/sampling_c3/parameter_headers/progress_params.h"
#include "examples/sampling_c3/parameter_headers/reposition_params.h"
#include "examples/sampling_c3/parameter_headers/sampling_c3_controller_params.h"
#include "examples/sampling_c3/parameter_headers/sampling_c3_options.h"
#include "examples/sampling_c3/parameter_headers/sampling_params.h"
#include "examples/sampling_c3/reposition.h"
#include "lcm/lcm_trajectory.h"
#include "systems/framework/timestamped_vector.h"

#include "drake/systems/framework/leaf_system.h"

namespace dairlib {
using drake::AutoDiffVecXd;
using drake::AutoDiffXd;
using drake::MatrixX;
using drake::SortedPair;
using drake::VectorX;
using drake::geometry::GeometryId;
using drake::math::ExtractGradient;
using drake::math::ExtractValue;
using drake::multibody::MultibodyPlant;
using drake::systems::BasicVector;
using drake::systems::Context;
using systems::TimestampedVector;

namespace systems {

enum ModeSwitchReason {
  kNoSwitch,
  kToC3Cost,
  kToC3ReachedReposTarget,
  kToReposCost,
  kToReposUnproductive,
  kToC3Xbox,
  kRepositionTimeout,
  // The C3 stage ended because its solve failed (a QP fell back, the plan was
  // not finite, or the measured joints left their limits): the hand freezes
  // and the query is asked for a new proposal.
  kC3SolveFailure,
  // Hybrid LQR low-level controller: the stage ran its whole horizon (the
  // LLM's predicted trajectory) and returns to the LLM.
  kLQRHorizonEnd
};

enum PursuedTargetSource { kNoTarget, kPrevious, kNewSample, kFromBuffer };

class LLMC3Controller : public drake::systems::LeafSystem<double> {
 public:
  explicit LLMC3Controller(
      drake::multibody::MultibodyPlant<double>& plant,
      drake::systems::Context<double>* context,
      drake::multibody::MultibodyPlant<drake::AutoDiffXd>& plant_ad,
      drake::systems::Context<drake::AutoDiffXd>* context_ad,
      const std::vector<
          std::vector<drake::SortedPair<drake::geometry::GeometryId>>>&
          contact_geoms,
      SamplingC3ControllerParams controller_params, bool verbose = false);

  /// Multiple Cartesian actors. State order is [3E fingertip positions,
  /// 7O object poses, 3E fingertip velocities, 6O object velocities]. Inputs
  /// and actor trajectories use XYZ blocks in the same end-effector order.
  LLMC3Controller(
      drake::multibody::MultibodyPlant<double>& plant,
      drake::systems::Context<double>* context,
      drake::multibody::MultibodyPlant<drake::AutoDiffXd>& plant_ad,
      drake::systems::Context<drake::AutoDiffXd>* context_ad,
      const std::vector<
          std::vector<drake::SortedPair<drake::geometry::GeometryId>>>&
          contact_geoms,
      SamplingC3ControllerParams controller_params, int num_end_effectors,
      bool verbose = false);

  struct JointSpaceActor {
    int num_joints;
    int num_end_effectors{1};
  };
  // A fully actuated articulated actor preceding the floating objects in q/v.
  // Samples and execution trajectories contain joint coordinates, not XYZ.
  LLMC3Controller(
      MultibodyPlant<double>& plant, Context<double>* context,
      MultibodyPlant<AutoDiffXd>& plant_ad, Context<AutoDiffXd>* context_ad,
      const std::vector<std::vector<SortedPair<GeometryId>>>& contact_geoms,
      SamplingC3ControllerParams controller_params, JointSpaceActor actor,
      bool verbose = false);

  int num_end_effectors() const { return num_end_effectors_; }

  // Disable aborts on measured/sample workspace excursions for wrappers that
  // project C3 execution references. Planning constraints remain enabled.
  // With a connected reposition_ready input, let it alone decide when
  // repositioning is complete (e.g. a joint-space repositioner that settles
  // within its own tolerance, short of the sample where a link rests on the
  // object), instead of also requiring every actor coordinate within 5 mm/rad.
  void set_reposition_ready_decides(bool enabled) {
    reposition_ready_decides_ = enabled;
  }
  void set_workspace_checks_enabled(bool enabled) {
    workspace_checks_enabled_ = enabled;
  }
  // Disable C3's position constraints (workspace_limits on the end effectors
  // and objects, end_effector_workspace_limits) for wrappers that clamp the
  // executed position knots instead, as the iC3 trifinger controllers do.
  // Velocity and input limits remain.
  void set_position_constraints_enabled(bool enabled) {
    position_constraints_enabled_ = enabled;
  }
  // Disable C3's end-effector velocity constraints (ee_velocity_limits).
  // Joint-space C3: the joint position limits as state constraints at every
  // knot (off: the executor clamps the plan to them instead).
  void set_joint_limit_constraints_enabled(bool enabled) {
    joint_limit_constraints_enabled_ = enabled;
  }
  void set_velocity_constraints_enabled(bool enabled) {
    velocity_constraints_enabled_ = enabled;
  }
  // Replace the per-end-effector workspace limits used as planning
  // constraints (e.g. after a regrasp moves an end effector elsewhere).
  void set_end_effector_workspace_limits(
      const std::vector<std::vector<Eigen::VectorXd>>& limits) {
    DRAKE_THROW_UNLESS(limits.size() ==
                       sampling_c3_options_.end_effector_workspace_limits.size());
    sampling_c3_options_.end_effector_workspace_limits = limits;
  }

  // Extra linear state constraints lower <= row * x <= upper, applied at
  // every knot of each subsequent solve (e.g. linearized finger separation).
  struct StateConstraint {
    Eigen::RowVectorXd row;
    double lower, upper;
  };
  // weight * sum_i |v[i+1] - v[i]|^2 on every plan's state velocities (an
  // acceleration cost; C3::AddAccelerationCost), added each solve (0: off).
  // Execution knots keep the measurement's time (as in joint space): the
  // first knot is the measured state, so the executor starts partway along
  // the plan instead of at a measurement one solve time old. Default: the
  // knots start at the solve's end.
  void set_measurement_clock(bool on) { measurement_clock_ = on; }
  // C3's floating actor carries its own weight, so its input includes the
  // force holding the actor against gravity. The OSC already compensates the
  // robot's gravity, so when enabled the C3 execution force target adds the
  // actor's generalized gravity (B^T tau_g) to remove it, as iC3's
  // C3TrajectoryGenerator does. Cartesian actors only; repositioning force
  // targets stay zero.
  // Contact-pair groups (indices into contact_pairs) that resolve at most one
  // contact per object geometry: each geometry on an unanchored body takes its
  // closest pair, and the group keeps the closest N of those. Use it when an
  // object's contact spheres meet an environment split into convex pieces, so
  // a sphere on a seam between two pieces is not resolved twice. Other groups
  // keep the N closest pairs.
  // The num_to_select closest pairs, at most one per geometry on an
  // unanchored body (each such geometry contributes its closest pair). Pairs
  // with zero or two such geometries are never duplicates. If too few distinct
  // geometries exist, the closest skipped pairs fill the remaining slots.
  static std::vector<SortedPair<GeometryId>> GetClosestPairsOnePerObjectGeometry(
      const drake::multibody::MultibodyPlant<double>& plant,
      const drake::systems::Context<double>& context,
      const std::vector<SortedPair<GeometryId>>& pairs, int num_to_select);
  // Flange also leans away from this environment footprint (e.g. the
  // block_ramp ramp) when near it; with tilt_ee_away_from_object only.
  void set_tilt_footprint(const TiltFootprint& footprint) {
    tilt_footprint_ = footprint;
  }
  // Sample evaluation (e.g. trifinger sampling C3): the latest C3 plan and
  // the cost matrices it was solved with.
  std::shared_ptr<c3::C3> current_plan() const { return c3_curr_plan_; }
  c3::C3::CostMatrices cost_matrices() const {
    return c3::C3::CostMatrices(Q_, R_, G_, U_);
  }
  // Leave C3 mode at the next update (sampling C3: a lower-cost sample),
  // with mode switch reason kToReposCost.
  void RequestReposition() const { reposition_requested_ = true; }
  void set_one_contact_per_object_geometry_groups(std::vector<int> groups) {
    one_contact_per_object_geometry_groups_ = std::move(groups);
  }
  // The num_to_select closest pairs, at most one per pair of bodies (the
  // bodies of the pair's two geometries): e.g. one contact per finger link
  // when every pair is a link's contact sphere against the object. If too few
  // distinct body pairs exist, the closest skipped pairs fill the remaining
  // slots. body_alias maps a body to the body it counts as (e.g. two finger
  // links treated as one link); unmapped bodies count as themselves.
  static std::vector<SortedPair<GeometryId>> GetClosestPairsOnePerBodyPair(
      const drake::multibody::MultibodyPlant<double>& plant,
      const drake::systems::Context<double>& context,
      const std::vector<SortedPair<GeometryId>>& pairs, int num_to_select,
      const std::map<drake::multibody::BodyIndex, drake::multibody::BodyIndex>&
          body_alias = {});
  // Contact-pair groups that resolve at most one contact per body pair
  // (GetClosestPairsOnePerBodyPair); exclusive with the groups above.
  void set_one_contact_per_body_pair_groups(std::vector<int> groups) {
    one_contact_per_body_pair_groups_ = std::move(groups);
  }
  // Contact-pair groups resolved by SpreadContactPairsOnePerObjectGeometry
  // (contact_pair_selection.h) with this touch distance (m): one contact per
  // object geometry, and, when more geometries touch than the group's count,
  // the touching ones spread as far apart as possible. Exclusive with the
  // groups above.
  void set_spread_contact_groups(std::vector<int> groups, double touch_distance) {
    spread_contact_groups_ = std::move(groups);
    spread_touch_distance_ = touch_distance;
  }
  // For those groups: count body `from` as body `to` when choosing at most one
  // contact per body pair (contact resolution only; the LCS keeps both
  // bodies' geometry).
  void set_contact_resolution_body_alias(drake::multibody::BodyIndex from,
                                         drake::multibody::BodyIndex to) {
    contact_resolution_body_alias_[from] = to;
  }
  void set_remove_actor_gravity_from_force_target(bool on) {
    DRAKE_THROW_UNLESS(!on || !joint_space_);
    remove_actor_gravity_ = on;
  }
  // num_velocities > 0 penalizes only the first num_velocities entries of the
  // velocity block (e.g. the end effector's in a Franka LCS); -1: all n_v.
  void set_acceleration_cost(double weight, int num_velocities = -1) {
    DRAKE_THROW_UNLESS(weight >= 0);
    DRAKE_THROW_UNLESS(num_velocities == -1 ||
                       (num_velocities > 0 && num_velocities <= n_v_));
    acceleration_cost_ = weight;
    acceleration_cost_num_v_ = num_velocities;
  }
  void set_extra_state_constraints(std::vector<StateConstraint> constraints) {
    for (const auto& c : constraints)
      DRAKE_THROW_UNLESS(c.row.size() == n_x_ && c.lower <= c.upper);
    extra_state_constraints_ = std::move(constraints);
  }

  // Hybrid LQR low-level controller in place of C3. The LLM predicts the
  // LCS positions (actor coordinates, then each object's [quaternion,
  // position]) over the stage at a few knot times (get_input_port_lqr_reference:
  // an lcmt_saved_traj with trajectory "lcs_position_reference", times in
  // seconds from the stage start). The reference is interpolated at the LCS
  // dt; at each reference state, Drake signed-distance queries resolve the
  // contact pairs (as C3 does) and which of them touch (within
  // contact_distance); the nonnegative contact impulses that best explain the
  // predicted step decide which touching pairs carry load, and the predicted
  // slip at a loaded pair decides its mode (above slide_speed: sliding, only
  // the cone edge most opposed to the slip active; else sticking, every edge
  // active). Each step's
  // LCS, with its mode fixed,
  // is affine; mode transitions (contact made: plastic impact reset with the
  // signed-distance guard; contact broken: the normal impulse guard) map state
  // variations through saltation matrices. A time-varying LQR toward the
  // subgoal (C3's Q and R) about the reference runs for `horizon` seconds
  // from the stage start, then the stage ends (kLQRHorizonEnd). Each update
  // rolls the LQR policy out N steps from the measured state for the executor,
  // exactly where C3's plan would go.
  struct HybridLQROptions {
    double horizon = 5.0;            // s
    double contact_distance = 0.001; // m
    // A loaded contact slides (one cone edge active) when the predicted
    // tangential speed at its witness points exceeds this; otherwise it sticks.
    double slide_speed = 0.002;      // m/s
    // Weight on |x - x_ref|^2_Q (times C3's Q) in addition to the subgoal cost.
    double reference_weight = 0.0;
  };
  void set_hybrid_lqr(const HybridLQROptions& options) {
    hybrid_lqr_ = true;
    hybrid_lqr_options_ = options;
  }
  bool hybrid_lqr() const { return hybrid_lqr_; }
  // The latest hybrid LQR policy (nullptr before the first reference).
  const HybridLQRPolicy* hybrid_lqr_policy() const {
    return lqr_policy_valid_ ? &lqr_policy_ : nullptr;
  }
  const drake::systems::InputPort<double>& get_input_port_lqr_reference() const {
    return this->get_input_port(lqr_reference_input_port_);
  }

  // C3 inspector (systems/visualization/c3_inspector.h): record every ADMM
  // QP solution, the C3 solution before the final rollout, the rollout and
  // the mode-fixed QP of each solve for get_output_port_c3_inspection. Costs
  // a copy per QP in the solve and forward kinematics per knot when the port
  // is evaluated. Off: the port outputs no layers.
  void set_c3_inspection(bool on) { c3_inspection_ = on; }
  bool c3_inspection() const { return c3_inspection_; }

  // Wall-clock milliseconds: preparation, LCS, QP setup, solve, outputs, total.
  const std::array<double, 6>& last_plan_timing() const { return plan_timing_; }

  /// Optional readiness signal from a full-order repositioning controller.
  /// An unconnected port defaults to ready for existing single-actor demos.
  // Cancel a stalled external reposition without pretending C3 was entered.
  void AbortReposition() const {
    llm_sample_is_valid_ = false;
    finished_reposition_flag_ = false;
    holding_ = false;
    reposition_timed_out_ = true;
    descent_timer_.Reset();
  }

  const drake::systems::InputPort<double>& get_input_port_reposition_ready() const {
    return this->get_input_port(reposition_ready_input_port_);
  }

  // Input ports
  const drake::systems::InputPort<double>& get_input_port_target() const {
    return this->get_input_port(target_input_port_);
  }
  const drake::systems::InputPort<double>& get_input_port_final_target() const {
    return this->get_input_port(final_target_input_port_);
  }
  const drake::systems::InputPort<double>& get_input_port_radio() const {
    return this->get_input_port(radio_port_);
  }
  const drake::systems::InputPort<double>& get_input_port_lcs_state() const {
    return this->get_input_port(lcs_state_input_port_);
  }
  const drake::systems::InputPort<double>& get_input_port_sample() const {
    return this->get_input_port(sample_input_port_);
  }

  bool llm_sample_is_valid() const { return llm_sample_is_valid_; }
  void set_llm_sample_is_valid(bool valid) const { llm_sample_is_valid_ = valid; }
  bool is_doing_c3() const { return is_doing_c3_; }
  // The C3 problem of the most recent solve (nullptr before the first), for
  // diagnostics.
  const c3::C3* c3_plan() const { return c3_curr_plan_.get(); }

  // Output ports
  const drake::systems::OutputPort<double>&
  get_output_port_c3_solution_curr_plan() const {
    return this->get_output_port(c3_solution_curr_plan_port_);
  }
  const drake::systems::OutputPort<double>&
  get_output_port_c3_solution_curr_plan_actor() const {
    return this->get_output_port(c3_solution_curr_plan_actor_port_);
  }
  const drake::systems::OutputPort<double>&
  get_output_port_c3_solution_curr_plan_object() const {
    return this->get_output_port(c3_solution_curr_plan_object_port_);
  }
  const drake::systems::OutputPort<double>&
  get_output_port_c3_intermediates_curr_plan() const {
    return this->get_output_port(c3_intermediates_curr_plan_port_);
  }
  const drake::systems::OutputPort<double>&
  get_output_port_lcs_contact_jacobian_curr_plan() const {
    return this->get_output_port(lcs_contact_jacobian_curr_plan_port_);
  }
  const drake::systems::OutputPort<double>&
  get_output_port_dynamically_feasible_curr_plan_actor() const {
    return this->get_output_port(dynamically_feasible_curr_plan_actor_port_);
  }
  const drake::systems::OutputPort<double>&
  get_output_port_dynamically_feasible_curr_plan_object() const {
    return this->get_output_port(dynamically_feasible_curr_plan_object_port_);
  }
  const drake::systems::OutputPort<double>&
  get_output_port_c3_traj_execute_actor() const {
    return this->get_output_port(c3_traj_execute_actor_port_);
  }
  const drake::systems::OutputPort<double>&
  get_output_port_repos_traj_execute_actor() const {
    return this->get_output_port(repos_traj_execute_actor_port_);
  }
  const drake::systems::OutputPort<double>& get_output_port_traj_execute_actor()
      const {
    return this->get_output_port(traj_execute_actor_port_);
  }
  const drake::systems::OutputPort<double>& get_output_port_is_c3_mode() const {
    return this->get_output_port(is_c3_mode_port_);
  }
  const drake::systems::OutputPort<double>& get_output_port_debug() const {
    return this->get_output_port(debug_lcmt_port_);
  }
  // lcmt_c3_inspection of the latest solve (no layers unless
  // set_c3_inspection(true)).
  const drake::systems::OutputPort<double>& get_output_port_c3_inspection()
      const {
    return this->get_output_port(c3_inspection_port_);
  }

 private:
  LLMC3Controller(
      MultibodyPlant<double>& plant, Context<double>* context,
      MultibodyPlant<AutoDiffXd>& plant_ad, Context<AutoDiffXd>* context_ad,
      const std::vector<std::vector<SortedPair<GeometryId>>>& contact_geoms,
      SamplingC3ControllerParams controller_params, int num_end_effectors,
      int actor_coordinates, bool joint_space, bool verbose);
  const char* ActorPositionName() const {
    return joint_space_ ? "joint_position_target"
                        : "end_effector_position_target";
  }
  const char* ActorInputName() const {
    return joint_space_ ? "joint_torque_target" : "end_effector_force_target";
  }
  void NormalizeObjectQuaternions(Eigen::VectorXd* state) const;
  void UpdateModelContext(const Eigen::VectorXd& state) const;
  /// Function for computing one control loop
  drake::systems::EventStatus ComputePlan(
      const drake::systems::Context<double>& context,
      drake::systems::DiscreteValues<double>* discrete_state) const;

  /// Helper functions
  void ResolvePredictedEEState(const bool& is_teleop,
                               drake::VectorX<double>& x_lcs_curr) const;

  // Clamps actor coordinates [start, start + size) of x_lcs_curr (and their
  // velocities) toward x_pred_curr_plan_.
  void ClampEndEffectorAcceleration(drake::VectorX<double>& x_lcs_curr,
                                    int start, int size) const;

  void CheckForWorkspaceLimitViolations(
      const TimestampedVector<double>* lcs_x_curr) const;

  // C3's quaternion-dependent cost block (use_quaternion_dependent_cost): the
  // weighted, regularized Hessian of the squared angle between quat and
  // quat_desired.
  Eigen::MatrixXd QuaternionCostBlock(const Eigen::VectorXd& quat,
                                      const Eigen::VectorXd& quat_desired) const;
  void UpdateCostMatrices(const drake::VectorX<double>& x_lcs_curr,
                          const BasicVector<double>& x_lcs_des,
                          const C3Options& c3_options) const;

  std::vector<SortedPair<GeometryId>> GetResolvedContactPairs(
      const drake::multibody::MultibodyPlant<double>& plant,
      const drake::systems::Context<double>& context,
      const std::vector<std::vector<SortedPair<GeometryId>>>& contact_geoms,
      const std::vector<int>& resolve_contacts_to_list,
      std::vector<int> num_friction_directions, bool verbose) const;

  double PlanarEndEffectorHeight(const Eigen::Vector3d& position) const;
  void UpdateC3ExecutionTrajectory(const Eigen::VectorXd& x_lcs,
                                   const double& t_context) const;

  void UpdateRepositioningExecutionTrajectory(const Eigen::VectorXd& x_lcs,
                                              const double& t_context) const;

  void KeepTrackOfC3ModeProgress(
      const drake::VectorX<double>& x_lcs_curr,
      const BasicVector<double>& x_lcs_final_des,
      bool& reset_progress_cost_buffer,
      const bool& print_current_pos_and_rot_cost) const;

  void ResetProgressMetrics() const;
  // Hybrid LQR mode.
  void BuildHybridLQR(const LcmTrajectory& reference, const Eigen::VectorXd& goal,
                      const Eigen::VectorXd& x_now,
                      const LCSFactoryOptions& lcs_factory_options) const;
  void ComputeHybridLQRPlan(const Eigen::VectorXd& x_init, bool in_stage,
                            double time) const;
  // The current plan (C3's solution, or the hybrid LQR rollout): N_ knots of
  // z = [x; lambda; u; 0...], and their x and u parts.
  std::vector<Eigen::VectorXd> PlanFullSolution() const;
  std::vector<Eigen::VectorXd> PlanStateSolution() const;
  std::vector<Eigen::VectorXd> PlanInputSolution() const;
  double PlanDt() const { return hybrid_lqr_ ? lqr_dt_ : dt_; }
  // Ends the running C3 stage after a failed solve (kC3SolveFailure).
  void EndC3StageOnFailure(const std::string& why) const;

  void IncludeEEOrientationTargetIfEnabled(
      LcmTrajectory* lcm_trajectory, const Eigen::Vector3d& ee_position,
      const Eigen::VectorXd& timestamps) const;

  /// Output port functions
  void OutputC3SolutionCurrPlan(
      const drake::systems::Context<double>& context,
      c3::systems::C3Output::C3Solution* c3_solution) const;
  void OutputC3SolutionCurrPlanActor(
      const drake::systems::Context<double>& context,
      dairlib::lcmt_timestamped_saved_traj* output) const;
  void OutputC3SolutionCurrPlanObject(
      const drake::systems::Context<double>& context,
      dairlib::lcmt_timestamped_saved_traj* output) const;
  void OutputC3IntermediatesCurrPlan(
      const drake::systems::Context<double>& context,
      c3::systems::C3Output::C3Intermediates* c3_intermediates) const;
  void OutputLCSContactJacobianCurrPlan(
      const drake::systems::Context<double>& context,
      std::vector<c3::multibody::LCSContactDescription>*
          lcs_contact_descriptions) const;
  void OutputDynamicallyFeasibleCurrPlanActor(
      const drake::systems::Context<double>& context,
      dairlib::lcmt_timestamped_saved_traj*
          dynamically_feasible_curr_plan_actor) const;
  void OutputDynamicallyFeasibleCurrPlanObject(
      const drake::systems::Context<double>& context,
      dairlib::lcmt_timestamped_saved_traj*
          dynamically_feasible_curr_plan_object) const;
  void OutputC3TrajExecuteActor(
      const drake::systems::Context<double>& context,
      lcmt_timestamped_saved_traj* c3_execution_lcm_traj) const;
  void OutputReposTrajExecuteActor(
      const drake::systems::Context<double>& context,
      lcmt_timestamped_saved_traj* repos_execution_lcm_traj) const;
  void OutputTrajExecuteActor(
      const drake::systems::Context<double>& context,
      lcmt_timestamped_saved_traj* execution_lcm_traj) const;
  void OutputIsC3Mode(const drake::systems::Context<double>& context,
                      dairlib::lcmt_timestamped_saved_traj* is_c3_mode) const;
  void OutputDebug(const drake::systems::Context<double>& context,
                   dairlib::lcmt_sampling_c3_debug* debug_msg) const;
  void OutputC3Inspection(const drake::systems::Context<double>& context,
                          dairlib::lcmt_c3_inspection* inspection) const;

  drake::systems::InputPortIndex radio_port_;
  drake::systems::InputPortIndex final_target_input_port_;
  drake::systems::InputPortIndex target_input_port_;
  drake::systems::InputPortIndex lcs_state_input_port_;
  drake::systems::InputPortIndex sample_input_port_;
  drake::systems::InputPortIndex reposition_ready_input_port_;
  drake::systems::InputPortIndex lqr_reference_input_port_;

  // Current plan output port indices
  drake::systems::OutputPortIndex c3_solution_curr_plan_port_;
  drake::systems::OutputPortIndex c3_solution_curr_plan_actor_port_;
  drake::systems::OutputPortIndex c3_solution_curr_plan_object_port_;
  drake::systems::OutputPortIndex c3_intermediates_curr_plan_port_;
  drake::systems::OutputPortIndex lcs_contact_jacobian_curr_plan_port_;
  // Execution trajectory output port indices
  drake::systems::OutputPortIndex c3_traj_execute_actor_port_;
  drake::systems::OutputPortIndex repos_traj_execute_actor_port_;
  drake::systems::OutputPortIndex traj_execute_actor_port_;
  drake::systems::OutputPortIndex is_c3_mode_port_;
  // Dynamically feasible plan output port indices
  drake::systems::OutputPortIndex dynamically_feasible_curr_plan_actor_port_;
  drake::systems::OutputPortIndex dynamically_feasible_curr_plan_object_port_;
  // Debug output port index
  drake::systems::OutputPortIndex debug_lcmt_port_;
  drake::systems::OutputPortIndex c3_inspection_port_;

  // This plant_ has been made 'not const' so that the context can be updated.
  drake::multibody::MultibodyPlant<double>& plant_;
  drake::systems::Context<double>* context_;
  drake::multibody::MultibodyPlant<drake::AutoDiffXd>& plant_ad_;
  drake::systems::Context<drake::AutoDiffXd>* context_ad_;
  const std::vector<
      std::vector<drake::SortedPair<drake::geometry::GeometryId>>>&
      contact_pairs_;
  c3::multibody::ContactModel contact_model_;

  const SamplingC3ControllerParams controller_params_;
  SamplingC3Options sampling_c3_options_;
  const SamplingC3RepositionParams reposition_params_;
  const SamplingC3ProgressParams progress_params_;
  const SamplingC3GoalParams goal_params_;
  const SamplingParams sampling_params_;
  const int num_end_effectors_;
  const int n_ee_;  // Actor coordinates: Cartesian XYZ blocks or joints.
  const bool joint_space_;
  double acceleration_cost_ = 0;
  int acceleration_cost_num_v_ = -1;  // -1: the whole velocity block
  bool measurement_clock_ = false;
  bool remove_actor_gravity_ = false;
  std::vector<int> one_contact_per_object_geometry_groups_;
  std::optional<TiltFootprint> tilt_footprint_;
  mutable bool reposition_requested_ = false;
  std::vector<int> one_contact_per_body_pair_groups_;
  std::vector<int> spread_contact_groups_;
  double spread_touch_distance_ = 0;
  std::map<drake::multibody::BodyIndex, drake::multibody::BodyIndex>
      contact_resolution_body_alias_;
  bool workspace_checks_enabled_{true};
  bool reposition_ready_decides_{false};
  bool position_constraints_enabled_{true};
  bool velocity_constraints_enabled_{true};
  bool joint_limit_constraints_enabled_{true};
  drake::solvers::SolverOptions solver_options_;

  const bool verbose_;
  int n_q_;
  int n_v_;
  int n_x_;
  int n_lambda_;
  int n_u_;
  int N_;
  int n_z_;

  double solve_time_filter_constant_;
  drake::systems::DiscreteStateIndex plan_start_time_index_;

  const bool adaptive_ee_tilt_;
  double max_ee_dist_from_workspace_center_ = 0.5;
  Eigen::Vector3d workspace_center_ = Eigen::Vector3d::Zero();

  mutable double dt_;

  mutable std::vector<Eigen::MatrixXd> Q_;
  mutable std::vector<Eigen::MatrixXd> R_;
  mutable std::vector<Eigen::MatrixXd> G_;
  mutable std::vector<Eigen::MatrixXd> U_;

  // Keep track of current C3 execution's best seen cost.
  mutable int best_progress_steps_ago_ = 0;
  mutable double lowest_cost_ = -1.0;
  mutable double lowest_pos_and_rot_current_cost_ = -1.0;
  mutable double lowest_position_error_ = -1.0;
  mutable double lowest_orientation_error_ = -1.0;
  mutable double current_position_error_ = 0.0;
  mutable double current_orientation_error_ = 0.0;
  mutable std::queue<double> object_config_cost_history_;

  mutable double filtered_solve_time_ = 0;

  // Predictions for the end effector location.
  mutable Eigen::VectorXd x_pred_curr_plan_;
  mutable Eigen::VectorXd x_from_last_control_loop_;
  mutable Eigen::VectorXd x_pred_from_last_control_loop_;
  mutable Eigen::VectorXd ee_position_curr_;

  // C3 solution for current location.
  mutable std::shared_ptr<c3::C3> c3_curr_plan_;
  mutable std::vector<Eigen::VectorXd> z_sol_curr_plan_;
  mutable std::vector<Eigen::VectorXd> delta_curr_plan_;
  mutable std::vector<Eigen::VectorXd> w_curr_plan_;

  // Dynamically feasible trajectory.
  mutable std::vector<Eigen::VectorXd> dynamically_feasible_curr_plan_;

  // The current plan's LCS factory. C3's final rollout (do_final_rollout)
  // relinearizes with it, so it lives as long as c3_curr_plan_.
  mutable std::shared_ptr<c3::multibody::LCSFactory> lcs_factory_curr_plan_;
  // C3 inspector (set_c3_inspection): what the latest solve used.
  bool c3_inspection_ = false;
  mutable int inspection_solve_count_ = 0;
  mutable double inspection_time_ = 0;
  mutable bool inspection_is_c3_mode_ = false;
  mutable Eigen::VectorXd inspection_plan_init_state_;
  mutable std::vector<SortedPair<GeometryId>> inspection_contact_pairs_;
  mutable LCSFactoryOptions inspection_lcs_factory_options_;

  // LCS trajectories for C3 or repositioning modes.
  mutable LcmTrajectory c3_execution_lcm_traj_;
  mutable LcmTrajectory repos_execution_lcm_traj_;

  // Reposition target from input port.
  mutable Eigen::VectorXd reposition_target_;
  mutable Eigen::VectorXd prev_repositioning_target_;

  // Track previous inputs to detect port changes.
  mutable Eigen::VectorXd prev_sample_input_;
  mutable Eigen::VectorXd prev_subgoal_input_;
  mutable bool has_initialized_input_ports_ = false;

  // To detect if the final goal has been updated.
  mutable Eigen::VectorXd x_final_target_;
  mutable int detected_goal_changes_ = -1;
  mutable bool achieved_fixed_goal_ = false;

  mutable bool is_doing_c3_ = false;
  mutable bool prev_is_doing_c3_ = false;
  // Joint space: the measured joints were more than 1 mrad outside their
  // limits this update (the state C3 plans from is clamped back to them).
  mutable bool joint_limit_violation_ = false;
  // Set when a C3 stage ended on a failed solve (EndC3StageOnFailure); the
  // debug output reports kC3SolveFailure until a new sample is accepted.
  mutable bool c3_failure_pending_ = false;
  mutable bool finished_reposition_flag_ = false;
  mutable bool crossed_cost_switching_threshold_ = false;
  mutable bool llm_sample_is_valid_ = false;
  mutable RepositionTimer descent_timer_;
  mutable bool reposition_timed_out_ = false;
  // Repositioning mode without a valid sample (waiting for the LLM): the
  // actor positions latched when the wait began, held until a sample arrives.
  mutable bool holding_ = false;
  mutable Eigen::VectorXd hold_ee_position_;
  // Repositioning to a sample: the farthest actor's closest approach to it
  // so far, when that was last improved, and the sample it is for.
  mutable double closest_approach_ = 0;
  mutable double approach_time_ = 0;
  mutable Eigen::VectorXd approach_target_;
  mutable std::array<double, 6> plan_timing_{};
  std::vector<StateConstraint> extra_state_constraints_;
  mutable bool prev_radio_13_valid_ = false;

  mutable ModeSwitchReason mode_switch_reason_ = kNoSwitch;

  // Hybrid LQR mode (set_hybrid_lqr).
  bool hybrid_lqr_ = false;
  HybridLQROptions hybrid_lqr_options_;
  mutable HybridLQRPolicy lqr_policy_;
  mutable bool lqr_policy_valid_ = false;
  mutable double lqr_dt_ = 0;
  mutable double lqr_stage_start_ = 0;
  mutable double lqr_last_update_ = -1;
  mutable std::vector<uint8_t> lqr_reference_bytes_;
  mutable Eigen::VectorXd lqr_goal_;
  mutable std::vector<Eigen::VectorXd> lqr_plan_z_;
  mutable PursuedTargetSource pursued_target_source_ = kNoTarget;
};

}  // namespace systems
}  // namespace dairlib
