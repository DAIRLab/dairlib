#pragma once

#include <array>
#include <map>

#include "c3/multibody/elastoplastic_lcs_factory_options.h"
#include "dairlib/lcmt_elastoplastic_network.hpp"
#include "dairlib/lcmt_material_points.hpp"
#include "examples/deform/particle_net.h"
#include "examples/deform/ninth_vertex.h"
#include "examples/deform/shape_distance.h"
#include "examples/deform/parameter_headers/deform_controller_params.h"
#include "examples/deform/parameter_headers/elastoplastic_sc3_options.h"
#include "examples/deform/parameter_headers/goal_params.h"
#include "systems/controllers/sampling_based_c3_controller.h"

#include "drake/multibody/plant/multibody_plant.h"

namespace dairlib {
namespace systems {

using c3::ElastoPlasticLCSFactoryOptions;

class ElastoPlasticSC3Controller : public SamplingC3Controller {
 public:
  // TODO @bibit:  should internal contact geometries already come in pairs?
  // Or should the code change to have adaptable graph structures based on the
  // current states of the deformable?
  explicit ElastoPlasticSC3Controller(
      drake::multibody::MultibodyPlant<double>& plant,
      drake::systems::Context<double>* context,
      drake::multibody::MultibodyPlant<drake::AutoDiffXd>& plant_ad,
      drake::systems::Context<drake::AutoDiffXd>* context_ad,
      const std::vector<
          std::vector<drake::SortedPair<drake::geometry::GeometryId>>>&
          external_contact_pair_lists,
      const std::vector<drake::geometry::GeometryId>&
          internal_contact_geometries,
      DeformControllerParams controller_params, bool verbose = false);

  /// Build the samples' LCSs on one thread per added pair of contexts (T-053).
  /// `context` and `context_ad` belong to the constructor's plants, must differ
  /// from the constructor's contexts and from each other, and must outlive this
  /// controller.  Without any, the LCSs are built one after another.
  void AddLCSThreadContexts(
      drake::systems::Context<double>* context,
      drake::systems::Context<drake::AutoDiffXd>* context_ad) {
    lcs_thread_contexts_.emplace_back(context, context_ad);
  }

  // Additional elastoplastic input port.
  const drake::systems::InputPort<double>& get_input_port_elastoplastic()
      const {
    return this->get_input_port(elastoplastic_input_port_);
  }
  // MPM particles, used to re-attach the 9th node p for every sample (T-006).
  // Only evaluated when reduced_model_params.use_ninth_vertex is set.
  const drake::systems::InputPort<double>& get_input_port_material_points()
      const {
    return this->get_input_port(material_points_input_port_);
  }

 private:
  drake::systems::EventStatus ComputePlan(
      const drake::systems::Context<double>& context,
      drake::systems::DiscreteValues<double>* discrete_state) const override;

  std::pair<double, std::vector<Eigen::VectorXd>> CalcCost(
      C3CostComputationType cost_type, const c3::LCS& lcs_for_cost,
      const c3::C3::CostMatrices& cost_mats,
      const std::shared_ptr<c3::C3>& c3_object,
      const bool& force_tracking_disabled,
      const bool& print_cost_breakdown) const;

  // The cost of a plan given as states x_plan (N + 1, x_plan[0] = the
  // sample's state) and inputs u_plan (N), rolled out as cost_type says.
  // CalcCost extracts the C3 plan and calls this; T-032 press plans call it
  // directly.
  std::pair<double, std::vector<Eigen::VectorXd>> CalcCostFromPlan(
      C3CostComputationType cost_type, const c3::LCS& lcs_for_plan,
      const c3::LCS& lcs_for_cost, const c3::C3::CostMatrices& cost_mats,
      const std::vector<Eigen::VectorXd>& x_desired,
      const std::vector<Eigen::VectorXd>& x_plan,
      const std::vector<Eigen::VectorXd>& u_plan,
      const bool& force_tracking_disabled, const bool& print_cost_breakdown,
      std::vector<std::vector<int>>* mode_guesses = nullptr,
      bool dent_yield_applied = false) const;

  // T-060: the ground contacts of the dough start closed where the dough is
  // observed (rest_ground_contacts).
  void RestGroundContacts(const Eigen::VectorXd& x0, int n_internal,
                          c3::LCS* lcs) const;
  // T-100: lcs with springs in place of the joints that elastic_joints names.
  c3::LCS WithSprings(const c3::LCS& lcs, const Eigen::VectorXd& x0,
                      const std::vector<double>& yield_forces,
                      const drake::systems::Context<double>& context) const;
  // T-109: the support nodes as one rigid body (rigid_support).
  bool rigid_support() const {
    return reduced_model_params_.rigid_support.value_or(false);
  }
  // T-060: lcs with the yield force of p's joints set, per knot, to
  // ninth_vertex_contact_pressure times the EE's contact area along x_ref.
  c3::LCS WithDentYield(const c3::LCS& lcs,
                        const std::vector<Eigen::VectorXd>& x_ref) const;

  // T-032: the press plan (x_ref, u_ref) for a sample state: EE reference
  // descending by depth over the horizon, but not below the press floor
  // (target top under the EE + candidate_press_floor_offset), feedforward
  // force -force.  Empty if the EE is not above the target or already at the
  // floor.
  std::pair<std::vector<Eigen::VectorXd>, std::vector<Eigen::VectorXd>>
  PressPlan(const Eigen::VectorXd& x0, double force, double depth) const;
  // T-040: the push plan: EE reference moving horizontally toward the
  // support nodes' xy centroid by distance over the horizon, feedforward
  // horizontal force toward it.  Empty unless the EE is below the highest
  // support node and at least 1 cm (xy) from the centroid.
  std::pair<std::vector<Eigen::VectorXd>, std::vector<Eigen::VectorXd>>
  PushPlan(const Eigen::VectorXd& x0, double force, double distance,
           bool along_goal = false) const;
  // T-057: horizontal push to where the EE sphere rests on the nearest side
  // face of the target.  Empty above or inside the target, or once there.
  std::pair<std::vector<Eigen::VectorXd>, std::vector<Eigen::VectorXd>>
  PushToTargetPlan(const Eigen::VectorXd& x0, double force) const;
  // T-074: move horizontally at the given angle [rad] with the EE sphere on the
  // target surface (see candidate_drag_forces).  Empty away from the target or
  // where it can take fewer than two steps.
  std::pair<std::vector<Eigen::VectorXd>, std::vector<Eigen::VectorXd>>
  DragPlan(const Eigen::VectorXd& x0, double force, double angle) const;
  // T-066: a stroke of the EE, (displacement over the horizon [m],
  // feedforward force along it [N]).
  using Stroke = Eigen::VectorXd;
  std::pair<std::vector<Eigen::VectorXd>, std::vector<Eigen::VectorXd>>
  StrokePlan(const Eigen::VectorXd& x0, const Stroke& stroke) const;
  // Change of cost over holding still for each (state, stroke); infinite
  // where a rollout fails or the state is empty.
  using StrokeScorer = std::function<std::vector<double>(
      const std::vector<Eigen::VectorXd>&, const std::vector<Stroke>&)>;
  // Cross-entropy search (see cem_rounds).  Without a fixed location it draws
  // the EE's start too.  Returns the best n strokes and their start states,
  // starts at least 5 mm apart unless the location is fixed.
  std::vector<std::pair<Eigen::VectorXd, Stroke>> CemSearch(
      const Eigen::VectorXd& x0, bool fixed_location, int n,
      const StrokeScorer& score) const;
  mutable std::optional<Stroke> cem_latch_;  // the committed stroke
  // T-071: the ranking cost of a plan with the learned model's prediction, on
  // the scale of ShapeRankingCost.  Holding still if the plan is empty.
  double LearnedCost(const std::vector<Eigen::VectorXd>& x_ref,
                     const std::vector<Eigen::VectorXd>& u_ref,
                     double q_node) const;
  std::optional<ParticleNet> particle_net_;
  mutable Eigen::MatrixXi particle_neighbors_;  // for particles_curr_
  // T-083, predictive sampling (see ps_samples): the nominal strokes at the
  // current location and at the repositioning target, empty for holding still.
  mutable Stroke ps_nominal_curr_;
  mutable Stroke ps_nominal_target_;
  // The nominal and ps_samples - 1 noisy copies of it, starting from x0.
  std::vector<Stroke> PredictiveSamples(const Eigen::VectorXd& x0,
                                        const Stroke& nominal) const;
  // The part of a stroke after the next plan's time is its last velocity, held.
  Stroke ContinueStroke(const Stroke& stroke) const;
  // Candidate k (press or push) at a sample state.
  std::pair<std::vector<Eigen::VectorXd>, std::vector<Eigen::VectorXd>>
  CandidatePlan(const Eigen::VectorXd& x0, int k) const;
  // The same, without rejecting strokes that would run into a wall.
  std::pair<std::vector<Eigen::VectorXd>, std::vector<Eigen::VectorXd>>
  CandidatePlanWithoutWalls(const Eigen::VectorXd& x0, int k) const;

  // Don't override the parent class version, since they differ in input
  // arguments.  Instead, keep the parent and child versions private from each
  // other.
  // Internal connections and yield forces are per sample, since the 9th node
  // p (T-006) attaches differently for each sample location.  When
  // ninth_vertex_masses is nonempty, p's mass is set per sample too.
  std::pair<std::vector<c3::LCS>, std::vector<c3::LCS>>
  CreateLCSObjectsForSamples(
      const std::vector<Eigen::VectorXd>& candidate_states,
      const drake::VectorX<double>& x_lcs_curr,
      const std::vector<
          std::vector<drake::SortedPair<drake::geometry::GeometryId>>>&
          internal_contact_pairs,
      const std::vector<std::vector<double>>& yield_forces,
      const std::vector<double>& ninth_vertex_masses,
      const ElastoPlasticLCSFactoryOptions& eplcs_factory_options) const;

  // T-006: for every candidate state, re-attaches p for the sample's EE
  // location: overwrites node p's position in the state, replaces the last 4
  // internal connections (p - face corner) and their yield forces, and
  // returns p's mass and its C3 target (the target surface point closest to
  // the sample's EE).  The hex nodes are those of x_lcs_curr.
  void AttachNinthVertexToSamples(
      const Eigen::Matrix3Xd& particles, const Eigen::VectorXd& x_lcs_curr,
      std::vector<Eigen::VectorXd>* candidate_states,
      std::vector<std::vector<drake::SortedPair<drake::geometry::GeometryId>>>*
          internal_contact_pairs,
      std::vector<std::vector<double>>* yield_forces,
      std::vector<double>* ninth_vertex_masses,
      std::vector<Eigen::Vector3d>* ninth_vertex_targets) const;

  void SetNodeMass(int node, double mass) const;
  void SetNodeMass(int node, double mass,
                   drake::systems::Context<double>* context,
                   drake::systems::Context<drake::AutoDiffXd>* context_ad) const;
  // T-053: contexts for building the samples' LCSs in parallel; empty = serial.
  std::vector<std::pair<drake::systems::Context<double>*,
                        drake::systems::Context<drake::AutoDiffXd>*>>
      lcs_thread_contexts_;
  // Latest MPM particles (set each plan when the 9th node is used).
  mutable Eigen::Matrix3Xd particles_curr_;
  mutable int n_internal_pairs_{0};

  void PruneOutdatedSamplesFromBuffer(
      const Eigen::VectorXd& x_lcs, int* num_in_buffer,
      Eigen::MatrixXd* sample_buffer, Eigen::VectorXd* sample_costs_buffer,
      const double& pos_error_sample_retention,
      [[maybe_unused]] const double& ang_error_sample_retention) const override;

  // Don't override the parent class version, since they differ in input
  // arguments (only by name).  Instead, keep the parent and child versions
  // private from each other.
  void KeepTrackOfC3ModeProgress(const drake::VectorX<double>& x_lcs_curr,
                                 const BasicVector<double>& x_lcs_final_des,
                                 bool& met_minimum_progress,
                                 const bool& print_current_node_cost) const;

  void ResetProgressMetrics() const;

  std::pair<std::vector<drake::SortedPair<drake::geometry::GeometryId>>,
            std::vector<double>>
  GetCurrentElastoPlasticProperties(const dairlib::lcmt_elastoplastic_network&
                                        elastoplastic_network_lcmt) const;

  // Sets each node body's mass in context_/context_ad_ from the latest
  // state-dependent per-node masses reported over LCM, so the LCS planning
  // model's dynamics reflect the deformable's current mass distribution.
  void SetNodeMasses(const dairlib::lcmt_elastoplastic_network&
                         elastoplastic_network_lcmt) const;

  drake::systems::InputPortIndex elastoplastic_input_port_;
  const int n_nodes_;
  const std::vector<drake::geometry::GeometryId> internal_contact_geometries_;
  // Index-aligned with internal_contact_geometries_/node_masses; populated
  // once at construction since node body topology never changes.
  std::vector<drake::multibody::BodyIndex> node_body_indices_;
  const ElastoPlasticGoalParams goal_params_;
  const ElastoPlasticSC3Options elastoplastic_sc3_options_;

  // T-006: optional 9th node p (always the last node).  The hex nodes are the
  // first n_hex_nodes_; node errors, progress and sampling use only those.
  drake::systems::InputPortIndex material_points_input_port_;
  const ReducedModelParams reduced_model_params_;
  const bool use_ninth_vertex_;
  const int n_hex_nodes_;
  std::vector<drake::geometry::GeometryId> hex_contact_geometries_;
  std::optional<NinthVertexTopology> ninth_vertex_topology_;
  // Axis-aligned box of the fixed hex node targets.  p's target is the point
  // of shape_target_'s surface (this box, or target_mesh_file) closest to the
  // sample's EE.
  mutable Eigen::Vector3d target_box_lo_;
  mutable Eigen::Vector3d target_box_hi_;

  // T-008: full-shape sample-ranking cost (shape_ranking_cost_scale > 0).
  double shape_ranking_cost_scale_{0};
  bool full_shape_ranking_cost_{false};  // T-056
  std::optional<Eigen::Vector2d> push_slide_;  // T-057
  // The push_slide_ to use for a stroke that starts at ee (T-074).
  std::optional<Eigen::Vector2d> PushSlide(const Eigen::Vector3d& ee) const;
  // T^2 [m^2] of the particles after a rollout, and their horizontal centroid.
  double PredictedShapeError(const Eigen::Matrix3Xd& nodes_start,
                             const Eigen::Matrix3Xd& nodes_end,
                             const Eigen::Matrix3Xd& ee_path,
                             Eigen::Vector2d* centroid = nullptr) const;
  bool full_shape_node_motion_{true};          // T-057
  bool push_slide_adds_{false};                // T-060
  bool full_shape_terminal_cost_{false};       // T-061
  double full_shape_centroid_weight_{0};       // T-075
  std::optional<FlowField> flow_field_;        // T-076
  std::vector<Eigen::AlignedBox3d> walls_;     // T-079
  double flow_field_bias_{0};                  // T-076
  mutable Eigen::Vector2d target_centroid_{0, 0};
  mutable std::optional<ShapeTarget> shape_target_;
  // Sets all of the above from the target's nodes and mesh (the box of the
  // nodes without a mesh), and target_top_grid_ from shape_target_.
  void LoadTarget(const std::vector<Eigen::Vector3d>& nodes,
                  const std::optional<std::string>& mesh_file);
  void FillTargetTopGrid();
  // T-092: everything computed from the target, per phase of goal_sequence
  // (empty without that option).  UsePhase makes one of them the target.
  struct Target {
    Eigen::Vector3d box_lo, box_hi;
    ShapeTarget shape;
    Eigen::Vector2d centroid, top_grid_lo;
    Eigen::MatrixXd top_grid;
  };
  std::vector<Target> phases_;
  mutable int phase_{0};
  void UsePhase(int phase) const;
  // Sum over plan steps of scale * n_hex * Q_node(t) * E(S(x_t), target).
  double ShapeRankingCost(const std::vector<Eigen::VectorXd>& XX,
                          const std::vector<Eigen::MatrixXd>& Q_cost) const;

  // T-032: candidate press plans (empty: off).
  std::vector<std::pair<double, double>> press_candidates_;  // (force, depth)
  // T-040, per press_candidates_ entry: 0 press, 1 push toward the support
  // node centroid, 2 push along the goal displacement, kPushToTarget (T-057).
  static constexpr char kPushToTarget{3};
  static constexpr char kDrag{4};  // T-074, (force, direction [rad])
  std::vector<char> candidate_is_push_;
  static constexpr int kMaxPushLatchPlans{8};
  double press_floor_offset_{0.0175};  // default: EE radius - 2 mm
  bool press_commit_{false};
  // The committed press (index into press_candidates_) and its age in plans.
  mutable int press_latch_{-1};
  mutable int press_latch_age_{0};
  static constexpr int kMaxPressLatchPlans{12};
  // T-035: reposition once the current-location plan has predicted no
  // improvement over holding for kPlanHoldsStreak plans (negative: off).
  double plan_holds_margin_{-1};
  mutable int plan_holds_streak_{0};
  bool stall_requires_better_sample_{false};  // T-038
  // T-072: env DEFORM_PRINT_STROKES=1 prints every scored stroke (sample, index,
  // cost of holding, cost, EE reference per knot, force per knot, EE velocity)
  // and scores all of them, also while a stroke is committed.
  bool print_strokes_{false};
  bool t039_diag_{false};  // T-039: env DEFORM_T039_DIAG=1 prints press screening
  static constexpr int kPlanHoldsStreak{2};
  static constexpr double kPressFloorTolerance{0.002};
  // Highest point of the target surface on the vertical line through (x, y).
  std::optional<double> TargetTopZ(double x, double y) const;
  // T-042: lowest EE center height for a press at (x, y): TargetTopZ plus
  // press_floor_offset_, or with candidate_press_tool_floor the height at
  // which the EE sphere rests on the target shape, minus the same overshoot.
  // Empty where no target lies under the EE center.
  std::optional<double> PressFloorZ(double x, double y) const;
  bool press_tool_floor_{false};
  // Target top heights on a kTopGrid grid from target_top_grid_lo_ (-inf: no
  // target there); filled when press_tool_floor_ is set.
  static constexpr double kTopGrid{0.001};
  mutable Eigen::Vector2d target_top_grid_lo_{0, 0};
  mutable Eigen::MatrixXd target_top_grid_;
  // T-073: radius of the EE sphere [m] (reduced_model_params.tip_radius()).
  const double ee_radius_;
  // T-090: the whole tip, a sphere or a roller of that radius (at the start, if
  // it turns).
  const Tool tool_;
  // T-091: a roller that turns.  The planner draws one of the directions
  // tools_ (ee_roller_yaws) with each start location; a contact plan keeps it.
  // Between two locations the arm turns the tool at travel height, and lowers it
  // only once it has turned.
  const std::vector<Tool> tools_;
  const std::vector<double> yaws_;  // [rad], empty if the tool does not turn
  static constexpr double kTurnSpeed{2.0};  // [rad/s]; joint 7 allows 2.6
  bool turns() const { return !yaws_.empty(); }
  // The tool that the geometry rules below use: that of the sample whose
  // UseTool is in scope in this thread, tool_ otherwise.
  const Tool& tool() const {
    return active_tool_ != nullptr ? *active_tool_ : tool_;
  }
  static thread_local const Tool* active_tool_;
  class UseTool {
   public:
    explicit UseTool(const Tool* tool) : previous_(active_tool_) {
      if (tool != nullptr) active_tool_ = tool;
    }
    ~UseTool() { active_tool_ = previous_; }
    UseTool(const UseTool&) = delete;
    UseTool& operator=(const UseTool&) = delete;

   private:
    const Tool* previous_;
  };
  // The tool of sample i of this plan, for UseTool; null if the tool is fixed.
  const Tool* SampleTool(int i) const {
    return turns() ? &tools_.at(sample_yaws_.at(i)) : nullptr;
  }
  // Index into yaws_ per sample of this plan, and per EE location that this or
  // an earlier plan considered (locations are copied unchanged into the sample
  // buffers and the repositioning target).
  mutable std::vector<int> sample_yaws_;
  mutable std::map<std::array<double, 3>, int> yaw_of_location_;
  int YawIndex(const Eigen::Vector3d& location) const;
  void RememberYaws(const std::vector<Eigen::VectorXd>& states) const;
  // The rows of the unsuccessful buffer that had the direction yaws_[yaw].
  Eigen::MatrixXd UnsuccessfulSamples(int yaw) const;
  // The tool's direction now [rad], as commanded, and the turn of the last
  // repositioning move (direction per time).
  mutable double yaw_curr_{0};
  mutable Eigen::VectorXd turn_times_, turn_yaws_;
  mutable double turn_height_{0};  // lowest EE height at which it may turn
  mutable double turn_goal_{0};
  bool IsTurning() const;  // between two of the directions
  // contact_pairs_ with the EE geometry of each direction.
  std::vector<
      std::vector<std::vector<drake::SortedPair<drake::geometry::GeometryId>>>>
      contact_pairs_per_yaw_;
  bool WaitAboveSample(const Eigen::VectorXd& x_lcs, Eigen::Vector3d* target,
                       SamplingC3RepositionParams* params) const override;
  void PlanTurn(const Eigen::MatrixXd& knots,
                const Eigen::VectorXd& timestamps) const override;
  bool SendsEEOrientation() const override {
    return turns() || SamplingC3Controller::SendsEEOrientation();
  }
  void IncludeEEOrientationTargetIfEnabled(
      LcmTrajectory* lcm_trajectory, const Eigen::Vector3d& ee_position,
      const Eigen::VectorXd& timestamps) const override;
  // Mean of the target triangles' vertices, xy (as PushPlan's goal).
  Eigen::Vector2d TargetCentroidXY() const;
  // T-044: a sample beside the dough's outline (see surface_side_fraction).
  Eigen::Vector3d SideSurfaceSample(const Eigen::Matrix3Xd& particles) const;

  // T-049: EE center height at which the sphere, moved in a straight line from
  // start to target, stays pwl_object_clearance above every particle.  0 if
  // that option is not set or there are no particles.
  // T-079: whether the EE sphere at `ee` overlaps a wall, or (with any_height)
  // would at some height.
  bool TouchesWall(const Eigen::Vector3d& ee, bool any_height = false) const;
  double MinRepositioningHeight(const Eigen::Vector3d& start,
                                const Eigen::Vector3d& target) const override;
  // T-042: with probability surface_sample_fraction, moves each candidate
  // state's EE over the dough's top surface (see the option).
  void ReplaceWithSurfaceSamples(const Eigen::Matrix3Xd& particles,
                                 std::vector<Eigen::VectorXd>* states) const;
  // A press plan replaces the C3 plan only if cheaper by this fraction.
  static constexpr double press_win_margin_{1e-3};
  // Per-plan counts of samples whose press plan beat C3, for the log line.
  mutable int press_plan_count_{0};
  mutable int press_win_current_{0};
  mutable int press_win_best_{0};

  // Variables specific for elastoplastic controller that replace the parent
  // class's variables of similar purposes.
  mutable double lowest_node_current_cost_;  // lowest_pos_and_rot_current_cost_
  mutable double lowest_node_error_;         // lowest_position_error_
  mutable double current_node_error_;        // current_position_error_
  mutable std::queue<double> node_cost_history_;  // object_config_cost_history_
};

}  // namespace systems
}  // namespace dairlib
