#include "systems/controllers/elastoplastic_sampling_c3_controller.h"

#include <array>
#include <atomic>
#include <omp.h>

#include <cstdlib>
#include <fstream>
#include <algorithm>
#include <cmath>
#include <limits>
#include <numeric>
#include <stdexcept>
#include <sstream>
#include <string>
#include <optional>
#include <tuple>

#include "c3/core/c3_miqp.h"
#include "c3/core/c3_plus.h"
#include "c3/core/c3_qp.h"
#include "c3/core/traj_eval.h"
#include "common/math_utils.h"
#include "dairlib/lcmt_radio_out.hpp"
#include "examples/deform/elastic_joints.h"
#include "examples/deform/rigid_support.h"
#include "examples/deform/mpm_model_reducer.h"
#include "examples/sampling_c3/generate_samples.h"

#include "drake/common/drake_assert.h"

namespace dairlib {

using c3::C3;
using c3::C3MIQP;
using c3::C3Plus;
using c3::C3QP;
using c3::ElastoPlasticLCSFactoryOptions;
using c3::LCS;
using c3::multibody::ElastoPlasticLCSFactory;
using c3::multibody::LCSFactory;
using c3::traj_eval::TrajectoryEvaluator;
using drake::SortedPair;
using drake::geometry::FrameId;
using drake::geometry::GeometryId;
using drake::geometry::QueryObject;
using drake::systems::Context;
using drake::systems::DiscreteValues;
using Eigen::MatrixXd;
using Eigen::RowVectorXd;
using Eigen::Vector2d;
using Eigen::Vector3d;
using Eigen::VectorXd;
using std::vector;

namespace systems {

ElastoPlasticSC3Controller::ElastoPlasticSC3Controller(
    drake::multibody::MultibodyPlant<double>& plant,
    drake::systems::Context<double>* context,
    drake::multibody::MultibodyPlant<drake::AutoDiffXd>& plant_ad,
    drake::systems::Context<drake::AutoDiffXd>* context_ad,
    const vector<vector<SortedPair<GeometryId>>>& external_contact_pair_lists,
    const vector<GeometryId>& internal_contact_geometries,
    DeformControllerParams controller_params, bool verbose)
    : SamplingC3Controller(
          plant, context, plant_ad, context_ad, external_contact_pair_lists,
          std::move(controller_params.sampling_c3_controller_params), verbose,
          3 * controller_params.elastoplastic_sc3_options.num_internal_contacts,
          /*declare_actor_object_plan_ports=*/false),
      goal_params_(controller_params.elastoplastic_goal_params),
      internal_contact_geometries_(internal_contact_geometries),
      n_nodes_(internal_contact_geometries.size()),
      elastoplastic_sc3_options_(controller_params.elastoplastic_sc3_options),
      reduced_model_params_(controller_params.reduced_model_params),
      use_ninth_vertex_(controller_params.reduced_model_params.use_ninth_vertex),
      n_hex_nodes_(n_nodes_ - (use_ninth_vertex_ ? 1 : 0)),
      ee_radius_(controller_params.reduced_model_params.tip_radius()),
      tool_(controller_params.reduced_model_params.tool()),
      tools_(controller_params.reduced_model_params.tools()),
      yaws_(controller_params.reduced_model_params.ee_roller_yaws.value_or(
          vector<double>{})) {
  this->set_name("elastoplastic_sc3_controller");

  // T-006: the 9th node p, if used, is the last node.
  DRAKE_DEMAND(n_nodes_ == reduced_model_params_.num_nodes());
  hex_contact_geometries_.assign(
      internal_contact_geometries_.begin(),
      internal_contact_geometries_.begin() + n_hex_nodes_);
  shape_ranking_cost_scale_ =
      elastoplastic_sc3_options_.shape_ranking_cost_scale.value_or(0.0);
  if (use_ninth_vertex_ || shape_ranking_cost_scale_ > 0) {
    ninth_vertex_topology_ = NinthVertexTopology::FromTetrahedra(
        reduced_model_params_.support_directions,
        reduced_model_params_.tetrahedra);
    DRAKE_DEMAND(static_cast<int>(
                     goal_params_.fixed_node_targets_vector.size()) >=
                 n_hex_nodes_);
    for (const vector<double>& wall : reduced_model_params_.walls.value_or(
             vector<vector<double>>{})) {
      DRAKE_THROW_UNLESS(wall.size() == 6);
      walls_.emplace_back(Vector3d(wall[0], wall[1], wall[2]),
                          Vector3d(wall[3], wall[4], wall[5]));
      DRAKE_THROW_UNLESS((walls_.back().sizes().array() > 0).all());
    }
    LoadTarget(goal_params_.fixed_node_targets_vector,
               elastoplastic_sc3_options_.target_mesh_file);
    full_shape_ranking_cost_ =
        elastoplastic_sc3_options_.full_shape_ranking_cost.value_or(false);
    if (full_shape_ranking_cost_) {
      DRAKE_THROW_UNLESS(shape_ranking_cost_scale_ > 0);
      full_shape_terminal_cost_ =
          elastoplastic_sc3_options_.full_shape_terminal_cost.value_or(false);
      full_shape_node_motion_ =
          elastoplastic_sc3_options_.full_shape_node_motion.value_or(true);
      full_shape_centroid_weight_ =
          elastoplastic_sc3_options_.full_shape_centroid_weight.value_or(0);
      DRAKE_THROW_UNLESS(full_shape_centroid_weight_ >= 0);
      if (full_shape_centroid_weight_ > 0) {
        std::cout << "T-075: adding " << full_shape_centroid_weight_
                  << " x the squared distance of the dough's centroid from "
                  << target_centroid_.transpose() << std::endl;
      }
      const auto& slide = elastoplastic_sc3_options_.full_shape_push_slide;
      if (slide.has_value()) {
        DRAKE_THROW_UNLESS(slide->size() == 2);
        push_slide_ = Vector2d(slide->at(0), slide->at(1));
        push_slide_adds_ =
            elastoplastic_sc3_options_.full_shape_push_slide_adds.value_or(
                false);
        std::cout << "T-057: pushes slide the dough by max(" << slide->at(0)
                  << " D, D - " << slide->at(1) << " m)" << std::endl;
      }
      const auto& field = elastoplastic_sc3_options_.full_shape_flow_field;
      if (field.has_value()) {
        DRAKE_THROW_UNLESS(field->size() == 7);
        const auto& f = *field;
        flow_field_ = FlowField{f[0], f[1], f[2], f[3], f[4], f[5]};
        flow_field_bias_ = f[6];
        std::cout << "T-076: the dough around a dent moves by the flow field"
                  << std::endl;
      }
      if (elastoplastic_sc3_options_.learned_model_file.has_value()) {
        if (!elastoplastic_sc3_options_.ablate_c3_plan.value_or(false) ||
            !full_shape_terminal_cost_) {
          throw std::runtime_error(
              "learned_model_file needs ablate_c3_plan and "
              "full_shape_terminal_cost");
        }
        // The network was trained with this tip.
        DRAKE_THROW_UNLESS(ee_radius_ == 0.0195 && tool().is_sphere());
        particle_net_.emplace(*elastoplastic_sc3_options_.learned_model_file);
        std::cout << "T-071: strokes are scored by the learned model "
                  << *elastoplastic_sc3_options_.learned_model_file
                  << std::endl;
      }
      std::cout << "T-056: ranking by the predicted full particle shape"
                << std::endl;
    }
    if (shape_ranking_cost_scale_ > 0) {
      std::cout << "Ranking samples by the full-shape distance, scale "
                << shape_ranking_cost_scale_ << std::endl;
    }
  }

  if (turns()) {  // T-091
    yaw_curr_ = reduced_model_params_.ee_roller->at(1);
    if (IsTurning()) {
      throw std::runtime_error(
          "ee_roller_yaws must contain the direction in ee_roller");
    }
    // Not supported with a turning tool: walls, and executing plans one period
    // late (the direction at the next plan would be that of the plan before).
    DRAKE_THROW_UNLESS(walls_.empty());
    DRAKE_THROW_UNLESS(reposition_params_.pwl_object_clearance.has_value());
    DRAKE_THROW_UNLESS(
        elastoplastic_sc3_options_.surface_sample_fraction.value_or(0) > 0);
    const vector<GeometryId> geometries = plant_.GetCollisionGeometriesForBody(
        plant_.GetBodyByName("end_effector_simple"));
    DRAKE_THROW_UNLESS(geometries.size() == yaws_.size());
    for (const GeometryId& g : geometries) {
      auto pairs = contact_pairs_;
      for (auto& group : pairs) {
        for (auto& pair : group) {
          if (pair.first() == geometries[0]) pair = {g, pair.second()};
          else if (pair.second() == geometries[0]) pair = {pair.first(), g};
        }
      }
      contact_pairs_per_yaw_.push_back(pairs);
    }
    std::cout << "T-091: the planner chooses among " << yaws_.size()
              << " directions of the roller" << std::endl;
  }

  // T-087: SampleIsAcceptable drops samples outside the workspace without a
  // word; with a small tip that was every sample beside the dough.
  if (shape_target_.has_value() && sampling_params_.filter_samples_for_safety &&
      elastoplastic_sc3_options_.surface_side_fraction.value_or(0) > 0) {
    const double side_z =
        shape_target_->lo()(2) +
        elastoplastic_sc3_options_.surface_side_height.value_or(0.025);
    const double lowest = elastoplastic_sc3_options_.workspace_limits[2][3] +
                          elastoplastic_sc3_options_.workspace_margins;
    if (side_z < lowest - 1e-9) {
      throw std::runtime_error(
          "surface_side_height puts every sample beside the dough at z = " +
          std::to_string(side_z) + " m, below the workspace limit plus margin " +
          std::to_string(lowest) + " m");
    }
  }

  // T-032: candidate press plans.
  if (elastoplastic_sc3_options_.candidate_press_forces.has_value() &&
      elastoplastic_sc3_options_.candidate_press_depths.has_value()) {
    for (double f : *elastoplastic_sc3_options_.candidate_press_forces) {
      for (double d : *elastoplastic_sc3_options_.candidate_press_depths) {
        press_candidates_.emplace_back(f, d);
        candidate_is_push_.push_back(0);
      }
    }
  }
  if (elastoplastic_sc3_options_.candidate_push_forces.has_value() &&
      elastoplastic_sc3_options_.candidate_push_distances.has_value()) {
    for (double f : *elastoplastic_sc3_options_.candidate_push_forces) {
      for (double d : *elastoplastic_sc3_options_.candidate_push_distances) {
        press_candidates_.emplace_back(f, d);
        candidate_is_push_.push_back(1);
        if (elastoplastic_sc3_options_.candidate_push_along_goal.value_or(
                false)) {
          press_candidates_.emplace_back(f, d);
          candidate_is_push_.push_back(2);
        }
      }
    }
  }
  if (elastoplastic_sc3_options_.candidate_push_to_target_forces.has_value()) {
    for (double f :
         *elastoplastic_sc3_options_.candidate_push_to_target_forces) {
      press_candidates_.emplace_back(f, 0);
      candidate_is_push_.push_back(kPushToTarget);
    }
  }
  if (elastoplastic_sc3_options_.candidate_drag_forces.has_value()) {
    const int n =
        elastoplastic_sc3_options_.candidate_drag_directions.value_or(8);
    for (double f : *elastoplastic_sc3_options_.candidate_drag_forces) {
      for (int i = 0; i < n; i++) {
        press_candidates_.emplace_back(f, 2 * M_PI * i / n);
        candidate_is_push_.push_back(kDrag);
      }
    }
  }
  if (!press_candidates_.empty() ||
      elastoplastic_sc3_options_.ninth_vertex_target_below_ee.value_or(
          false)) {
    // Press plans give only the EE reference; the object states must come
    // from an impedance rollout.
    const auto ct = progress_params_.cost_type;
    DRAKE_THROW_UNLESS(
        ct == C3CostComputationType::kSimImpedance ||
        ct == C3CostComputationType::kSimImpedanceReplaceC3EEPlan ||
        ct == C3CostComputationType::kSimImpedanceObjectCostOnly);
    DRAKE_THROW_UNLESS(shape_target_.has_value());
    press_floor_offset_ =
        elastoplastic_sc3_options_.candidate_press_floor_offset.value_or(
            ee_radius_ - 0.002);
    press_tool_floor_ =
        elastoplastic_sc3_options_.candidate_press_tool_floor.value_or(false);
    FillTargetTopGrid();
    press_commit_ =
        elastoplastic_sc3_options_.candidate_press_commit.value_or(false);
    const int n_push = press_candidates_.size() -
                       std::count(candidate_is_push_.begin(),
                                  candidate_is_push_.end(), 0);
    std::cout << "T-032: scoring " << press_candidates_.size() - n_push
              << " candidate press plans and " << n_push
              << " push plans (T-040) per sample" << std::endl;
  }

  plan_holds_margin_ =
      elastoplastic_sc3_options_.reposition_when_plan_holds.value_or(-1);
  stall_requires_better_sample_ =
      elastoplastic_sc3_options_.stall_requires_better_sample.value_or(false);
  t039_diag_ = std::getenv("DEFORM_T039_DIAG") != nullptr;
  print_strokes_ = std::getenv("DEFORM_PRINT_STROKES") != nullptr;
  if (plan_holds_margin_ >= 0) {
    std::cout << "T-035: reposition when the current plan predicts less than "
              << 100 * plan_holds_margin_ << "% improvement over holding"
              << std::endl;
  }

  if (goal_params_.goal_sequence.has_value()) {  // T-092
    DRAKE_THROW_UNLESS(elastoplastic_sc3_options_.target_mesh_file.has_value() &&
                       shape_target_.has_value());
    const auto store = [this]() {
      phases_.push_back({target_box_lo_, target_box_hi_, *shape_target_,
                         target_centroid_, target_top_grid_lo_,
                         target_top_grid_});
    };
    store();
    for (const GoalPhase& phase : *goal_params_.goal_sequence) {
      std::cout << "T-092: from " << phase.start_time << " s on:" << std::endl;
      LoadTarget(phase.node_targets, phase.target_mesh_file);
      FillTargetTopGrid();
      store();
    }
    UsePhase(0);
  }

  // Edit some of the work of the parent constructor.
  dt_ = elastoplastic_sc3_options_.planning_dt_pose;  // Always in pose mode.
  // Use GetC3Options() (i.e. c3_options_pose) rather than the inherited
  // C3Options::G/U, which C3Options::Serialize builds incorrectly for the
  // elastoplastic case: it bakes g_internal_slack/sigma into g_lambda before
  // g_u and g_eta are separated, producing a 165x165 matrix instead of 205x205.
  G_ = vector<MatrixXd>(N_, elastoplastic_sc3_options_.GetC3Options().G);
  U_ = vector<MatrixXd>(N_, elastoplastic_sc3_options_.GetC3Options().U);
  // Need to rebuild C3 plan objects since they use differently sized LCS.
  auto lcs_placeholder = LCS::CreatePlaceholderLCS(
      n_x_, n_u_, n_lambda_ + n_lambda_internal_, N_, dt_);
  if (elastoplastic_sc3_options_.c3_osqp_settings_file.has_value()) {
    solver_options_ =
        drake::yaml::LoadYamlFile<c3::SolverOptionsFromYaml>(
            *elastoplastic_sc3_options_.c3_osqp_settings_file)
            .GetAsSolverOptions(drake::solvers::OsqpSolver::id());
    std::cout << "T-082: C3's OSQP settings from "
              << *elastoplastic_sc3_options_.c3_osqp_settings_file << std::endl;
  }
  auto x_desired_placeholder = vector<VectorXd>(N_ + 1, VectorXd::Zero(n_x_));
  C3Options c3_options = elastoplastic_sc3_options_.GetC3Options();
  if (elastoplastic_sc3_options_.projection_type == "MIQP") {
    c3_curr_plan_ = std::make_unique<C3MIQP>(lcs_placeholder,
                                             C3::CostMatrices(Q_, R_, G_, U_),
                                             x_desired_placeholder, c3_options);
    c3_best_plan_ = std::make_unique<C3MIQP>(lcs_placeholder,
                                             C3::CostMatrices(Q_, R_, G_, U_),
                                             x_desired_placeholder, c3_options);
    c3_buffer_plan_ = std::make_unique<C3MIQP>(
        lcs_placeholder, C3::CostMatrices(Q_, R_, G_, U_),
        x_desired_placeholder, c3_options);
  } else if (elastoplastic_sc3_options_.projection_type == "QP") {
    c3_curr_plan_ = std::make_unique<C3QP>(lcs_placeholder,
                                           C3::CostMatrices(Q_, R_, G_, U_),
                                           x_desired_placeholder, c3_options);
    c3_best_plan_ = std::make_unique<C3QP>(lcs_placeholder,
                                           C3::CostMatrices(Q_, R_, G_, U_),
                                           x_desired_placeholder, c3_options);
    c3_buffer_plan_ = std::make_unique<C3QP>(lcs_placeholder,
                                             C3::CostMatrices(Q_, R_, G_, U_),
                                             x_desired_placeholder, c3_options);
  } else if (elastoplastic_sc3_options_.projection_type == "C3+") {
    c3_curr_plan_ = std::make_unique<C3Plus>(lcs_placeholder,
                                             C3::CostMatrices(Q_, R_, G_, U_),
                                             x_desired_placeholder, c3_options);
    c3_best_plan_ = std::make_unique<C3Plus>(lcs_placeholder,
                                             C3::CostMatrices(Q_, R_, G_, U_),
                                             x_desired_placeholder, c3_options);
    c3_buffer_plan_ = std::make_unique<C3Plus>(
        lcs_placeholder, C3::CostMatrices(Q_, R_, G_, U_),
        x_desired_placeholder, c3_options);
  }  // No need to throw error otherwise since done by parent constructor.
  n_z_ = c3_curr_plan_->GetZSize();

  // Look up each node's BodyIndex once (topology is fixed; only mass changes).
  // The same BodyIndex numbering is shared between plant_ and plant_ad_.
  const auto& query_object =
      plant_.get_geometry_query_input_port().template Eval<QueryObject<double>>(
          *context_);
  for (const auto& geom_id : internal_contact_geometries_) {
    FrameId frame_id = query_object.inspector().GetFrameId(geom_id);
    node_body_indices_.push_back(plant_.GetBodyFromFrameId(frame_id)->index());
  }

  // New input port for elastoplastic network.
  elastoplastic_input_port_ =
      this->DeclareAbstractInputPort(
              "elastoplastic_network",
              drake::Value<dairlib::lcmt_elastoplastic_network>{})
          .get_index();
  material_points_input_port_ =
      this->DeclareAbstractInputPort(
              "lcmt_material_points",
              drake::Value<dairlib::lcmt_material_points>{})
          .get_index();

  // No DeclareForcedDiscreteUpdateEvent here: SamplingC3Controller already
  // declares one for the virtual ComputePlan, which dispatches to this class's
  // override.  Declaring a second one made every control step run the whole
  // sample-and-solve twice, which doubled compute and advanced the step-counted
  // progress parameters (e.g. progress_enforced_over_n_loops) twice per step.

  // Use sampling and repositioning strategies compatible with the state
  // representation of a deformable object.
  DRAKE_DEMAND(sampling_params_.sampling_strategy ==
                   SamplingStrategy::kRandomOnSphereAroundDeformable ||
               sampling_params_.sampling_strategy ==
                   SamplingStrategy::kRandomAroundDeformableFixedDistance);
  DRAKE_DEMAND(reposition_params_.traj_type ==
               RepositioningTrajectoryType::kPiecewiseLinear);

  std::cout << "Initialized ElastoPlasticSC3Controller" << std::endl;
}

void ElastoPlasticSC3Controller::LoadTarget(
    const vector<Vector3d>& nodes, const std::optional<std::string>& mesh_file) {
  Eigen::Matrix3Xd node_targets(3, n_hex_nodes_);
  for (int i = 0; i < n_hex_nodes_; i++) node_targets.col(i) = nodes.at(i);
  target_box_lo_ = node_targets.rowwise().minCoeff();
  target_box_hi_ = node_targets.rowwise().maxCoeff();
  if (mesh_file.has_value()) {
    shape_target_.emplace(ShapeTarget::FromObjFile(*mesh_file));
    std::cout << "Target shape: mesh " << *mesh_file << " ("
              << shape_target_->triangles().size() << " triangles, box "
              << shape_target_->lo().transpose() << " to "
              << shape_target_->hi().transpose() << ")" << std::endl;
    if (!shape_target_->lo().isApprox(target_box_lo_, 1e-3) ||
        !shape_target_->hi().isApprox(target_box_hi_, 1e-3)) {
      std::cout << "  warning: the hex node targets span "
                << target_box_lo_.transpose() << " to "
                << target_box_hi_.transpose() << std::endl;
    }
  } else {
    shape_target_.emplace(node_targets);
  }
  if (elastoplastic_sc3_options_.full_shape_ranking_cost.value_or(false)) {
    shape_target_->PrepareParticleDistance();
    if (elastoplastic_sc3_options_.full_shape_centroid_weight.value_or(0) > 0) {
      target_centroid_ = shape_target_->VolumeCentroid().head(2);
    }
  }
}

void ElastoPlasticSC3Controller::FillTargetTopGrid() {
  if (!press_tool_floor_) return;
  target_top_grid_lo_ = shape_target_->lo().head(2) + Vector2d::Constant(1e-5);
  const Vector2d span = shape_target_->hi().head(2) - target_top_grid_lo_;
  target_top_grid_.resize(static_cast<int>(span(0) / kTopGrid) + 1,
                          static_cast<int>(span(1) / kTopGrid) + 1);
  for (int i = 0; i < target_top_grid_.rows(); i++) {
    for (int j = 0; j < target_top_grid_.cols(); j++) {
      target_top_grid_(i, j) =
          TargetTopZ(target_top_grid_lo_(0) + i * kTopGrid,
                     target_top_grid_lo_(1) + j * kTopGrid)
              .value_or(-std::numeric_limits<double>::infinity());
    }
  }
}

void ElastoPlasticSC3Controller::UsePhase(int phase) const {
  const Target& target = phases_.at(phase);
  phase_ = phase;
  target_box_lo_ = target.box_lo;
  target_box_hi_ = target.box_hi;
  shape_target_.emplace(target.shape);
  target_centroid_ = target.centroid;
  target_top_grid_lo_ = target.top_grid_lo;
  target_top_grid_ = target.top_grid;
}

drake::systems::EventStatus ElastoPlasticSC3Controller::ComputePlan(
    const Context<double>& context,
    DiscreteValues<double>* discrete_state) const {
  auto start = std::chrono::high_resolution_clock::now();

  // Evaluate input ports.
  const auto& radio_out =
      this->EvalInputValue<dairlib::lcmt_radio_out>(context, radio_port_);
  const BasicVector<double>& x_lcs_des =
      *this->template EvalVectorInput<BasicVector>(context, target_input_port_);
  const BasicVector<double>& x_lcs_final_des =
      *this->template EvalVectorInput<BasicVector>(context,
                                                   final_target_input_port_);
  const auto& elastoplastic_network_lcmt =
      this->EvalInputValue<dairlib::lcmt_elastoplastic_network>(
          context, elastoplastic_input_port_);
  const TimestampedVector<double>* lcs_x_curr =
      (TimestampedVector<double>*)this->EvalVectorInput(context,
                                                        lcs_state_input_port_);
  // Store the current LCS state.
  drake::VectorX<double> x_lcs_curr = lcs_x_curr->get_data();
  ee_position_curr_ = x_lcs_curr.segment(0, 3);

  // Use a predicted EE state, if desired.
  bool is_teleop = radio_out->channel[14];
  ResolvePredictedEEState(is_teleop, x_lcs_curr);

  discrete_state->get_mutable_value(plan_start_time_index_)[0] =
      lcs_x_curr->get_timestamp();

  // Check for workspace limit violations; if any, the controller stops.
  CheckForWorkspaceLimitViolations(lcs_x_curr);

  // T-091: the direction that the arm has turned the tool to since the last plan.
  if (turns()) {
    DRAKE_THROW_UNLESS(!hold_plans_for_one_loop_);
    if (!is_doing_c3_ && turn_times_.size() > 0) {
      const double t = lcs_x_curr->get_timestamp();
      const int n = turn_times_.size();
      int k = 0;
      while (k < n - 1 && turn_times_(k + 1) <= t) k++;
      yaw_curr_ = turn_yaws_(k);
      if (k < n - 1 && t > turn_times_(k)) {
        yaw_curr_ += (turn_yaws_(k + 1) - turn_yaws_(k)) * (t - turn_times_(k)) /
                     (turn_times_(k + 1) - turn_times_(k));
      }
    }
    turn_times_.resize(0);
  }

  // Update the node masses in the plant to reflect the current state of the
  // deformable network.
  SetNodeMasses(*elastoplastic_network_lcmt);

  // Compute the current deformable graph node position errors.
  // The 9th node p (T-006) is excluded: it is a different material point at
  // every step, so it has no fixed target.
  current_node_error_ =
      (x_lcs_curr.segment(3, 3 * n_hex_nodes_) -
       x_lcs_final_des.get_value().segment(3, 3 * n_hex_nodes_))
          .norm();

  // T-092: the next target.  The current plan was made for the last one, so
  // drop everything that would make the planner go on with it.
  if (!phases_.empty()) {
    const double t = lcs_x_curr->get_timestamp();
    const int phase = goal_params_.PhaseAt(t);
    if (phase != phase_) {
      UsePhase(phase);
      std::cout << "T-092: target " << phase << " from now on, t = " << t
                << std::endl;
      achieved_fixed_goal_ = false;
      press_latch_ = -1;
      press_latch_age_ = 0;
      cem_latch_.reset();
      ps_nominal_curr_.resize(0);
      ps_nominal_target_.resize(0);
      ResetProgressMetrics();
      ResetSampleBuffers();
    }
  }

  // Detect if the final target has changed, in which case return to caring only
  // about position until the switching threshold has been crossed again.
  // Exclude the EE goal from the comparison, since that always changes to be
  // above the current object location.
  if (!x_final_target_.segment(3, n_x_ - 3)
           .isApprox(x_lcs_final_des.value().segment(3, n_x_ - 3), 1e-5)) {
    std::cout << "Detected goal change!" << std::endl;
    x_final_target_ = x_lcs_final_des.value();
    detected_goal_changes_++;

    // Reset the sample buffers now that the costs have changed.
    ResetSampleBuffers();
  }

  // TODO @bibit:  does this need to be ElastoPlasticLCSFactoryOptions?
  // Build C3Options and LCSFactoryOptions.
  C3Options c3_options = elastoplastic_sc3_options_.GetC3Options();
  LCSFactoryOptions lcs_factory_options =
      elastoplastic_sc3_options_.GetLCSFactoryOptions();

  // Update the cost matrices:  Q_, R_, G_, and U_.
  UpdateCostMatrices(x_lcs_curr, x_lcs_des, c3_options);

  // Generate states, differing from the current state only by EE sample
  // locations.
  vector<bool> node_on_target;
  bool all_reached = true;
  for (int i = 0; i < n_hex_nodes_; i++) {
    double node_position_error = (x_lcs_curr.segment(3 + 3 * i, 3) -
                                  x_lcs_des.get_value().segment(3 + 3 * i, 3))
                                     .norm();
    node_on_target.push_back(
        (node_position_error < goal_params_.node_success_threshold));
    all_reached = all_reached && node_on_target[i];
  }

  // Used fixed samples if fixed goal and all objects on target.
  vector<VectorXd> candidate_states;
  if (achieved_fixed_goal_ ||
      (all_reached && goal_params_.goal_mode == GoalMode::kFixedGoal)) {
    achieved_fixed_goal_ = true;
    int num_samples = is_doing_c3_
                          ? sampling_params_.num_additional_samples_c3
                          : sampling_params_.num_additional_samples_repos;
    for (int i = 0; i < num_samples; i++) {
      candidate_states.push_back(x_lcs_curr);
      candidate_states[i].head(3) << 0.3, 0.4, 0.15;  // TODO: fixed EE end spot
    }
  }
  // Generate new samples according to sampling strategy.
  else {
    candidate_states = GenerateSampleStates(
        n_q_, n_v_, n_u_, x_lcs_curr, is_doing_c3_, sampling_params_,
        elastoplastic_sc3_options_, plant_, context_, plant_ad_, context_ad_,
        contact_pairs_, faces_, face_bins_, faces_per_object_,
        face_bins_per_object_, total_area_per_object_, node_on_target,
        unsuccessful_sample_buffer_, hex_contact_geometries_);
    if (elastoplastic_sc3_options_.surface_sample_fraction.value_or(0) > 0) {
      const auto& material_points =
          this->EvalInputValue<dairlib::lcmt_material_points>(
              context, material_points_input_port_);
      DRAKE_DEMAND(material_points->num_points > 0);
      ReplaceWithSurfaceSamples(MaterialPointsToMatrix(*material_points),
                                &candidate_states);
    }
  }

  // Add the previous best repositioning target to the candidate states at the
  // index 1 always. (Index 0 will become the current state.)
  if (!is_doing_c3_) {
    VectorXd repositioning_target_state = x_lcs_curr;
    repositioning_target_state.head(3) = prev_repositioning_target_;
    candidate_states.insert(candidate_states.begin(),
                            repositioning_target_state);
  }
  // Insert the current location at the beginning of the candidate states.
  candidate_states.insert(candidate_states.begin(), x_lcs_curr);
  int num_total_samples = candidate_states.size();
  if (elastoplastic_sc3_options_.samples_start_at_rest.value_or(false)) {
    for (int i = 1; i < num_total_samples; i++) {
      candidate_states[i].segment(n_q_, 3).setZero();
    }
  }

  if (turns()) RememberYaws(candidate_states);  // T-091

  // Update the set of sample locations under consideration.
  all_sample_locations_.clear();
  for (int i = 0; i < num_total_samples; i++) {
    all_sample_locations_.push_back(candidate_states[i].head(3));
  }
  // Make LCS objects for each sample.
  auto [internal_contact_pairs, yield_forces] =
      GetCurrentElastoPlasticProperties(*elastoplastic_network_lcmt);
  vector<vector<SortedPair<GeometryId>>> internal_contact_pairs_per_sample(
      num_total_samples, internal_contact_pairs);
  vector<vector<double>> yield_forces_per_sample(num_total_samples,
                                                 yield_forces);
  vector<double> ninth_vertex_masses;
  vector<Vector3d> ninth_vertex_targets;
  if (use_ninth_vertex_ || full_shape_ranking_cost_) {
    const auto& material_points =
        this->EvalInputValue<dairlib::lcmt_material_points>(
            context, material_points_input_port_);
    DRAKE_DEMAND(material_points->num_points > 0);
    particles_curr_ = MaterialPointsToMatrix(*material_points);
  }
  n_internal_pairs_ = rigid_support() ? 4 : internal_contact_pairs.size();
  if (particle_net_.has_value()) {
    particle_neighbors_ = particle_net_->Neighbors(particles_curr_);
  }
  // T-066: the cross-entropy method chooses the new samples and every
  // sample's stroke.
  const bool use_cem = elastoplastic_sc3_options_.cem_rounds.value_or(0) > 0 &&
                       !achieved_fixed_goal_;
  vector<vector<Stroke>> cem_strokes(num_total_samples);
  if (use_cem) {
    DRAKE_THROW_UNLESS(use_ninth_vertex_ &&
                       elastoplastic_sc3_options_.rank_by_predicted_improvement
                           .value_or(false));
    const auto cem_start = std::chrono::high_resolution_clock::now();
    const StrokeScorer score = [&](const vector<VectorXd>& all_states,
                                   const vector<Stroke>& all_strokes) {
      vector<double> gains(all_states.size(),
                           std::numeric_limits<double>::infinity());
      vector<VectorXd> states;
      vector<int> index;
      for (size_t j = 0; j < all_states.size(); j++) {
        if (all_states[j].size() == 0) continue;
        states.push_back(all_states[j]);
        index.push_back(j);
      }
      if (states.empty()) return gains;
      vector<vector<SortedPair<GeometryId>>> pairs(states.size(),
                                                   internal_contact_pairs);
      vector<vector<double>> yields(states.size(), yield_forces);
      vector<double> masses;
      vector<Vector3d> targets;
      AttachNinthVertexToSamples(particles_curr_, x_lcs_curr, &states, &pairs,
                                 &yields, &masses, &targets);
      const vector<LCS> systems =
          ElastoPlasticSC3Controller::CreateLCSObjectsForSamples(
              states, x_lcs_curr, pairs, yields, masses,
              elastoplastic_sc3_options_.ep_lcs_factory_options)
              .first;
      const C3::CostMatrices cost_mats(Q_, R_, G_, U_);
      const bool no_tracking = radio_out->channel[11];
#pragma omp parallel for num_threads(num_threads_to_use_) schedule(dynamic)
      for (size_t j = 0; j < states.size(); j++) {
        try {
          vector<VectorXd> x_des(N_ + 1, x_lcs_des.value());
          for (auto& x : x_des) x.segment(3 + 3 * n_hex_nodes_, 3) = targets[j];
          vector<VectorXd> x_hold(N_ + 1, states[j]);
          for (int k = 1; k <= N_; k++) x_hold[k].segment(n_q_, 3).setZero();
          const vector<VectorXd> u_hold(N_, VectorXd::Zero(n_u_));
          const auto cost = [&](const vector<VectorXd>& x,
                                const vector<VectorXd>& u) {
            return CalcCostFromPlan(progress_params_.cost_type, systems[j],
                                    systems[j], cost_mats, x_des, x, u,
                                    no_tracking, false)
                .first;
          };
          const auto [x_ref, u_ref] =
              StrokePlan(states[j], all_strokes[index[j]]);
          const double gain = cost(x_ref, u_ref) - cost(x_hold, u_hold);
          if (std::isfinite(gain)) gains[index[j]] = gain;
        } catch (const std::exception&) {
          // Leave this stroke at infinity: it is never chosen.
        }
      }
      return gains;
    };
    const int first_new = is_doing_c3_ ? 1 : 2;
    for (int i = 0; i < std::min(first_new, num_total_samples); i++) {
      for (const auto& [state, stroke] :
           CemSearch(candidate_states[i], true, 1, score)) {
        cem_strokes[i].push_back(stroke);
      }
    }
    VectorXd x_new = x_lcs_curr;
    x_new.segment(n_q_, 3).setZero();
    const auto found =
        CemSearch(x_new, false, num_total_samples - first_new, score);
    // Samples that the search does not fill keep their drawn location and get
    // no stroke, so they hold.
    for (size_t j = 0; j < found.size(); j++) {
      candidate_states[first_new + j].head(3) = found[j].first.head(3);
      cem_strokes[first_new + j].push_back(found[j].second);
    }
    for (int i = 0; i < num_total_samples; i++) {
      all_sample_locations_[i] = candidate_states[i].head(3);
    }
    if (t039_diag_) {
      std::cout << "T-066: search took "
                << std::chrono::duration<double, std::milli>(
                       std::chrono::high_resolution_clock::now() - cem_start)
                       .count()
                << " ms, " << found.size() << " strokes" << std::endl;
    }
  }
  // T-083: predictive sampling around each location's nominal stroke.
  const bool use_ps = elastoplastic_sc3_options_.ps_samples.value_or(0) > 0 &&
                      !achieved_fixed_goal_;
  if (use_ps) {
    for (int i = 0; i < num_total_samples; i++) {
      Stroke nominal;  // empty: hold still
      if (i == SampleIndex::kCurrentLocation) {
        nominal = is_doing_c3_ ? ps_nominal_curr_ : ps_nominal_target_;
      } else if (!is_doing_c3_ && i == SampleIndex::kCurrentReposTarget) {
        nominal = ps_nominal_target_;
      }
      cem_strokes[i] = PredictiveSamples(candidate_states[i], nominal);
    }
  }
  const bool own_strokes = use_cem || use_ps;  // not the catalogue
  if (use_ninth_vertex_) {
    AttachNinthVertexToSamples(
        particles_curr_, x_lcs_curr,
        &candidate_states, &internal_contact_pairs_per_sample,
        &yield_forces_per_sample, &ninth_vertex_masses, &ninth_vertex_targets);
  }
  // T-109: the mass matrix, with the mass of p left open (it differs per sample).
  MatrixXd M_nodes;
  if (rigid_support()) {
    M_nodes.resize(n_v_, n_v_);
    plant_.CalcMassMatrix(*context_, &M_nodes);
  }
  const auto lcs_start = std::chrono::high_resolution_clock::now();
  auto lcs_pair = ElastoPlasticSC3Controller::CreateLCSObjectsForSamples(
      candidate_states, x_lcs_curr, internal_contact_pairs_per_sample,
      yield_forces_per_sample, ninth_vertex_masses,
      elastoplastic_sc3_options_.ep_lcs_factory_options);
  vector<LCS> lcs_candidates = lcs_pair.first;
  vector<LCS> lcs_candidates_for_cost = lcs_pair.second;

  // Prepare variables that will get used or filled in by parallelization.
  all_sample_costs_ = vector<double>(num_total_samples, -1);
  all_sample_dynamically_feasible_plans_ = vector<vector<VectorXd>>(
      num_total_samples, vector<VectorXd>(N_ + 1, VectorXd::Zero(n_x_)));
  vector<std::shared_ptr<C3>> c3_objects(num_total_samples, nullptr);
  bool force_tracking_disabled = radio_out->channel[11];
  C3CostComputationType cost_type = progress_params_.cost_type;

  // Parallelize over computing C3 costs for each sample.
  auto c3_start = std::chrono::high_resolution_clock::now();
  // An exception must not escape the OpenMP region (that calls
  // std::terminate, which killed runs in E-031 and E-035).  Catch it per
  // sample, record it, and handle it after the loop.
  vector<std::string> sample_errors(num_total_samples);
  vector<char> press_won(num_total_samples, 0);  // T-032
  vector<int> press_choice(num_total_samples, -1);
  const bool rank_by_improvement =
      elastoplastic_sc3_options_.rank_by_predicted_improvement.value_or(false);
  const bool need_hold_costs = rank_by_improvement || plan_holds_margin_ >= 0;
  if (elastoplastic_sc3_options_.ablate_c3_plan.value_or(false) &&
      !need_hold_costs) {
    throw std::runtime_error(
        "ablate_c3_plan needs improvement ranking or "
        "reposition_when_plan_holds, which compute the hold plans");
  }
  vector<double> hold_costs(num_total_samples, 0.0);
  // T-032 commit: the latched press, replanned at the current location.
  const int latch =
      (press_commit_ && is_doing_c3_ && !print_strokes_ && !use_ps)
          ? press_latch_
          : -1;
  bool latch_done = false;
  // T-082: thread time per part of the loop, printed with DEFORM_T039_DIAG.
  std::array<std::atomic<long>, 3> part_us{};
#pragma omp parallel for num_threads(num_threads_to_use_) schedule(dynamic)
  for (int i = 0; i < num_total_samples; i++) {
   try {
    const UseTool use_tool(SampleTool(i));  // T-091
    auto lap = std::chrono::steady_clock::now();
    const auto add_time = [&](int part) {
      const auto now = std::chrono::steady_clock::now();
      part_us[part] +=
          std::chrono::duration_cast<std::chrono::microseconds>(now - lap)
              .count();
      lap = now;
    };
    bool print_cost_breakdown =
        radio_out->channel[7] && (i == SampleIndex::kCurrentLocation);

    // Get the candidate state and its LCS representation.
    VectorXd test_state = candidate_states.at(i);
    LCS test_system = lcs_candidates.at(i);

    // Set up C3 with proper projection type and post-solve cost matrices.
    std::shared_ptr<C3> test_c3_object;
    // The goal of C3 with p's goal at a fraction of the way from p (T-082).
    const auto desired_states = [&](double fraction) {
      vector<VectorXd> x_des(N_ + 1, x_lcs_des.value());
      if (!use_ninth_vertex_) return x_des;
      const Vector3d p = test_state.segment(3 + 3 * n_hex_nodes_, 3);
      const Vector3d goal =
          fraction == 1 ? ninth_vertex_targets.at(i)
                        : Vector3d(p + fraction *
                                           (ninth_vertex_targets.at(i) - p));
      for (auto& x : x_des) {
        x.segment(3 + 3 * n_hex_nodes_, 3) = goal;
        if (elastoplastic_sc3_options_.ee_target_touches_target.value_or(
                false)) {
          const Vector3d out = test_state.head(3) - goal;
          x.head(3) = goal + ee_radius_ * out / std::max(out.norm(), 1e-6);
        }
      }
      return x_des;
    };
    const vector<double> goal_fractions =
        elastoplastic_sc3_options_.c3_goal_fractions.value_or(
            vector<double>{1.0});
    DRAKE_THROW_UNLESS(!goal_fractions.empty());
    const vector<VectorXd> x_desired = desired_states(goal_fractions.front());

    C3::CostMatrices c3_costmat(Q_, R_, G_, U_);
    if (use_ninth_vertex_ &&
        elastoplastic_sc3_options_.ninth_vertex_cost_scale.has_value()) {
      for (MatrixXd& Q : c3_costmat.Q) {  // T-078
        Q.block(3 + 3 * n_hex_nodes_, 3 + 3 * n_hex_nodes_, 3, 3) *=
            *elastoplastic_sc3_options_.ninth_vertex_cost_scale;
      }
    }
    if (elastoplastic_sc3_options_.projection_type == "MIQP") {
      test_c3_object = std::make_shared<C3MIQP>(test_system, c3_costmat,
                                                x_desired, c3_options);
    } else if (elastoplastic_sc3_options_.projection_type == "QP") {
      test_c3_object = std::make_shared<C3QP>(test_system, c3_costmat,
                                                x_desired, c3_options);
    } else if (elastoplastic_sc3_options_.projection_type == "C3+") {
      auto c3_plus = std::make_shared<C3Plus>(test_system, c3_costmat,
                                              x_desired, c3_options);
      c3_plus->set_use_riccati_qp(
          elastoplastic_sc3_options_.c3_riccati_qp.value_or(false));
      test_c3_object = c3_plus;
    }  // Unknown projection types are rejected in the initialization.

    // T-109: C3 in the states of the rigid body.  The full-size object keeps the
    // constraints' and plans' usual form; the reduced one solves.
    std::optional<ReducedStateLCS> reduced;
    std::unique_ptr<C3Plus> reduced_c3;
    if (rigid_support()) {
      DRAKE_THROW_UNLESS(elastoplastic_sc3_options_.projection_type == "C3+");
      MatrixXd M = M_nodes;
      M.bottomRightCorner(3, 3) =
          ninth_vertex_masses.at(i) * Eigen::Matrix3d::Identity();
      reduced.emplace(
          test_system, M,
          RigidSupportBasis(test_state.head(n_q_), 1, n_hex_nodes_),
          test_state.head(n_q_));
      const double scale =
          test_system.A()[0].norm() / test_system.D()[0].norm() *
          reduced_model_params_.rigid_support_force_scale.value_or(1);
      const LCS& r = reduced->lcs;
      vector<MatrixXd> D = r.D(), E = r.E(), H = r.H();
      vector<VectorXd> c = r.c();
      for (int k = 0; k < N_; k++) {
        D[k] *= scale;
        E[k] /= scale;
        H[k] /= scale;
        c[k] /= scale;
      }
      const int n_y = r.num_states();
      const auto without_states = [&](const vector<MatrixXd>& weights) {
        vector<MatrixXd> out;
        for (const MatrixXd& W : weights) {
          const int n = W.rows() - n_x_;
          out.push_back(MatrixXd::Zero(n_y + n, n_y + n));
          out.back().bottomRightCorner(n, n) = W.bottomRightCorner(n, n);
        }
        return out;
      };
      vector<MatrixXd> Q_y;
      for (const MatrixXd& Q : c3_costmat.Q) {
        Q_y.push_back(reduced->ReduceCost(Q));
      }
      C3Options reduced_options = c3_options;
      reduced_options.scale_lcs = false;  // done above
      reduced_c3 = std::make_unique<C3Plus>(
          LCS(r.A(), r.B(), D, r.d(), E, r.F(), H, c, r.dt()),
          C3::CostMatrices(Q_y, c3_costmat.R, without_states(c3_costmat.G),
                           without_states(c3_costmat.U)),
          vector<VectorXd>(N_ + 1, VectorXd::Zero(n_y)), reduced_options);
      reduced_c3->set_use_riccati_qp(
          elastoplastic_sc3_options_.c3_riccati_qp.value_or(false));
    }
    const auto add_constraint = [&](const RowVectorXd& A, double lower,
                                    double upper,
                                    c3::ConstraintVariable variable) {
      if (!reduced.has_value()) {
        test_c3_object->AddLinearConstraint(A, lower, upper, variable);
      } else if (variable == c3::ConstraintVariable::STATE) {
        const double offset = A.dot(reduced->x_bar);
        reduced_c3->AddLinearConstraint(RowVectorXd(A * reduced->T),
                                        lower - offset, upper - offset,
                                        variable);
      } else {
        reduced_c3->AddLinearConstraint(A, lower, upper, variable);
      }
    };
    // The last state of the plan, which the full-size object does not hold.
    VectorXd x_last;
    const auto solve_c3 = [&]() {
      if (!reduced.has_value()) {
        test_c3_object->Solve(test_state);
        return;
      }
      const vector<VectorXd> x_des = test_c3_object->GetDesiredState();
      vector<VectorXd> y_des;
      for (int k = 0; k <= N_; k++) {
        y_des.push_back(k > 0 && x_des[k] == x_des[k - 1] &&
                                c3_costmat.Q[k] == c3_costmat.Q[k - 1]
                            ? y_des.back()
                            : reduced->ReduceTarget(c3_costmat.Q[k], x_des[k]));
      }
      reduced_c3->UpdateTarget(y_des);
      reduced_c3->Solve(reduced->Reduce(test_state));
      vector<VectorXd> x, u = reduced_c3->GetInputSolution();
      for (const VectorXd& y : reduced_c3->GetStateSolution()) {
        x.push_back(reduced->Lift(y));
      }
      const LCS& s = reduced_c3->GetLCS();
      x_last = reduced->Lift(s.A().back() * reduced_c3->GetStateSolution().back() +
                             s.B().back() * u.back() +
                             s.D().back() * reduced_c3->GetForceSolution().back() +
                             s.d().back());
      test_c3_object->OverrideSolution(x, u);
    };
    const auto cost_of_c3 = [&](bool print) {
      if (!reduced.has_value()) {
        return CalcCost(cost_type, lcs_candidates_for_cost.at(i), c3_costmat,
                        test_c3_object, force_tracking_disabled, print);
      }
      vector<VectorXd> x = test_c3_object->GetStateSolution();
      x.resize(N_);
      x.push_back(x_last);
      return CalcCostFromPlan(cost_type, test_system,
                              lcs_candidates_for_cost.at(i), c3_costmat,
                              test_c3_object->GetDesiredState(), x,
                              test_c3_object->GetInputSolution(),
                              force_tracking_disabled, print);
    };

    if (!elastoplastic_sc3_options_.include_walls) {
      // Set actor bounds.
      for (int i = 0; i < elastoplastic_sc3_options_.workspace_limits.size();
           ++i) {
        RowVectorXd A = VectorXd::Zero(n_x_);
        A.segment(0, 3) =
            elastoplastic_sc3_options_.workspace_limits[i].segment(0, 3);
        add_constraint(
            A,
            elastoplastic_sc3_options_.workspace_limits[i][3] -
                elastoplastic_sc3_options_.workspace_margins,
            elastoplastic_sc3_options_.workspace_limits[i][4] +
                elastoplastic_sc3_options_.workspace_margins,
            c3::ConstraintVariable::STATE);
      }
      // Set object bounds
      for (int i = 0; i < elastoplastic_sc3_options_.workspace_limits.size();
           ++i) {
        for (int j = 0; j < controller_params_.num_objects; j++) {
          RowVectorXd A = VectorXd::Zero(n_x_);
          A.segment(7 + 7 * j, 3) =
              elastoplastic_sc3_options_.workspace_limits[i].segment(0, 3);
          add_constraint(
              A,
              elastoplastic_sc3_options_.workspace_limits[i][3] -
                  elastoplastic_sc3_options_.workspace_margins,
              elastoplastic_sc3_options_.workspace_limits[i][4] +
                  elastoplastic_sc3_options_.workspace_margins,
              c3::ConstraintVariable::STATE);
        }
      }
    }

    // Add constraint on end-effector velocities
    for (int i : vector<int>({0, 1, 2})) {
      RowVectorXd A = VectorXd::Zero(n_x_);
      A(n_q_ + i) = 1.0;
      add_constraint(
          A, elastoplastic_sc3_options_.ee_velocity_limits[0],
          elastoplastic_sc3_options_.ee_velocity_limits[1],
          c3::ConstraintVariable::STATE);
    }

    // Add input constraints.
    for (int i : vector<int>({0, 1})) {
      RowVectorXd A = VectorXd::Zero(n_u_);
      A(i) = 1.0;
      add_constraint(
          A, elastoplastic_sc3_options_.u_horizontal_limits[0],
          elastoplastic_sc3_options_.u_horizontal_limits[1],
          c3::ConstraintVariable::INPUT);
    }
    for (int i : vector<int>({2})) {
      RowVectorXd A = VectorXd::Zero(n_u_);
      A(i) = 1.0;
      const bool at_table =
          elastoplastic_sc3_options_.no_downward_force_at_table.value_or(
              false) &&
          shape_target_.has_value() &&
          test_state(2) < shape_target_->lo()(2) + ee_radius_ + 0.005;
      add_constraint(
          A,
          at_table ? 0.0 : elastoplastic_sc3_options_.u_vertical_limits[0],
          elastoplastic_sc3_options_.u_vertical_limits[1],
          c3::ConstraintVariable::INPUT);
    }

    // Solve C3, store resulting object and cost.
    test_c3_object->SetSolverOptions(solver_options_);
    if (elastoplastic_sc3_options_.ablate_c3_plan.value_or(false)) {
      // T-046: no solve needed, the hold plan below replaces the solution.
      test_c3_object->OverrideSolution(
          vector<VectorXd>(N_, test_state),
          vector<VectorXd>(N_, VectorXd::Zero(n_u_)));
    } else {
      add_time(0);
      solve_c3();
      add_time(1);
    }

    // T-048: recent contact modes on the planning LCS and on the cost LCS.
    // Kept per sample, so that plans do not depend on thread scheduling.
    vector<vector<int>> plan_modes, cost_modes;
    const bool guess_modes =
        elastoplastic_sc3_options_.rollout_guesses_contact_mode.value_or(false);
    vector<vector<int>>* plan_guesses = guess_modes ? &plan_modes : nullptr;
    vector<vector<int>>* cost_guesses = guess_modes ? &cost_modes : nullptr;

    double c3_cost = 0;
    const bool ablate_c3 =
        elastoplastic_sc3_options_.ablate_c3_plan.value_or(false);
    if (!ablate_c3) {
      std::tie(c3_cost, all_sample_dynamically_feasible_plans_.at(i)) =
          cost_of_c3(print_cost_breakdown || verbose_);
      // T-082: more goals for C3 at this location; keep the best plan.
      if (goal_fractions.size() > 1) {
        vector<VectorXd> best_x_c3 = test_c3_object->GetStateSolution();
        vector<VectorXd> best_u_c3 = test_c3_object->GetInputSolution();
        for (size_t g = 1; g < goal_fractions.size(); g++) {
          test_c3_object->UpdateTarget(desired_states(goal_fractions[g]));
          add_time(2);
          solve_c3();
          add_time(1);
          const auto [cost_g, XX_g] = cost_of_c3(false);
          if (cost_g < c3_cost) {
            c3_cost = cost_g;
            all_sample_dynamically_feasible_plans_.at(i) = XX_g;
            best_x_c3 = test_c3_object->GetStateSolution();
            best_u_c3 = test_c3_object->GetInputSolution();
          }
        }
        test_c3_object->OverrideSolution(best_x_c3, best_u_c3);
      }
      add_time(2);
    }
    if (need_hold_costs) {
      // Holding still at the sample: the EE reference stays at x0.
      vector<VectorXd> x_hold(N_ + 1, test_state);
      for (int k = 1; k <= N_; k++) x_hold[k].segment(n_q_, 3).setZero();
      const vector<VectorXd> u_hold(N_, VectorXd::Zero(n_u_));
      auto [hold_cost, XX_hold] = CalcCostFromPlan(
          cost_type, test_system, lcs_candidates_for_cost.at(i), c3_costmat,
          x_desired, x_hold, u_hold, force_tracking_disabled, false,
          cost_guesses);
      if (particle_net_.has_value()) {
        hold_cost = LearnedCost({}, {}, c3_costmat.Q.back()(3, 3));
      }
      hold_costs[i] = hold_cost;
      if (t039_diag_) {
        const VectorXd moved = XX_hold.back() - XX_hold.front();
#pragma omp critical
        std::cout << "T-061 hold: sample " << i << " cost " << hold_cost
                  << " |A| / |D| "
                  << test_system.A()[0].norm() / test_system.D()[0].norm()
                  << " ee " << test_state.head(3).transpose() << " ee moved [mm] "
                  << 1e3 * moved.head(3).transpose() << " nodes moved [mm] "
                  << 1e3 * moved.segment(3, 3 * n_hex_nodes_).cwiseAbs().maxCoeff()
                  << " p moved [mm] "
                  << 1e3 * moved.segment(3 + 3 * n_hex_nodes_, 3).transpose()
                  << " p-ee [mm] "
                  << 1e3 * (test_state.segment(3 + 3 * n_hex_nodes_, 3) -
                            test_state.head(3)).norm()
                  << " v_ee " << test_state.segment(n_q_, 3).norm()
                  << " shape "
                  << (shape_ranking_cost_scale_ > 0
                          ? ShapeRankingCost(XX_hold, c3_costmat.Q)
                          : -1.0)
                  << std::endl;
      }
      // T-046 ablation: holding still takes the place of the C3 plan.
      if (ablate_c3) {
        test_c3_object->OverrideSolution(x_hold, u_hold);
        c3_cost = hold_cost;
        all_sample_dynamically_feasible_plans_.at(i) = XX_hold;
      }
    }

    // T-062: C3, started in the contact mode of a primitive.  Returns true and
    // updates the cost and rollout if C3's plan is better; the C3 object then
    // holds that plan, otherwise the primitive.
    const auto refine = [&](const vector<VectorXd>& x_ref,
                            const vector<VectorXd>& u_ref, double* cost,
                            vector<VectorXd>* XX) {
      if (!elastoplastic_sc3_options_.c3_refines_primitive.has_value()) {
        return false;
      }
      const LCS lcs =
          reduced_model_params_.ninth_vertex_contact_pressure.value_or(0) > 0
              ? WithDentYield(test_system, x_ref)
              : test_system;
      auto config = c3::LCSSimulateConfig();
      config.regularized = true;
      config.min_exp = -8;
      config.fast_lemke =
          elastoplastic_sc3_options_.rollout_fast_lemke.value_or(false);
      const auto [x_sim, u_sim, force_sim] =
          TrajectoryEvaluator::SimulatePDControlWithLCSAndForces(
              x_ref, u_ref, Kp_for_cost_, Kd_for_cost_, lcs,
              !force_tracking_disabled, config);
      vector<VectorXd> delta;
      for (int k = 0; k < N_; k++) {
        const VectorXd gap = lcs.E()[k] * x_sim[k] + lcs.F()[k] * force_sim[k] +
                             lcs.H()[k] * u_sim[k] + lcs.c()[k];
        delta.emplace_back(test_c3_object->GetZSize());
        DRAKE_THROW_UNLESS(delta[k].size() ==
                           n_x_ + n_u_ + 2 * force_sim[k].size());
        delta[k] << x_sim[k], force_sim[k], u_sim[k], gap;
      }
      C3::CostMatrices cost_mats = c3_costmat;
      for (MatrixXd& Q : cost_mats.Q) Q.topLeftCorner(3, 3).setZero();
      for (MatrixXd& G : cost_mats.G) {
        G *= *elastoplastic_sc3_options_.c3_refines_primitive;
      }
      test_c3_object->UpdateLCS(lcs);
      test_c3_object->UpdateCostMatrices(cost_mats);
      test_c3_object->SetInitialDelta(delta);
      const auto refine_start = std::chrono::high_resolution_clock::now();
      test_c3_object->Solve(test_state);
      const std::chrono::duration<double> solve_duration =
          std::chrono::high_resolution_clock::now() - refine_start;
      auto [refined_cost, refined_XX] =
          CalcCost(cost_type, lcs_candidates_for_cost.at(i), c3_costmat,
                   test_c3_object, force_tracking_disabled, false);
      test_c3_object->UpdateLCS(test_system);
      test_c3_object->UpdateCostMatrices(c3_costmat);
      const bool better = refined_cost < *cost;
      if (t039_diag_) {
#pragma omp critical
        std::cout << "T-062 refine: sample " << i << " hold " << hold_costs[i]
                  << " primitive " << *cost << " C3 " << refined_cost
                  << " time " << solve_duration.count() << std::endl;
      }
      if (better) {
        *cost = refined_cost;
        *XX = refined_XX;
      } else {
        test_c3_object->OverrideSolution(x_ref, u_ref);
      }
      return better;
    };

    // T-032: screen the press plans with the same rollout and cost on the
    // planning LCS (N steps), score the best one on the cost LCS as the C3
    // plan was, and keep it if it is cheaper by a margin (ties happen when
    // the EE is off the dough: both plans then leave the object as it is).
    if (latch >= 0 && i == SampleIndex::kCurrentLocation) {
      auto [x_ref, u_ref] = use_cem && cem_latch_.has_value()
                                ? StrokePlan(test_state, *cem_latch_)
                                : CandidatePlan(test_state, latch);
      const char kind = use_cem ? 1 : candidate_is_push_[latch];
      const bool is_push = kind;
      const bool at_floor =
          x_ref.empty() ||
          (!is_push && x_ref.back()(2) >= test_state(2) - kPressFloorTolerance);
      const int max_age = is_push ? kMaxPushLatchPlans : kMaxPressLatchPlans;
      double cost_l = 0;
      vector<VectorXd> XX_l;
      if (!at_floor && press_latch_age_ < max_age) {
        std::tie(cost_l, XX_l) = CalcCostFromPlan(
            cost_type, test_system, lcs_candidates_for_cost.at(i), c3_costmat,
            x_desired, x_ref, u_ref, force_tracking_disabled, false,
            cost_guesses);
        if (particle_net_.has_value()) {
          cost_l = LearnedCost(x_ref, u_ref, c3_costmat.Q.back()(3, 3));
        }
      }
      // T-040: a push also ends once it predicts no improvement over holding.
      const bool push_holds =
          is_push && kind != kPushToTarget &&
          need_hold_costs && !XX_l.empty() &&
          cost_l > hold_costs[i] - press_win_margin_ * std::abs(hold_costs[i]);
      if (at_floor || press_latch_age_ >= max_age || push_holds) {
        latch_done = true;
      } else {
        test_c3_object->OverrideSolution(x_ref, u_ref);
        refine(x_ref, u_ref, &cost_l, &XX_l);
        all_sample_dynamically_feasible_plans_.at(i) = XX_l;
        c3_cost = cost_l;
        press_won[i] = true;
        press_choice[i] = latch;
      }
    } else if (!press_candidates_.empty()) {
      double best_screen = std::numeric_limits<double>::infinity();
      int best_press = -1;
      vector<VectorXd> best_x, best_u;
      int num_scored = 0;
      double hold_screen = 0;  // holding still, on the planning LCS as strokes
      if (print_strokes_) {
        vector<VectorXd> x_hold(N_ + 1, test_state);
        for (int k = 1; k <= N_; k++) x_hold[k].segment(n_q_, 3).setZero();
        hold_screen =
            CalcCostFromPlan(cost_type, test_system, test_system, c3_costmat,
                             x_desired, x_hold,
                             vector<VectorXd>(N_, VectorXd::Zero(n_u_)),
                             force_tracking_disabled, false, plan_guesses)
                .first;
      }
      const size_t num_candidates =
          own_strokes ? cem_strokes[i].size() : press_candidates_.size();
      for (size_t k = 0; k < num_candidates; k++) {
        auto [x_ref, u_ref] = own_strokes ? StrokePlan(test_state, cem_strokes[i][k])
                                      : CandidatePlan(test_state, k);
        if (x_ref.empty()) continue;
        num_scored++;
        const double cost_k =
            particle_net_.has_value()
                ? LearnedCost(x_ref, u_ref, c3_costmat.Q.back()(3, 3))
                :
            CalcCostFromPlan(cost_type, test_system, test_system, c3_costmat,
                             x_desired, x_ref, u_ref, force_tracking_disabled,
                             false, plan_guesses)
                .first;
        if (print_strokes_) {
          std::ostringstream line;
          line.precision(9);
          line << "STROKE " << i << " " << k << " " << hold_screen << " "
               << cost_k;
          for (int j = 0; j <= N_; j++) {
            line << " " << x_ref[j].head(3).transpose() << " "
                 << x_ref[j].segment(n_q_, 3).transpose();
          }
          for (int j = 0; j < N_; j++) line << " " << u_ref[j].transpose();
          line << " " << test_state.segment(n_q_, 3).transpose() << "\n";
#pragma omp critical
          std::cout << line.str() << std::flush;
        }
        if (cost_k < best_screen) {
          best_screen = cost_k;
          best_press = k;
          best_x = x_ref;
          best_u = u_ref;
        }
      }
      double best_press_cost = std::numeric_limits<double>::infinity();
      vector<VectorXd> best_XX;
      if (best_press >= 0) {
        std::tie(best_press_cost, best_XX) = CalcCostFromPlan(
            cost_type, test_system, lcs_candidates_for_cost.at(i), c3_costmat,
            x_desired, best_x, best_u, force_tracking_disabled, false,
            cost_guesses);
        if (particle_net_.has_value()) best_press_cost = best_screen;
      }
      if (t039_diag_) {
        // Size of the planning problem: every applicable stroke is screened on
        // the planning LCS, the best one is simulated on the finer cost LCS.
#pragma omp critical
        std::cout << "T-070 size: sample " << i << " strokes " << num_scored
                  << " screening " << test_system.N() << " steps of "
                  << test_system.num_lambdas() << " variables, final "
                  << lcs_candidates_for_cost.at(i).N() << " steps of "
                  << lcs_candidates_for_cost.at(i).num_lambdas() << std::endl;
      }
      if (t039_diag_ && i == SampleIndex::kCurrentLocation) {
        // T-039 diagnostic: why a press wins or not at the current location.
        const std::optional<double> top = TargetTopZ(test_state(0), test_state(1));
#pragma omp critical
        std::cout << "T-039: " << (is_doing_c3_ ? "C3" : "repos")
                  << " ee_meas " << ee_position_curr_.transpose()
                  << " x0 " << test_state.head(3).transpose() << " top "
                  << (top ? *top : -1.0) << " floor "
                  << PressFloorZ(test_state(0), test_state(1)).value_or(-1.0)
                  << " press "
                  << (best_press >= 0 ? best_press_cost : -1.0) << " c3 "
                  << c3_cost << " hold " << hold_costs[i] << std::endl;
      }
      if (t039_diag_ && !ablate_c3) {
#pragma omp critical
        {  // T-082: C3's own plan: what it wants and the goal it has.
          const auto x_c3 = test_c3_object->GetStateSolution();
          const auto u_c3 = test_c3_object->GetInputSolution();
          const auto l_c3 = test_c3_object->GetForceSolution();
          const int p0 = 3 + 3 * n_hex_nodes_;
          std::cout << "T-082 plan: sample " << i << " ee "
                    << test_state.head(3).transpose() << " p "
                    << test_state.segment(p0, 3).transpose() << " p goal "
                    << x_desired[0].segment(p0, 3).transpose() << " ee goal "
                    << x_desired[0].head(3).transpose() << " | ee end - ee "
                    << (x_c3.back() - test_state).head(3).transpose()
                    << " p end - p "
                    << (x_c3.back() - test_state).segment(p0, 3).transpose()
                    << " | u0 " << u_c3.front().transpose() << " u end "
                    << u_c3.back().transpose() << " | lambda0 max "
                    << l_c3.front().maxCoeff() << std::endl;
        }
      }
      if (t039_diag_) {
#pragma omp critical
        {
          std::cout << "T-057 diag: sample " << i << " ee "
                    << test_state.head(3).transpose() << " hold "
                    << hold_costs[i] << " base " << c3_cost << " best "
                    << best_press << " screen " << best_screen << " cost "
                    << best_press_cost;
          if (best_press >= 0) {
            std::cout << " force " << best_u.front().transpose()
                      << " ref end " << best_x.back().head(3).transpose()
                      << " rollout end "
                      << best_XX.back().head(3).transpose();
            if (full_shape_ranking_cost_) {
              // T^2 [mm^2] per knot, with and without the node motion.
              Eigen::Matrix3Xd n0(3, n_hex_nodes_), nt(3, n_hex_nodes_);
              Eigen::Matrix3Xd path(3, best_XX.size());
              std::ostringstream with, without;
              double max_motion = 0;
              for (size_t t = 0; t < best_XX.size(); t++) {
                for (int j = 0; j < n_hex_nodes_; j++) {
                  nt.col(j) = best_XX[t].segment(3 + 3 * j, 3);
                }
                if (t == 0) n0 = nt;
                max_motion = (nt - n0).colwise().norm().maxCoeff();
                path.col(t) = best_XX[t].head(3);
                for (int skin = 0; skin < 2; skin++) {
                  (skin ? with : without)
                      << " "
                      << 1e6 * PredictedShapeError(n0, skin ? nt : n0,
                                                   path.leftCols(t + 1));
                }
              }
              std::cout << " | T2 with nodes" << with.str() << " | without"
                        << without.str() << " | node motion "
                        << 1e3 * max_motion << " mm";
            }
          }
          std::cout << std::endl;
        }
      }
      if (best_press >= 0 &&
          best_press_cost < c3_cost - press_win_margin_ * std::abs(c3_cost)) {
        test_c3_object->OverrideSolution(best_x, best_u);
        refine(best_x, best_u, &best_press_cost, &best_XX);
        all_sample_dynamically_feasible_plans_.at(i) = best_XX;
#pragma omp critical
        if (i == SampleIndex::kCurrentLocation && own_strokes) {
          std::cout << "T-066: stroke "
                    << 1e3 * cem_strokes[i][best_press].head(
                                 cem_strokes[i][best_press].size() - 1)
                                 .transpose()
                    << " mm, "
                    << cem_strokes[i][best_press].tail(1)(0)
                    << " N at the current location: " << best_press_cost
                    << " vs " << c3_cost << std::endl;
        } else if (i == SampleIndex::kCurrentLocation) {
          std::cout << "T-032: "
                    << (candidate_is_push_[best_press] == kPushToTarget
                            ? "target push"
                        : candidate_is_push_[best_press] == kDrag
                            ? "drag"
                        : candidate_is_push_[best_press] == 2
                            ? "goal push"
                            : candidate_is_push_[best_press] ? "push" : "press")
                    << " plan (" << press_candidates_[best_press].first
                    << " N, " << 1e3 * press_candidates_[best_press].second
                    << " mm) beats C3 at the current location: "
                    << best_press_cost << " vs " << c3_cost << std::endl;
        }
        c3_cost = best_press_cost;
        press_won[i] = true;
        press_choice[i] = best_press;
      }
    }

#pragma omp critical
    {
      c3_objects.at(i) = test_c3_object;
    }
    // Add travel cost (just looking at xy displacement, not also z).
    double xy_travel_distance =
        (test_state.head(2) - x_lcs_curr.head(2)).norm();
    all_sample_costs_[i] =
        c3_cost + progress_params_.travel_cost_per_meter * xy_travel_distance;

    // Add additional costs based on repositioning progress.
    if ((i == SampleIndex::kCurrentReposTarget) && finished_reposition_flag_) {
      all_sample_costs_[i] += progress_params_.finished_reposition_cost;
      finished_reposition_flag_ = false;
    }
   } catch (const std::exception& e) {
    sample_errors[i] = e.what();
   } catch (...) {
    sample_errors[i] = "unknown exception";
   }
  }
  // A failed sample other than the current location gets infinite cost so it
  // is never chosen; a failed current-location sample cannot be recovered.
  for (int i = 0; i < num_total_samples; i++) {
    if (sample_errors[i].empty()) continue;
    std::cerr << "[ElastoPlasticSamplingC3] sample " << i
              << " failed: " << sample_errors[i] << std::endl;
    if (i == SampleIndex::kCurrentLocation) {
      throw std::runtime_error("current-location sample failed: " +
                               sample_errors[i]);
    }
    all_sample_costs_[i] = std::numeric_limits<double>::infinity();
  }
  const double current_plan_cost =
      all_sample_costs_[SampleIndex::kCurrentLocation];
  if (turns() && IsTurning()) {  // T-091: no contact plan during a turn
    all_sample_costs_[SampleIndex::kCurrentLocation] =
        std::numeric_limits<double>::infinity();
  }
  if (rank_by_improvement) {
    const double ref = hold_costs[SampleIndex::kCurrentLocation];
    for (int i = 0; i < num_total_samples; i++) {
      if (std::isfinite(all_sample_costs_[i])) {
        all_sample_costs_[i] += ref - hold_costs[i];
      }
    }
  }
  auto c3_end = std::chrono::high_resolution_clock::now();
  std::chrono::duration<double, std::milli> duration_ms = c3_end - c3_start;
  {  // Where a plan's time goes, averaged over 20 plans.
    static double lcs_ms = 0, loop_ms = 0;
    static int count = 0;
    lcs_ms += std::chrono::duration<double, std::milli>(c3_start - lcs_start)
                  .count();
    loop_ms += duration_ms.count();
    if (++count == 20 || t039_diag_) {
      std::cout << "timing: " << num_total_samples << " samples, LCS build "
                << lcs_ms / count << " ms, plans and costs " << loop_ms / count
                << " ms (" << num_threads_to_use_ << " threads)" << std::endl;
      if (t039_diag_) {
        std::cout << "T-082 timing: thread time [ms] before the first solve "
                  << 1e-3 * part_us[0] << ", solves " << 1e-3 * part_us[1]
                  << ", costs of C3 plans " << 1e-3 * part_us[2] << std::endl;
      }
      lcs_ms = loop_ms = 0;
      count = 0;
    }
  }
  // End of parallelization

  // Update the sample buffer.  Do this before switching modes since 1) if in
  // repositioning mode, don't add the repositioning target over and over again,
  // and 2) since the best sample in the buffer may be the best sample overall
  // and could be considered as a repositioning target.
  MaintainSampleBuffers(x_lcs_curr);

  // Augment the considered samples with the best from the buffer, if eligible.
  AugmentSamplesWithBuffer(c3_objects);

  // Set up hysteresis values.
  double hyst_c3_to_repos = progress_params_.hyst_c3_to_repos;
  double hyst_repos_to_c3 = progress_params_.hyst_repos_to_c3;
  double hyst_repos_to_repos = progress_params_.hyst_repos_to_repos;
  double hyst_c3_to_repos_frac = progress_params_.hyst_c3_to_repos_frac;
  double hyst_repos_to_c3_frac = progress_params_.hyst_repos_to_c3_frac;
  double hyst_repos_to_repos_frac = progress_params_.hyst_repos_to_repos_frac;

  // Review the cost results to determine the best sample.
  bool force_c3_mode = radio_out->channel[12];
  double best_other_cost;
  if (num_total_samples > 1) {
    vector<double> additional_sample_cost_vector =
        vector<double>(all_sample_costs_.begin() + 1, all_sample_costs_.end());
    best_other_cost = *std::min_element(additional_sample_cost_vector.begin(),
                                        additional_sample_cost_vector.end());
    vector<double>::iterator it =
        std::min_element(std::begin(additional_sample_cost_vector),
                         std::end(additional_sample_cost_vector));
    best_sample_index_ =
        (SampleIndex)(std::distance(std::begin(additional_sample_cost_vector),
                                    it) +
                      1);
  } else {
    force_c3_mode = true;
  }

  // T-032 commit: latch a press that won at the current location; hold C3
  // mode while it runs; once it is done, reposition at once.
  bool press_latched_now = false;
  bool press_finished_now = false;
  if (press_commit_ && is_doing_c3_ && !use_ps) {
    if (latch >= 0 && !latch_done) {
      press_latch_age_++;
      press_latched_now = true;
    } else if (latch >= 0 && latch_done) {
      std::cout << "T-032: committed press done after " << press_latch_age_
                << " plans" << std::endl;
      press_latch_ = -1;
      press_latch_age_ = 0;
      press_finished_now = true;
    } else if (press_choice[SampleIndex::kCurrentLocation] >= 0) {
      press_latch_ = press_choice[SampleIndex::kCurrentLocation];
      if (use_cem) cem_latch_ = cem_strokes[0].at(press_latch_);
      press_latch_age_ = 1;
      press_latched_now = true;
    }
  } else {
    press_latch_ = -1;
    press_latch_age_ = 0;
  }
  if (press_latched_now) force_c3_mode = true;

  // Determine whether to do C3 or reposition.
  mode_switch_reason_ = ModeSwitchReason::kNoSwitch;
  double curr_cost = all_sample_costs_[SampleIndex::kCurrentLocation];
  double repos_target_cost =
      all_sample_costs_[SampleIndex::kCurrentReposTarget];
  if (is_doing_c3_ == true) {  // Currently doing C3.
    pursued_target_source_ = PursuedTargetSource::kNoTarget;

    // Keep track of progress while in C3 mode.
    bool met_minimum_progress = true;  // Reset by below function.
    bool print_current_node_cost = radio_out->channel[6];
    KeepTrackOfC3ModeProgress(x_lcs_curr, x_lcs_final_des, met_minimum_progress,
                              print_current_node_cost);
    // T-038: with stall_requires_better_sample, a finished press or a plan
    // that predicts holding repositions only to a sample that predicts more
    // improvement than the current location; otherwise C3 mode stays (new
    // samples are drawn every plan).
    const bool stall_needs_better = stall_requires_better_sample_;
    bool stalled = false;
    if (press_finished_now) {  // T-032 commit
      if (stall_needs_better) stalled = true;
      else met_minimum_progress = false;
    }
    // T-035: the plan at the current location predicts holding.
    if (plan_holds_margin_ >= 0) {
      const double hold = hold_costs[SampleIndex::kCurrentLocation];
      const bool holds =
          current_plan_cost > hold - plan_holds_margin_ * std::abs(hold);
      plan_holds_streak_ = (holds && !press_latched_now) ? plan_holds_streak_ + 1 : 0;
      if (plan_holds_streak_ >= kPlanHoldsStreak) {
        std::cout << "T-035: plan predicts holding (" << current_plan_cost
                  << " vs hold " << hold << ")" << std::endl;
        if (stall_needs_better) stalled = true;
        else met_minimum_progress = false;
        plan_holds_streak_ = 0;
      }
    }

    // Switch to repositioning if fixed goals have all been met.
    if (achieved_fixed_goal_) {
      is_doing_c3_ = false;
      std::cout << "All objects on target, switching to repositioning mode"
                << std::endl;
    }
    // Switch to repositioning if progress was insufficient.
    else if (!met_minimum_progress && !force_c3_mode &&
             (sampling_params_.num_additional_samples_c3 > 0)) {
      is_doing_c3_ = false;
      mode_switch_reason_ = ModeSwitchReason::kToReposUnproductive;
      std::cout << "Repositioning after not making progress in C3" << std::endl;
    }
    // T-038: stalled, and some sample predicts more improvement.
    else if (stalled && !force_c3_mode && best_other_cost < curr_cost &&
             (sampling_params_.num_additional_samples_c3 > 0)) {
      is_doing_c3_ = false;
      mode_switch_reason_ = ModeSwitchReason::kToReposUnproductive;
      std::cout << "T-038: stalled; repositioning to a better sample ("
                << best_other_cost << " vs " << curr_cost << ")" << std::endl;
    }

    // Switch to repositioning if one of the other samples is better, with
    // hysteresis.
    else if (((!progress_params_.use_relative_hysteresis &&
               curr_cost > best_other_cost + hyst_c3_to_repos) ||
              (progress_params_.use_relative_hysteresis &&
               curr_cost >
                   best_other_cost + hyst_c3_to_repos_frac * curr_cost)) &&
             !force_c3_mode) {
      is_doing_c3_ = false;
      mode_switch_reason_ = ModeSwitchReason::kToReposCost;
      std::cout << "Repositioning because found good sample" << std::endl;
    }

    // Reset progress metrics if switching to repositioning.
    if (!is_doing_c3_) {
      if (need_hold_costs && best_sample_index_ < num_total_samples) {
        // T-035 diagnostic: what the chosen sample promised.
        const int b = best_sample_index_;
        std::cout << "T-035 diag: repos to sample " << b << " ("
                  << (press_won[b] ? "press" : "C3") << " plan): ranked "
                  << all_sample_costs_[b] << " vs current " << curr_cost
                  << " (hold " << hold_costs[SampleIndex::kCurrentLocation]
                  << "); its own hold " << hold_costs[b] << std::endl;
        if (turns()) {
          std::cout << "T-091: direction " << yaws_[sample_yaws_[b]]
                    << " rad, now " << yaw_curr_ << std::endl;
        }
      }
      finished_reposition_flag_ = false;
      ResetProgressMetrics();

      // Determine the source of the repositioning target.
      if (best_sample_index_ > sampling_params_.num_additional_samples_c3) {
        pursued_target_source_ = PursuedTargetSource::kFromBuffer;
        // Remove the sample from the buffer.
        sample_buffer_.row(num_in_buffer_ - 1) = VectorXd::Zero(n_q_);
        sample_costs_buffer_[num_in_buffer_ - 1] = -1;
        num_in_buffer_--;
      } else {
        pursued_target_source_ = PursuedTargetSource::kNewSample;
      }
    }
  } else {  // Currently repositioning.
    // First, apply hysteresis between repositioning targets.
    if (best_sample_index_ == SampleIndex::kCurrentReposTarget) {
      pursued_target_source_ = PursuedTargetSource::kPrevious;
    } else {
      // This means there is a lower cost sample other than the current
      // repositioning target. If the lowest cost sample is not at least the
      // hysteresis amount better than the current repositioning target, then
      // continue pursuing the previous repositioning target.
      if ((repos_target_cost < best_other_cost + hyst_repos_to_repos &&
           !progress_params_.use_relative_hysteresis) ||
          (repos_target_cost <
               best_other_cost + hyst_repos_to_repos_frac * repos_target_cost &&
           progress_params_.use_relative_hysteresis)) {
        best_sample_index_ = SampleIndex::kCurrentReposTarget;
        best_other_cost = repos_target_cost;
        finished_reposition_flag_ = false;
        pursued_target_source_ = PursuedTargetSource::kPrevious;
      }
      // Controller will switch to pursuing a new sample from its previous
      // repositioning target only if the cost of switching to that new sample
      // (with repos_to_repos hysteresis) is less than switching to C3 from
      // current location (with repos_to_c3 hysteresis), so add the
      // repos_to_repos hysteresis value here before the comparison to the
      // current location C3 cost with repos_to_c3 hysteresis afterwards.
      else {
        pursued_target_source_ = PursuedTargetSource::kNewSample;
        if (!progress_params_.use_relative_hysteresis) {
          best_other_cost += hyst_repos_to_repos;
        } else {
          best_other_cost += hyst_repos_to_repos_frac * repos_target_cost;
        }
      }
    }

    double wall_offset = 0;

    if (elastoplastic_sc3_options_.include_walls &&
        sampling_params_.sample_on_wall) {
      double x_min = elastoplastic_sc3_options_.workspace_limits[0][3];
      double x_max = elastoplastic_sc3_options_.workspace_limits[0][4];
      double y_min = elastoplastic_sc3_options_.workspace_limits[1][3];
      double y_max = elastoplastic_sc3_options_.workspace_limits[1][4];

      // if ee is close to wall, raise z_height to avoid hitting
      if ((x_lcs_curr[0] <= x_min + 0.05 &&
           x_lcs_curr[0] >=
               x_min - elastoplastic_sc3_options_.workspace_margins) ||
          (x_lcs_curr[0] >= x_max - 0.05 &&
           x_lcs_curr[0] <=
               x_max + elastoplastic_sc3_options_.workspace_margins) ||
          (x_lcs_curr[1] <= y_min + 0.05 &&
           x_lcs_curr[1] >=
               y_min - elastoplastic_sc3_options_.workspace_margins) ||
          (x_lcs_curr[1] >= y_max - 0.05 &&
           x_lcs_curr[1] <=
               y_max + elastoplastic_sc3_options_.workspace_margins)) {
        wall_offset = 0.01;
      }
    }

    // Switch to C3 if forced by xbox controller.
    if (force_c3_mode) {
      std::cout << "Forcing into C3 mode" << std::endl;
      is_doing_c3_ = true;
      mode_switch_reason_ = ModeSwitchReason::kToC3Xbox;
      pursued_target_source_ = PursuedTargetSource::kNoTarget;
      // Add the current state to the unsuccessful sample buffer.  It gets
      // automatically removed if the object moves beyond the buffer movement
      // thresholds.
      AddToUnsuccessfulBuffer(candidate_states[0]);
    }
    // Stay in repositioning if fixed goal is met.
    else if (achieved_fixed_goal_) {
      finished_reposition_flag_ = false;
      std::cout << "All objects at fixed goals; stay out of the way."
                << std::endl;
    }
    // Switch to C3 if the current sample is better, with hysteresis.
    else if (((!progress_params_.use_relative_hysteresis &&
               best_other_cost > curr_cost + hyst_repos_to_c3) ||
              (progress_params_.use_relative_hysteresis &&
               best_other_cost >
                   curr_cost + hyst_repos_to_c3_frac * best_other_cost)) &&
             (x_lcs_curr[2] < sampling_params_.z_height +
                                  sampling_params_.c3_min_clearance +
                                  wall_offset ||
              !sampling_params_.ee_z_close)) {
      is_doing_c3_ = true;
      finished_reposition_flag_ = false;
      if (need_hold_costs) {
        std::cout << "T-035 diag: to C3 with a "
                  << (press_won[SampleIndex::kCurrentLocation] ? "press" : "C3")
                  << " plan: " << curr_cost << " vs hold "
                  << hold_costs[SampleIndex::kCurrentLocation]
                  << "; repos target ranked " << repos_target_cost << std::endl;
      }
      if (repos_target_cost > progress_params_.finished_reposition_cost) {
        mode_switch_reason_ = ModeSwitchReason::kToC3ReachedReposTarget;
        std::cout << "Switching to C3 because reached repositioning target"
                  << std::endl;
        // Add the repositioning target to the unsuccessful sample buffer.  It
        // gets automatically removed if the object moves beyond the buffer
        // movement thresholds.
        AddToUnsuccessfulBuffer(
            candidate_states[SampleIndex::kCurrentReposTarget]);
      } else {
        mode_switch_reason_ = ModeSwitchReason::kToC3Cost;
        std::cout << "Switching to C3 because lower in cost" << std::endl;
        // Add the current state to the unsuccessful sample buffer.  It gets
        // automatically removed if the object moves beyond the buffer movement
        // thresholds.
        AddToUnsuccessfulBuffer(candidate_states[0]);
      }
      pursued_target_source_ = PursuedTargetSource::kNoTarget;
    }
  }

  if (use_ps) {  // T-083: the next nominals.
    const auto chosen = [&](int i) {
      return i < num_total_samples && press_choice[i] >= 0
                 ? cem_strokes[i].at(press_choice[i])
                 : Stroke();
    };
    if (is_doing_c3_) {
      ps_nominal_curr_ = ContinueStroke(chosen(SampleIndex::kCurrentLocation));
      ps_nominal_target_ = Stroke();
    } else {
      ps_nominal_target_ = chosen(best_sample_index_);
      ps_nominal_curr_ = Stroke();
    }
  }

  // Update C3 objects and intermediates for current and best samples.
  c3_curr_plan_ = c3_objects.at(SampleIndex::kCurrentLocation);
  c3_best_plan_ = c3_objects.at(best_sample_index_);
  if (c3_best_plan_ == nullptr) c3_best_plan_ = c3_curr_plan_;  // all failed

  // T-032: how often a press plan wins, printed every 20 plans.
  if (!press_candidates_.empty()) {
    press_plan_count_++;
    press_win_current_ += press_won[SampleIndex::kCurrentLocation];
    if (best_sample_index_ < num_total_samples) {
      press_win_best_ += press_won[best_sample_index_];
    }
    if (press_plan_count_ % 20 == 0) {
      std::cout << "T-032: over " << press_plan_count_
                << " plans, a press plan won at the current location "
                << press_win_current_ << " times and at the best sample "
                << press_win_best_ << " times" << std::endl;
    }
  }

  // TODO If doing warmstarting, will need to save z, delta, and w vectors.

  // Update the execution trajectories.
  double t = context.get_discrete_state(plan_start_time_index_)[0];
  UpdateC3ExecutionTrajectory(x_lcs_curr, t);
  UpdateRepositioningExecutionTrajectory(x_lcs_curr, t);
  UpdateExecutedTrajectory();

  // Add delay.
  std::this_thread::sleep_for(
      std::chrono::milliseconds(controller_params_.control_loop_delay_ms));

  // End of control loop cleanup.
  auto finish = std::chrono::high_resolution_clock::now();
  auto elapsed = finish - start;
  double solve_time =
      std::chrono::duration_cast<std::chrono::microseconds>(elapsed).count() /
      1e6;
  filtered_solve_time_ =
      fixed_solve_time_.has_value()
          ? *fixed_solve_time_
          : (1 - solve_time_filter_constant_) * solve_time +
                (solve_time_filter_constant_)*filtered_solve_time_;

  return drake::systems::EventStatus::Succeeded();
}

// TODO @bibit:  This implementation barely differs from that of
// SamplingC3Controller; consider refactoring to avoid code duplication.
std::pair<double, vector<VectorXd>> ElastoPlasticSC3Controller::CalcCost(
    C3CostComputationType cost_type, const c3::LCS& lcs_for_cost,
    const c3::C3::CostMatrices& cost_mats,
    const std::shared_ptr<c3::C3>& c3_object,
    const bool& force_tracking_disabled,
    const bool& print_cost_breakdown) const {
  // Extract needed information from the C3 object.
  const LCS lcs_for_plan = c3_object->GetLCS();
  vector<VectorXd> x_desired = c3_object->GetDesiredState();
  vector<VectorXd> x_plan = c3_object->GetStateSolution();
  vector<VectorXd> u_plan = c3_object->GetInputSolution();
  vector<VectorXd> lambda_plan = c3_object->GetForceSolution();

  // TODO @bibit: The original CalcCost extracts the x and u trajectories from
  // the C3 object's z_sol_ vector, which can differ from the C3 object's
  // x_sol_ and u_sol_ vectors if end_on_qp_step is false.  This may be
  // considered a bug in C3, but for now, extract the same trajectories to
  // maintain functionality.  If C3 is fixed so that x_sol_ and u_sol_ (and
  // lambda_sol_) always reflect the trajectories corresponding to z_sol_, then
  // the following 5 lines can be removed since x_plan and u_plan will already
  // be correct from the above getters.
  vector<VectorXd> z_plan = c3_object->GetFullSolution();
  for (int i = 0; i < N_; i++) {
    x_plan[i] = z_plan[i].segment(0, n_x_);
    lambda_plan[i] = z_plan[i].segment(n_x_, n_lambda_ + n_lambda_internal_);
    u_plan[i] = z_plan[i].segment(n_x_ + n_lambda_ + n_lambda_internal_, n_u_);
  }
  DRAKE_THROW_UNLESS(z_plan.size() == N_);
  DRAKE_THROW_UNLESS(x_plan.size() == N_);
  DRAKE_THROW_UNLESS(u_plan.size() == N_);

  // The x_plan from the C3 object does not include the x_N state, so add it in
  // using the LCS rollout from the last x, u, and lambda.
  MatrixXd A_N = lcs_for_plan.A().back();
  MatrixXd B_N = lcs_for_plan.B().back();
  MatrixXd D_N = lcs_for_plan.D().back();
  VectorXd d_N = lcs_for_plan.d().back();
  x_plan.push_back(A_N * x_plan.back() + B_N * u_plan.back() +
                   D_N * lambda_plan.back() + d_N);

  return CalcCostFromPlan(cost_type, lcs_for_plan, lcs_for_cost, cost_mats,
                          x_desired, x_plan, u_plan, force_tracking_disabled,
                          print_cost_breakdown);
}

std::pair<vector<VectorXd>, vector<VectorXd>>
ElastoPlasticSC3Controller::PressPlan(const VectorXd& x0, double force,
                                      double depth) const {
  const std::optional<double> press_floor = PressFloorZ(x0(0), x0(1));
  if (!press_floor.has_value()) return {};
  const double floor = *press_floor;
  if (x0(2) <= floor) return {};
  vector<VectorXd> x_ref(N_ + 1, x0);
  vector<VectorXd> u_ref(N_, VectorXd::Zero(n_u_));
  // x_ref[0] stays the true initial state: the impedance rollout starts there.
  for (int k = 1; k <= N_; k++) {
    x_ref[k](2) = std::max(x0(2) - depth * k / N_, floor);
    x_ref[k].segment(n_q_, 3) =
        Eigen::Vector3d(0, 0, (x_ref[k](2) - x_ref[k - 1](2)) / dt_);
  }
  const bool taper =
      elastoplastic_sc3_options_.candidate_press_taper_force.value_or(false);
  for (int k = 0; k < N_; k++) {
    // T-045: no push beyond what the reference still has to descend.
    const double fraction = (x_ref[k](2) - x_ref[k + 1](2)) * N_ / depth;
    u_ref[k](2) = -force * (taper ? std::clamp(fraction, 0.0, 1.0) : 1.0);
  }
  return {x_ref, u_ref};
}

std::pair<vector<VectorXd>, vector<VectorXd>>
ElastoPlasticSC3Controller::PushPlan(const VectorXd& x0, double force,
                                     double distance, bool along_goal) const {
  // Support nodes: positions 3 .. 3 + 3 n_hex of the LCS state.
  double top = -std::numeric_limits<double>::infinity();
  double bottom = std::numeric_limits<double>::infinity();
  Eigen::Vector2d centroid = Eigen::Vector2d::Zero();
  for (int j = 0; j < n_hex_nodes_; j++) {
    const Eigen::Vector3d node = x0.segment(3 + 3 * j, 3);
    top = std::max(top, node(2));
    bottom = std::min(bottom, node(2));
    centroid += node.head(2) / n_hex_nodes_;
  }
  if (x0(2) >= top) return {};
  const auto& max_h = elastoplastic_sc3_options_.candidate_push_max_height;
  if (max_h.has_value() && x0(2) > bottom + *max_h) return {};
  Eigen::Vector2d dir = centroid - x0.head(2);
  if (dir.norm() < 0.01) return {};
  if (along_goal) {
    // Push along the goal displacement, from behind the dough only.
    if (shape_target_->triangles().empty()) return {};
    Eigen::Vector2d disp = TargetCentroidXY() - centroid;
    if (disp.norm() < 0.005) return {};
    disp.normalize();
    if (dir.dot(disp) <= 0) return {};  // the EE is not behind the dough
    dir = disp;
  }
  dir.normalize();
  const double step = distance / N_;
  const auto& max_entry = elastoplastic_sc3_options_.push_max_target_entry;
  if (max_entry.has_value() && !shape_target_->triangles().empty()) {
    // T-058: stop where the sphere is max_entry past the target's side faces
    // (its bounding box).  Going on carves the target region itself.
    const auto entry = [&](double s) {
      double deepest = -std::numeric_limits<double>::infinity();
      for (int c = 0; c < tool().centers().cols(); c++) {
        const Eigen::Vector2d q =
            x0.head(2) + dir * s + tool().centers().col(c).head(2);
        deepest = std::max(
            deepest, std::min((q - shape_target_->lo().head(2)).minCoeff(),
                              (shape_target_->hi().head(2) - q).minCoeff()));
      }
      return ee_radius_ + deepest;
    };
    double s = 0;
    constexpr double ds = 1e-3;  // [m]
    while (s + ds <= distance + 1e-9 && entry(s + ds) <= *max_entry) s += ds;
    distance = s;
    if (distance < kPressFloorTolerance) return {};
  }
  vector<VectorXd> x_ref(N_ + 1, x0);
  vector<VectorXd> u_ref(N_, VectorXd::Zero(n_u_));
  double previous = 0;
  for (int k = 1; k <= N_; k++) {
    const double s = std::min(step * k, distance);
    x_ref[k].head(2) = x0.head(2) + dir * s;
    x_ref[k].segment(n_q_, 3).setZero();
    x_ref[k].segment(n_q_, 2) = dir * (s - previous) / dt_;
    u_ref[k - 1].head(2) = force * dir * (s - previous) / step;
    previous = s;
  }
  return {x_ref, u_ref};
}

std::pair<vector<VectorXd>, vector<VectorXd>>
ElastoPlasticSC3Controller::PushToTargetPlan(const VectorXd& x0,
                                             double force) const {
  const Eigen::Vector3d ee = x0.head(3);
  // Beside the target only: above it, this is a press.
  if (ee(2) >= shape_target_->hi()(2) ||
      ((ee.head(2) - shape_target_->lo().head(2)).minCoeff() > 0 &&
       (shape_target_->hi().head(2) - ee.head(2)).minCoeff() > 0)) {
    return {};
  }
  const auto distance_to_target = [this](const Eigen::Vector3d& q) {
    double closest = std::numeric_limits<double>::infinity();
    for (int c = 0; c < tool().centers().cols(); c++) {
      closest = std::min(closest, shape_target_->SurfaceDistance(
                                      q + tool().centers().col(c)));
    }
    return closest;
  };
  const double gap = distance_to_target(ee) - ee_radius_;
  if (gap < kPressFloorTolerance) return {};  // already at the face
  constexpr double h = 1e-3;  // [m]
  Eigen::Vector2d away;
  for (int i = 0; i < 2; i++) {
    const Eigen::Vector3d e = h * Eigen::Vector3d::Unit(i);
    away(i) =
        (distance_to_target(ee + e) - distance_to_target(ee - e)) / (2 * h);
  }
  const double slope = away.norm();
  if (slope < 0.9) return {};  // the nearest face is not a side face
  const Eigen::Vector2d dir = -away / slope;
  const double distance = gap / slope;
  const double step =
      dt_ * elastoplastic_sc3_options_.candidate_push_to_target_speed.value_or(
                0.1);
  vector<VectorXd> x_ref(N_ + 1, x0);
  vector<VectorXd> u_ref(N_, VectorXd::Zero(n_u_));
  double previous = 0;
  for (int k = 1; k <= N_; k++) {
    const double s = std::min(step * k, distance);
    x_ref[k].head(2) = ee.head(2) + dir * s;
    x_ref[k].segment(n_q_, 3).setZero();
    x_ref[k].segment(n_q_, 2) = dir * (s - previous) / dt_;
    u_ref[k - 1].head(2) = force * dir * (s - previous) / step;
    previous = s;
  }
  return {x_ref, u_ref};
}

std::pair<vector<VectorXd>, vector<VectorXd>>
ElastoPlasticSC3Controller::DragPlan(const VectorXd& x0, double force,
                                     double angle) const {
  constexpr double kMaxDescent = 0.1;  // [m/s]
  constexpr double kMaxRise = 0.005;   // [m] per knot
  const std::optional<double> start = PressFloorZ(x0(0), x0(1));
  if (!start.has_value() || x0(2) < *start - kMaxRise) return {};
  const double step =
      elastoplastic_sc3_options_.candidate_drag_length.value_or(0.025) / N_;
  const Vector2d dir(std::cos(angle), std::sin(angle));
  vector<VectorXd> x_ref(N_ + 1, x0);
  vector<VectorXd> u_ref(N_, VectorXd::Zero(n_u_));
  bool moving = true;
  int moved = 0;
  for (int k = 1; k <= N_; k++) {
    Vector3d p = x_ref[k - 1].head(3);
    if (moving) {
      const Vector2d next = p.head(2) + step * dir;
      const std::optional<double> floor = PressFloorZ(next(0), next(1));
      moving = floor.has_value() && *floor <= p(2) + kMaxRise;
      if (moving) {
        p.head(2) = next;
        p(2) = std::max(*floor, p(2) - kMaxDescent * dt_);
        u_ref[k - 1].head(2) = force * dir;
        moved++;
      }
    }
    x_ref[k].segment(n_q_, 3) = (p - x_ref[k - 1].head(3)) / dt_;
    x_ref[k].head(3) = p;
  }
  if (moved < 2) return {};
  return {x_ref, u_ref};
}

std::pair<vector<VectorXd>, vector<VectorXd>>
ElastoPlasticSC3Controller::StrokePlan(const VectorXd& x0,
                                       const Stroke& stroke) const {
  // Displacements at evenly spaced knots (linear in between), then the force.
  const int n_knots = (stroke.size() - 1) / 3;
  DRAKE_THROW_UNLESS(n_knots >= 1 && stroke.size() == 3 * n_knots + 1);
  const auto at = [&](double s) -> Vector3d {  // s: 0 to 1 over the horizon
    const double k = s * n_knots;
    const int j = std::min(static_cast<int>(k), n_knots - 1);
    const Vector3d a =
        j == 0 ? Vector3d::Zero() : Vector3d(stroke.segment(3 * (j - 1), 3));
    return a + (k - j) * (Vector3d(stroke.segment(3 * j, 3)) - a);
  };
  vector<VectorXd> x_ref(N_ + 1, x0);
  vector<VectorXd> u_ref(N_, VectorXd::Zero(n_u_));
  Vector3d previous = Vector3d::Zero();
  for (int k = 1; k <= N_; k++) {
    const Vector3d d = at(static_cast<double>(k) / N_);
    const Vector3d step = d - previous;
    x_ref[k].head(3) += d;
    x_ref[k].segment(n_q_, 3) = step / dt_;
    if (step.norm() > 1e-6 / N_) {
      u_ref[k - 1] = stroke(3 * n_knots) * step.normalized();
    }
    previous = d;
  }
  return {x_ref, u_ref};
}

ElastoPlasticSC3Controller::Stroke ElastoPlasticSC3Controller::ContinueStroke(
    const Stroke& stroke) const {
  if (stroke.size() == 0) return stroke;
  const int n_knots = (stroke.size() - 1) / 3;
  Vector3d last = stroke.segment(3 * (n_knots - 1), 3);
  if (n_knots > 1) last -= stroke.segment(3 * (n_knots - 2), 3);
  Stroke next = stroke;
  for (int k = 0; k < n_knots; k++) next.segment(3 * k, 3) = (k + 1) * last;
  return next;
}

vector<ElastoPlasticSC3Controller::Stroke>
ElastoPlasticSC3Controller::PredictiveSamples(const VectorXd& x0,
                                              const Stroke& nominal) const {
  const int n_knots = elastoplastic_sc3_options_.ps_knots.value_or(1);
  const double noise = elastoplastic_sc3_options_.ps_noise.value_or(0.015);
  const double force_noise =
      elastoplastic_sc3_options_.ps_force_noise.value_or(2.0);
  const double max_stroke =
      elastoplastic_sc3_options_.cem_max_stroke.value_or(0.03);
  const double max_force =
      elastoplastic_sc3_options_.cem_max_force.value_or(3.5);
  // Lowest allowed displacement: not into the platform.
  const double dz_min = std::min(
      particles_curr_.row(2).minCoeff() + ee_radius_ - x0(2), 0.0);
  const auto normal = []() {
    return std::sqrt(-2 * std::log(1 - RandomUniform(0, 1))) *
           std::cos(2 * M_PI * RandomUniform(0, 1));
  };
  const Stroke mean =
      nominal.size() > 0 ? nominal : Stroke(Stroke::Zero(3 * n_knots + 1));
  vector<Stroke> out;
  for (int j = 0; j < *elastoplastic_sc3_options_.ps_samples; j++) {
    Stroke stroke = mean;
    if (j > 0) {
      Vector3d offset = Vector3d::Zero();  // a random walk over the knots
      for (int k = 0; k < n_knots; k++) {
        for (int i = 0; i < 3; i++) {
          offset(i) += noise / std::sqrt(n_knots) * normal();
        }
        stroke.segment(3 * k, 3) += offset;
      }
      stroke(3 * n_knots) += force_noise * normal();
    } else if (nominal.size() == 0) {
      continue;  // holding still is always scored
    }
    // Speed limit per segment, platform, and force limits.
    Vector3d previous = Vector3d::Zero(), previous_raw = Vector3d::Zero();
    for (int k = 0; k < n_knots; k++) {
      const Vector3d raw = stroke.segment(3 * k, 3);
      Vector3d step = raw - previous_raw;
      const double limit = max_stroke / n_knots;
      if (step.norm() > limit) step *= limit / step.norm();
      previous_raw = raw;
      previous += step;
      previous(2) = std::max(previous(2), dz_min);
      stroke.segment(3 * k, 3) = previous;
    }
    stroke(3 * n_knots) = std::clamp(stroke(3 * n_knots), 0.0, max_force);
    out.push_back(stroke);
  }
  return out;
}

vector<std::pair<VectorXd, ElastoPlasticSC3Controller::Stroke>>
ElastoPlasticSC3Controller::CemSearch(const VectorXd& x0, bool fixed_location,
                                      int n, const StrokeScorer& score) const {
  DRAKE_THROW_UNLESS(tool().is_sphere());
  // One draw: the direction from the dough's center to the EE, the sideways
  // offset of that ray [m], the displacement [m] and the force [N].
  using Draw = Eigen::Matrix<double, 9, 1>;
  const int rounds = *elastoplastic_sc3_options_.cem_rounds;
  const int population = elastoplastic_sc3_options_.cem_population.value_or(64);
  const int elites = elastoplastic_sc3_options_.cem_elites.value_or(8);
  const bool around_elites =
      elastoplastic_sc3_options_.cem_around_elites.value_or(false);
  const double max_stroke =
      elastoplastic_sc3_options_.cem_max_stroke.value_or(0.03);
  const double max_force =
      elastoplastic_sc3_options_.cem_max_force.value_or(3.5);
  constexpr double kMaxOffset = 0.04;     // [m]
  constexpr double kMinSeparation = 5e-3;  // [m]
  const Vector3d center = particles_curr_.rowwise().mean();
  const double z_min = particles_curr_.row(2).minCoeff() + ee_radius_;
  const auto normal = []() {
    return std::sqrt(-2 * std::log(1 - RandomUniform(0, 1))) *
           std::cos(2 * M_PI * RandomUniform(0, 1));
  };
  // Back into the allowed set.
  const auto project = [&](Draw* q) {
    (*q)(2) = std::abs((*q)(2));  // from above the platform
    if (q->head(3).norm() < 1e-6) (*q)(2) = 1;
    q->head(3).normalize();
    for (int i : {3, 4}) (*q)(i) = std::clamp((*q)(i), -kMaxOffset, kMaxOffset);
    const double length = q->segment(5, 3).norm();
    if (length > max_stroke) q->segment(5, 3) *= max_stroke / length;
    (*q)(8) = std::clamp((*q)(8), 0.0, max_force);
  };
  const auto prior = [&]() {
    Draw q;
    for (int i : {0, 1, 2, 5, 6, 7}) q(i) = normal();
    for (int i : {3, 4}) q(i) = RandomUniform(-kMaxOffset, kMaxOffset);
    q.segment(5, 3) *= max_stroke * std::cbrt(RandomUniform(0, 1)) /
                       std::max(q.segment(5, 3).norm(), 1e-9);
    q(8) = RandomUniform(0, max_force);
    project(&q);
    // Not away from the dough.
    const Vector3d out =
        fixed_location ? Vector3d(x0.head(3) - center) : Vector3d(q.head(3));
    if (q.segment(5, 3).dot(out) > 0) q.segment(5, 3) *= -1;
    return q;
  };
  // The state and stroke of a draw; an empty state if it is not allowed.
  const auto decode = [&](const Draw& q) {
    Stroke stroke(4);
    stroke << q.segment(5, 3), q(8);
    VectorXd state = x0;
    if (!fixed_location) {
      const Vector3d v = q.head(3);
      const Vector3d a =
          v.cross(std::abs(v(2)) < 0.9 ? Vector3d::UnitZ() : Vector3d::UnitX())
              .normalized();
      const Vector3d origin = center + q(3) * a + q(4) * v.cross(a);
      // Slide the sphere in along -v until it touches the particles.
      double reach = -std::numeric_limits<double>::infinity();
      for (int j = 0; j < particles_curr_.cols(); j++) {
        const Vector3d r = particles_curr_.col(j) - origin;
        const double along = r.dot(v);
        const double h2 =
            ee_radius_ * ee_radius_ - (r.squaredNorm() - along * along);
        if (h2 > 0) reach = std::max(reach, along + std::sqrt(h2));
      }
      if (!std::isfinite(reach)) return std::make_pair(VectorXd(), stroke);
      state.head(3) =
          origin + (reach + sampling_params_.sample_projection_clearance) * v;
      if (state(2) < z_min ||
          !SampleIsAcceptable(state, sampling_params_,
                              elastoplastic_sc3_options_,
                              unsuccessful_sample_buffer_)) {
        return std::make_pair(VectorXd(), stroke);
      }
    }
    // Not into the platform.
    stroke(2) = std::max(stroke(2), std::min(z_min - state(2), 0.0));
    return std::make_pair(state, stroke);
  };

  vector<std::pair<double, Draw>> all;
  Draw mean = Draw::Zero(), spread = Draw::Zero();
  for (int round = 0; round < rounds; round++) {
    vector<Draw> draws;
    vector<VectorXd> states;
    vector<Stroke> strokes;
    for (int j = 0; j < population; j++) {
      Draw q;
      // A few tries, so that forbidden starts do not eat up the population.
      for (int attempt = 0; attempt < 20; attempt++) {
        if (round == 0 || all.empty()) {
          q = prior();
        } else {
          const int m = std::min<int>(elites, all.size());
          q = around_elites
                  ? all[std::min<int>(RandomUniform(0, m), m - 1)].second
                  : mean;
          for (int i = 0; i < 9; i++) {
            q(i) += (around_elites ? 0.5 : 1.0) * spread(i) * normal();
          }
          project(&q);
        }
        if (decode(q).first.size() > 0) break;
      }
      const auto [state, stroke] = decode(q);
      draws.push_back(q);
      states.push_back(state);
      strokes.push_back(stroke);
    }
    const vector<double> gains = score(states, strokes);
    for (int j = 0; j < population; j++) {
      if (std::isfinite(gains[j])) all.emplace_back(gains[j], draws[j]);
    }
    std::stable_sort(all.begin(), all.end(), [](const auto& a, const auto& b) {
      return a.first < b.first;
    });
    if (all.empty()) continue;
    // Refit to the best strokes of all rounds so far.
    const int m = std::min<int>(elites, all.size());
    mean.setZero();
    for (int j = 0; j < m; j++) mean += all[j].second / m;
    spread.setZero();
    for (int j = 0; j < m; j++) {
      spread += (all[j].second - mean).cwiseAbs2() / m;
    }
    spread = spread.cwiseSqrt();
  }
  vector<std::pair<VectorXd, Stroke>> out;
  for (const auto& [gain, q] : all) {
    if (static_cast<int>(out.size()) >= n) break;
    const auto [state, stroke] = decode(q);
    bool distinct = true;
    for (const auto& other : out) {
      distinct = distinct && (other.first.head(3) - state.head(3)).norm() >=
                                 kMinSeparation;
    }
    if (distinct) out.emplace_back(state, stroke);
  }
  return out;
}

std::pair<vector<VectorXd>, vector<VectorXd>>
ElastoPlasticSC3Controller::CandidatePlan(const VectorXd& x0, int k) const {
  auto plan = CandidatePlanWithoutWalls(x0, k);
  for (const VectorXd& x : plan.first) {
    if (TouchesWall(x.head(3))) return {};  // T-079
  }
  return plan;
}

std::pair<vector<VectorXd>, vector<VectorXd>>
ElastoPlasticSC3Controller::CandidatePlanWithoutWalls(const VectorXd& x0,
                                                      int k) const {
  if (candidate_is_push_[k] == kPushToTarget) {
    return PushToTargetPlan(x0, press_candidates_[k].first);
  }
  if (candidate_is_push_[k] == kDrag) {
    return DragPlan(x0, press_candidates_[k].first, press_candidates_[k].second);
  }
  if (candidate_is_push_[k]) {
    return PushPlan(x0, press_candidates_[k].first, press_candidates_[k].second,
                    candidate_is_push_[k] == 2);
  }
  return PressPlan(x0, press_candidates_[k].first, press_candidates_[k].second);
}

std::optional<double> ElastoPlasticSC3Controller::TargetTopZ(double x,
                                                             double y) const {
  std::optional<double> top;
  for (const Eigen::Matrix3d& T : shape_target_->triangles()) {
    // Barycentric coordinates of (x, y) in the triangle's xy projection.
    const Eigen::Vector2d a = T.col(0).head(2), b = T.col(1).head(2),
                          c = T.col(2).head(2);
    const double det = (b - a).x() * (c - a).y() - (c - a).x() * (b - a).y();
    if (std::abs(det) < 1e-12) continue;  // vertical triangle
    const Eigen::Vector2d q(x - a.x(), y - a.y());
    const double l1 = (q.x() * (c - a).y() - (c - a).x() * q.y()) / det;
    const double l2 = ((b - a).x() * q.y() - q.x() * (b - a).y()) / det;
    if (l1 < 0 || l2 < 0 || l1 + l2 > 1) continue;
    const double z = T(2, 0) + l1 * (T(2, 1) - T(2, 0)) + l2 * (T(2, 2) - T(2, 0));
    if (!top.has_value() || z > *top) top = z;
  }
  return top;
}

std::optional<double> ElastoPlasticSC3Controller::PressFloorZ(double x,
                                                              double y) const {
  const std::optional<double> top = TargetTopZ(x, y);
  if (!top.has_value()) return top;
  if (!press_tool_floor_) return *top + press_floor_offset_;
  // Rest the tool on the target: over surface points d within the radius of one
  // of its spheres, the center must be at least sqrt(r^2 - |d|^2) above the
  // surface.
  double z = *top + ee_radius_;
  const auto& g = target_top_grid_;
  const auto range = [this](double c, double lo, int n) {
    return std::pair<int, int>(
        std::max(0, static_cast<int>(std::ceil((c - ee_radius_ - lo) / kTopGrid))),
        std::min(n - 1,
                 static_cast<int>(std::floor((c + ee_radius_ - lo) / kTopGrid))));
  };
  for (int c = 0; c < tool().centers().cols(); c++) {
    const double xc = x + tool().centers()(0, c), yc = y + tool().centers()(1, c);
    const auto [i0, i1] = range(xc, target_top_grid_lo_(0), g.rows());
    const auto [j0, j1] = range(yc, target_top_grid_lo_(1), g.cols());
    for (int i = i0; i <= i1; i++) {
      const double dx = target_top_grid_lo_(0) + i * kTopGrid - xc;
      for (int j = j0; j <= j1; j++) {
        const double dy = target_top_grid_lo_(1) + j * kTopGrid - yc;
        const double h2 = ee_radius_ * ee_radius_ - dx * dx - dy * dy;
        if (h2 > 0) z = std::max(z, g(i, j) + std::sqrt(h2));  // -inf: none
      }
    }
  }
  return z - (ee_radius_ - press_floor_offset_);
}

double ElastoPlasticSC3Controller::PredictedShapeError(
    const Eigen::Matrix3Xd& nodes_start, const Eigen::Matrix3Xd& nodes_end,
    const Eigen::Matrix3Xd& ee_path, Vector2d* centroid) const {
  const double table_z = shape_target_->lo()(2);
  double depth = 0;
  Eigen::Matrix3Xd predicted =
      flow_field_.has_value()
          ? PredictParticles(particles_curr_, nodes_start, nodes_end, ee_path,
                             tool(), table_z, *flow_field_, &depth)
          : PredictParticles(particles_curr_, nodes_start, nodes_end, ee_path,
                             tool(), table_z, PushSlide(ee_path.col(0)),
                             push_slide_adds_);
  StopAtWalls(walls_, particles_curr_, &predicted);
  if (centroid != nullptr) *centroid = predicted.topRows(2).rowwise().mean();
  return shape_target_->ParticleDistance(predicted) - flow_field_bias_ * depth;
}

std::optional<Vector2d> ElastoPlasticSC3Controller::PushSlide(
    const Vector3d& ee) const {
  constexpr double kColumn = 0.01;  // [m]
  if (!push_slide_.has_value() ||
      !elastoplastic_sc3_options_.full_shape_push_slide_beside_only.value_or(
          false)) {
    return push_slide_;
  }
  for (int j = 0; j < particles_curr_.cols(); j++) {
    if (particles_curr_(2, j) < ee(2) &&
        (particles_curr_.col(j).head(2) - ee.head(2)).squaredNorm() <
            kColumn * kColumn) {
      return std::nullopt;
    }
  }
  return push_slide_;
}

Vector2d ElastoPlasticSC3Controller::TargetCentroidXY() const {
  Vector2d goal = Vector2d::Zero();
  int n = 0;
  for (const Eigen::Matrix3d& T : shape_target_->triangles()) {
    for (int c = 0; c < 3; c++) goal += T.col(c).head(2);
    n += 3;
  }
  return goal / std::max(n, 1);
}

Vector3d ElastoPlasticSC3Controller::SideSurfaceSample(
    const Eigen::Matrix3Xd& particles) const {
  const Vector2d centroid = particles.topRows(2).rowwise().mean();
  const double z =
      particles.row(2).minCoeff() +
      elastoplastic_sc3_options_.surface_side_height.value_or(0.025);
  const Vector2d disp = TargetCentroidXY() - centroid;
  Vector2d d;
  Vector2d origin = centroid;  // the sphere slides in along origin + s d
  bool at_overhang = false;
  const double overhang_fraction =
      elastoplastic_sc3_options_.surface_side_overhang_fraction.value_or(0);
  if (overhang_fraction > 0 && RandomUniform(0, 1) < overhang_fraction) {
    // T-057: a particle past the target's sides, by squared overhang.
    constexpr double kMinOverhang = 2e-3;  // [m]
    const Vector2d lo = shape_target_->lo().head(2);
    const Vector2d hi = shape_target_->hi().head(2);
    auto past = [&](int j) -> Vector2d {  // from the target box
      const Vector2d q = particles.col(j).head(2);
      const Vector2d v = q - q.cwiseMax(lo).cwiseMin(hi);
      return v.norm() > kMinOverhang ? v : Vector2d(Vector2d::Zero());
    };
    double total = 0;
    for (int j = 0; j < particles.cols(); j++) total += past(j).squaredNorm();
    if (total > 0) {
      double left = RandomUniform(0, total);
      for (int j = 0; j < particles.cols(); j++) {
        const Vector2d v = past(j);
        if (v.isZero(0)) continue;
        d = v.normalized();  // the last one stands if rounding leaves some
        origin = particles.col(j).head(2);
        at_overhang = true;
        left -= v.squaredNorm();
        if (left <= 0) break;
      }
    }
  }
  while (!at_overhang) {  // rejection sampling; acceptance is at least 1/11
    const double a = RandomUniform(-M_PI, M_PI);
    d << std::cos(a), std::sin(a);
    if (disp.norm() < 0.005) break;
    const double c = std::max(-d.dot(disp.normalized()), 0.0);
    if (RandomUniform(0, 1.1) < 0.1 + c * c) break;
  }
  // Slide the tool in along -d until it touches the particles.
  double reach = 0;
  for (int c = 0; c < tool().centers().cols(); c++) {
    for (int j = 0; j < particles.cols(); j++) {
      const Vector2d r =
          particles.col(j).head(2) - origin - tool().centers().col(c).head(2);
      const double lateral = d.x() * r.y() - d.y() * r.x();
      const double dz = particles(2, j) - z;
      const double h2 = ee_radius_ * ee_radius_ - lateral * lateral - dz * dz;
      if (h2 > 0) reach = std::max(reach, r.dot(d) + std::sqrt(h2));
    }
  }
  Vector3d ee;
  ee << origin + d * (reach + sampling_params_.sample_projection_clearance),
      z;
  return ee;
}

bool ElastoPlasticSC3Controller::TouchesWall(const Vector3d& ee,
                                             bool any_height) const {
  for (const Eigen::AlignedBox3d& wall : walls_) {
    Vector3d q = ee;
    if (any_height) q(2) = wall.center()(2);
    for (int c = 0; c < tool().centers().cols(); c++) {
      if (wall.exteriorDistance(Vector3d(q + tool().centers().col(c))) <
          ee_radius_) {
        return true;
      }
    }
  }
  return false;
}

thread_local const Tool* ElastoPlasticSC3Controller::active_tool_ = nullptr;

int ElastoPlasticSC3Controller::YawIndex(const Vector3d& location) const {
  const auto it =
      yaw_of_location_.find({location(0), location(1), location(2)});
  if (it != yaw_of_location_.end()) return it->second;
  // Not a sample: the direction closest to the tool's.
  int best = 0;
  for (size_t y = 1; y < yaws_.size(); y++) {
    if (std::abs(yaws_[y] - yaw_curr_) < std::abs(yaws_[best] - yaw_curr_)) {
      best = y;
    }
  }
  return best;
}

bool ElastoPlasticSC3Controller::IsTurning() const {
  for (double yaw : yaws_) {
    if (std::abs(yaw - yaw_curr_) < 1e-6) return false;
  }
  return true;
}

void ElastoPlasticSC3Controller::RememberYaws(
    const vector<VectorXd>& states) const {
  sample_yaws_.clear();
  for (size_t i = 0; i < states.size(); i++) {
    const Vector3d q = states[i].head(3);
    if (i == SampleIndex::kCurrentLocation) {
      // The tool's own direction, whatever was once planned for this location.
      if (!IsTurning()) {
        for (size_t y = 0; y < yaws_.size(); y++) {
          if (std::abs(yaws_[y] - yaw_curr_) < 1e-6) {
            yaw_of_location_[{q(0), q(1), q(2)}] = y;
          }
        }
      }
    }
    sample_yaws_.push_back(YawIndex(q));
    yaw_of_location_[{q(0), q(1), q(2)}] = sample_yaws_.back();
  }
  if (yaw_of_location_.size() < 5000) return;
  // Forget locations that are in no buffer any more.
  std::map<std::array<double, 3>, int> kept;
  const auto keep = [&](const Vector3d& q) {
    const auto it = yaw_of_location_.find({q(0), q(1), q(2)});
    if (it != yaw_of_location_.end()) kept.insert(*it);
  };
  for (const VectorXd& x : states) keep(x.head(3));
  keep(prev_repositioning_target_);
  for (int i = 0; i < num_in_buffer_; i++) {
    keep(sample_buffer_.row(i).head(3).transpose());
  }
  for (int i = 0; i < num_in_unsuccessful_buffer_; i++) {
    keep(unsuccessful_sample_buffer_.row(i).head(3).transpose());
  }
  yaw_of_location_ = kept;
}

MatrixXd ElastoPlasticSC3Controller::UnsuccessfulSamples(int yaw) const {
  // SampleIsAcceptable stops at the first row of zeros.
  MatrixXd rows = MatrixXd::Zero(unsuccessful_sample_buffer_.rows(),
                                 unsuccessful_sample_buffer_.cols());
  int n = 0;
  for (int i = 0; i < num_in_unsuccessful_buffer_; i++) {
    const Vector3d q = unsuccessful_sample_buffer_.row(i).head(3).transpose();
    if (YawIndex(q) == yaw) rows.row(n++) = unsuccessful_sample_buffer_.row(i);
  }
  return rows;
}

bool ElastoPlasticSC3Controller::WaitAboveSample(
    const VectorXd& x_lcs, Vector3d* target,
    SamplingC3RepositionParams* params) const {
  if (!turns()) return false;
  turn_goal_ = yaws_.at(YawIndex(*target));
  turn_height_ = MinRepositioningHeight(x_lcs.head(3), *target);
  if (std::abs(turn_goal_ - yaw_curr_) < 1e-6) return false;
  (*target)(2) = std::max((*target)(2), turn_height_);
  params->pwl_waypoint_clearance = 0;
  return true;
}

void ElastoPlasticSC3Controller::PlanTurn(const MatrixXd& knots,
                                          const VectorXd& timestamps) const {
  if (!turns()) return;
  turn_times_ = timestamps;
  turn_yaws_ = VectorXd::Constant(timestamps.size(), yaw_curr_);
  for (int k = 1; k < timestamps.size(); k++) {
    const double left = turn_goal_ - turn_yaws_(k - 1);
    const double step = kTurnSpeed * (timestamps(k) - timestamps(k - 1));
    const bool high = knots(2, k - 1) >= turn_height_ - 0.002;
    turn_yaws_(k) =
        std::abs(left) <= step && high
            ? turn_goal_
            : turn_yaws_(k - 1) + (high ? std::copysign(step, left) : 0);
  }
}

void ElastoPlasticSC3Controller::IncludeEEOrientationTargetIfEnabled(
    LcmTrajectory* lcm_trajectory, const Vector3d& ee_position,
    const VectorXd& timestamps) const {
  if (!turns()) {
    SamplingC3Controller::IncludeEEOrientationTargetIfEnabled(
        lcm_trajectory, ee_position, timestamps);
    return;
  }
  // PlanTurn has run if this is the repositioning move (ComputePlan clears
  // turn_times_, and the contact plan's trajectory is written first).
  const bool moves = turn_times_.size() == timestamps.size();
  MatrixXd quaternions = MatrixXd::Zero(4, timestamps.size());
  for (int k = 0; k < timestamps.size(); k++) {
    // The arm holds the tool as it is at the start with the identity.
    const double half = 0.5 * ((moves ? turn_yaws_(k) : yaw_curr_) -
                               reduced_model_params_.ee_roller->at(1));
    quaternions(0, k) = std::cos(half);
    quaternions(3, k) = std::sin(half);
  }
  LcmTrajectory::Trajectory traj;
  traj.traj_name = "end_effector_orientation_target";
  traj.datatypes = vector<std::string>(4, "double");
  traj.datapoints = quaternions;
  traj.time_vector = timestamps;
  lcm_trajectory->AddTrajectory(traj.traj_name, traj);
}

double ElastoPlasticSC3Controller::MinRepositioningHeight(
    const Vector3d& start, const Vector3d& target) const {
  if (!reposition_params_.pwl_object_clearance.has_value()) return 0;
  const Vector2d a = start.head(2);
  const Vector2d ab = target.head(2) - a;
  const double length2 = std::max(ab.squaredNorm(), 1e-12);
  double height = 0;
  Eigen::Matrix3Xd centers = tool().centers();
  if (turns()) {  // T-091: every direction between now and at the target
    const double turn = yaws_.at(YawIndex(target)) - yaw_curr_;
    const int steps = static_cast<int>(std::ceil(std::abs(turn) / 0.2));
    const int n = tool().centers().cols();
    centers.resize(3, n * (steps + 1));
    for (int i = 0; i <= steps; i++) {
      centers.middleCols(n * i, n) =
          Tool(ee_radius_, tool().half_length(),
               yaw_curr_ + (steps > 0 ? turn * i / steps : 0))
              .centers();
    }
  }
  for (int c = 0; c < centers.cols(); c++) {
    for (int j = 0; j < particles_curr_.cols(); j++) {
      const Vector2d r =
          particles_curr_.col(j).head(2) - a - centers.col(c).head(2);
      const double s = std::clamp(r.dot(ab) / length2, 0.0, 1.0);
      const double d2 = (r - s * ab).squaredNorm();
      if (d2 >= ee_radius_ * ee_radius_) continue;
      height = std::max(height, particles_curr_(2, j) +
                                    std::sqrt(ee_radius_ * ee_radius_ - d2) +
                                    *reposition_params_.pwl_object_clearance);
    }
  }
  // T-079: travel over the walls in the way.
  constexpr int kSteps = 40;
  for (const Eigen::AlignedBox3d& wall : walls_) {
    for (int i = 0; i <= kSteps; i++) {
      Vector3d q = wall.center();
      q.head(2) = a + ab * i / kSteps;
      if (TouchesWall(q, true)) {
        height = std::max(height, wall.max()(2) + ee_radius_ +
                                      *reposition_params_.pwl_object_clearance);
        break;
      }
    }
  }
  return height;
}

void ElastoPlasticSC3Controller::ReplaceWithSurfaceSamples(
    const Eigen::Matrix3Xd& particles, vector<VectorXd>* states) const {
  DRAKE_THROW_UNLESS(shape_target_.has_value());
  const double fraction = *elastoplastic_sc3_options_.surface_sample_fraction;
  const double power =
      elastoplastic_sc3_options_.surface_sample_excess_power.value_or(0);
  constexpr double kCell = 0.01;
  const Vector2d lo = particles.topRows(2).rowwise().minCoeff();
  const Vector2d hi = particles.topRows(2).rowwise().maxCoeff();
  // Height of the EE center when the tool touches the particles at (x, y).
  auto contact_height = [&](const Vector2d& xy) -> std::optional<double> {
    std::optional<double> z;
    for (int c = 0; c < tool().centers().cols(); c++) {
      const Vector2d center = xy + tool().centers().col(c).head(2);
      for (int j = 0; j < particles.cols(); j++) {
        const double d2 = (particles.col(j).head(2) - center).squaredNorm();
        if (d2 >= ee_radius_ * ee_radius_) continue;
        const double zj =
            particles(2, j) + std::sqrt(ee_radius_ * ee_radius_ - d2);
        if (!z.has_value() || zj > *z) z = zj;
      }
    }
    return z;
  };
  // The cells where the tool touches the dough, and the running sum of their
  // weights, for the tool in use.
  struct Cells {
    vector<Vector2d> cells;
    vector<double> cdf;
  };
  const auto make_cells = [&]() {
  vector<Vector2d> cells;
  vector<double> weights;
  const int nx = std::max(1, static_cast<int>(std::ceil((hi - lo)(0) / kCell)));
  const int ny = std::max(1, static_cast<int>(std::ceil((hi - lo)(1) / kCell)));
  for (int i = 0; i < nx; i++) {
    for (int j = 0; j < ny; j++) {
      const Vector2d c = lo + kCell * Vector2d(i + 0.5, j + 0.5);
      const std::optional<double> z = contact_height(c);
      if (!z.has_value()) continue;
      double w = 1;
      if (power > 0) {
        const std::optional<double> floor = PressFloorZ(c(0), c(1));
        w = floor.has_value() ? std::pow(std::max(*z - *floor, 0.0), power) : 0;
      }
      cells.push_back(c);
      weights.push_back(w);
    }
  }
  if (cells.empty()) return Cells{};
  double total = 0;
  for (double w : weights) total += w;
  if (t039_diag_ && power > 0 && total > 0) {
    // T-111: how often a start lies above dough that is nearly at its height.
    std::cout << "T-111: cells " << cells.size() << "; share of cells, of draws [%]";
    for (double limit : {1e-3, 2e-3, 3e-3, 5e-3}) {
      int n = 0;
      double drawn = 0;
      for (double w : weights) {
        if (w < std::pow(limit, power)) {
          n++;
          drawn += w;
        }
      }
      std::cout << " below " << 1e3 * limit << " mm: "
                << 100.0 * n / cells.size() << " " << 100 * drawn / total;
    }
    std::cout << std::endl;
  }
  if (!(total > 0)) weights.assign(weights.size(), 1.0);
  // Inverse-CDF draw with the shared generator, so that --seed applies.
  vector<double> cdf(weights.size());
  std::partial_sum(weights.begin(), weights.end(), cdf.begin());
  return Cells{cells, cdf};
  };
  // T-091: a direction for each state, drawn first.
  vector<int> state_yaws(states->size(), 0);
  vector<Cells> cells_per_yaw;
  vector<MatrixXd> unsuccessful_per_yaw;
  if (turns()) {
    for (int& yaw : state_yaws) {
      yaw = std::min<int>(RandomUniform(0, yaws_.size()), yaws_.size() - 1);
    }
  }
  for (size_t y = 0; y < tools_.size(); y++) {
    const UseTool use_tool(turns() ? &tools_[y] : nullptr);
    cells_per_yaw.push_back(make_cells());
    if (cells_per_yaw.back().cells.empty()) return;
    unsuccessful_per_yaw.push_back(turns() ? UnsuccessfulSamples(y)
                                           : unsuccessful_sample_buffer_);
  }
  auto draw_cell = [&](int yaw) {
    const auto& [cells, cdf] = cells_per_yaw[yaw];
    const double r = RandomUniform(0, cdf.back());
    const auto it = std::upper_bound(cdf.begin(), cdf.end(), r);
    return cells[std::min<size_t>(it - cdf.begin(), cells.size() - 1)];
  };
  const double side_fraction =
      elastoplastic_sc3_options_.surface_side_fraction.value_or(0);
  const bool stratify =
      elastoplastic_sc3_options_.surface_sample_stratified.value_or(false);
  const auto acceptable = [&](const VectorXd& candidate, int yaw) {
    return !TouchesWall(candidate.head(3), true) &&
           SampleIsAcceptable(candidate, sampling_params_,
                              elastoplastic_sc3_options_,
                              unsuccessful_per_yaw[yaw]);
  };
  for (size_t s = 0; s < states->size(); s++) {
    VectorXd& state = states->at(s);
    const int yaw = state_yaws[s];
    const UseTool use_tool(turns() ? &tools_[yaw] : nullptr);
    const bool in_wall = TouchesWall(state.head(3), true);
    // T-047: the first sample is beside the dough, the second on top.
    const bool force_side = stratify && s == 0;
    const bool force_top = stratify && s == 1;
    if (force_side || (!force_top && RandomUniform(0, 1) >= fraction)) {
      if (!force_side && RandomUniform(0, 1) >= side_fraction && !in_wall) {
        continue;
      }
      for (int k = 0; k < sampling_params_.max_attempts; k++) {
        VectorXd candidate = state;
        candidate.head(3) = SideSurfaceSample(particles);
        if (acceptable(candidate, yaw)) {
          state = candidate;
          break;
        }
      }
      continue;
    }
    for (int attempt = 0; attempt < sampling_params_.max_attempts; attempt++) {
      const Vector2d xy =
          draw_cell(yaw) + kCell * Vector2d(RandomUniform(-0.5, 0.5),
                                         RandomUniform(-0.5, 0.5));
      const std::optional<double> z = contact_height(xy);
      if (!z.has_value()) continue;
      VectorXd candidate = state;
      candidate.head(3) << xy, *z + sampling_params_.sample_projection_clearance;
      if (acceptable(candidate, yaw)) {
        state = candidate;
        break;
      }
    }
  }
  if (turns()) {
    for (size_t s = 0; s < states->size(); s++) {
      const Vector3d q = states->at(s).head(3);
      yaw_of_location_[{q(0), q(1), q(2)}] = state_yaws[s];
    }
  }
}

void ElastoPlasticSC3Controller::RestGroundContacts(const VectorXd& x0,
                                                    int n_internal,
                                                    LCS* lcs) const {
  const double plane = shape_target_->lo()(2) +
                       std::max(0.0, reduced_model_params_
                                         .lcs_node_collision_radius);
  vector<std::pair<double, int>> order;
  for (int j = 0; j < n_hex_nodes_; j++) {
    order.emplace_back(x0(3 + 3 * j + 2), j);
  }
  std::sort(order.begin(), order.end());
  // How far each node starts above its rest height's plane.
  VectorXd offset = VectorXd::Constant(
      n_nodes_, std::max(0.0, particles_curr_.row(2).minCoeff() - plane));
  for (int k = 0; k < 4; k++) {
    offset(order[k].second) = std::max(0.0, order[k].first - plane);
  }
  const int n_external = lcs->num_lambdas() - 3 * n_internal;
  const MatrixXd& E = lcs->E()[0];
  vector<VectorXd> c = lcs->c();
  for (int r = 0; r < n_external; r++) {
    // Ground contacts of the dough: the EE's columns are empty.
    if (!E.row(r).head(3).isZero(1e-9)) continue;
    for (int j = 0; j < n_nodes_; j++) {
      // T-079: a node that starts inside a wall rests where it is.
      const Eigen::Vector2d g = E.row(r).segment(3 + 3 * j, 2);
      if (g.norm() > 1e-9) {
        double depth = 0;
        int axis;
        g.cwiseAbs().maxCoeff(&axis);
        for (const Eigen::AlignedBox3d& wall : walls_) {
          const Vector3d q = x0.segment(3 + 3 * j, 3);
          const double gap =
              (g(axis) > 0 ? q(axis) - wall.max()(axis)
                           : wall.min()(axis) - q(axis)) -
              std::max(0.0, reduced_model_params_.lcs_node_collision_radius);
          if (gap < 0 && gap > -0.5 * wall.sizes()(axis)) {
            depth = std::max(depth, -gap);
          }
        }
        for (VectorXd& ck : c) ck(r) += g.norm() * depth;
      }
      const double gap_gain = E(r, 3 + 3 * j + 2);
      if (std::abs(gap_gain) < 1e-9) continue;
      for (VectorXd& ck : c) ck(r) -= gap_gain * offset(j);
    }
  }
  lcs->set_c(c);
}

LCS ElastoPlasticSC3Controller::WithSprings(
    const LCS& lcs, const VectorXd& x0, const vector<double>& yield_forces,
    const Context<double>& context) const {
  const std::string& which = *reduced_model_params_.elastic_joints;
  DRAKE_THROW_UNLESS(which == "ninth" || which == "all");
  DRAKE_THROW_UNLESS(use_ninth_vertex_ && n_q_ == n_v_);
  const int n = yield_forces.size();
  const int slides = lcs.num_lambdas() - 2 * n;
  const double min_length =
      std::cbrt(reduced_model_params_.ninth_vertex_min_volume);
  vector<double> stiffness(n, 0);
  for (int j = (which == "all" ? 0 : n - 4); j < n; j++) {
    // The two nodes are those that the joint's direction acts on.
    const VectorXd J = lcs.E()[0].row(slides + 2 * j).tail(n_v_);
    vector<Vector3d> ends;
    for (int i = 0; i < n_nodes_; i++) {
      if (J.segment(3 + 3 * i, 3).norm() > 1e-6) {
        ends.push_back(x0.segment(3 + 3 * i, 3));
      }
    }
    DRAKE_THROW_UNLESS(ends.size() == 2);
    stiffness[j] =
        yield_forces[j] * reduced_model_params_.youngs_modulus /
        (reduced_model_params_.yield_stress *
         std::max((ends[0] - ends[1]).norm(), min_length));
  }
  MatrixXd M(n_v_, n_v_);
  plant_.CalcMassMatrix(context, &M);
  return WithElasticJoints(lcs, M, x0.head(n_q_), stiffness);
}

LCS ElastoPlasticSC3Controller::WithDentYield(
    const LCS& lcs, const vector<VectorXd>& x_ref) const {
  if (reduced_model_params_.elastic_joints.has_value()) return lcs;
  const Vector3d start = x_ref.front().head(3);
  const Vector3d travel = x_ref.back().head(3) - start;
  if (travel.norm() < 1e-3) return lcs;
  const Vector3d dir = travel.normalized();
  const double pressure = *reduced_model_params_.ninth_vertex_contact_pressure;
  VectorXd force(x_ref.size());  // [N], at the reference's knots
  for (size_t t = 0; t < x_ref.size(); t++) {
    force(t) = std::max(
        reduced_model_params_.ninth_vertex_min_yield.value_or(0.05),
        pressure *
            ToolContactArea(particles_curr_, x_ref[t].head(3), dir, tool()));
  }
  // The internal rows are [slack (n), slide +/- (2 n)]; p's joints are the
  // last 4.  A slack row is scale (yield + flow slack - sum(slide forces)).
  const int n = n_internal_pairs_;
  const int first = lcs.num_lambdas() - 3 * n;
  const int p_velocity = n_q_ + 3 + 3 * (n_nodes_ - 1);
  const MatrixXd& E = lcs.E()[0];
  const MatrixXd& F = lcs.F()[0];
  double along = 0;
  for (int j = n - 4; j < n; j++) {
    const int slide = first + n + 2 * j;
    const Vector3d d = E.row(slide).segment(p_velocity, 3);
    along += std::abs(d.normalized().dot(dir));
  }
  if (along < 1e-6) return lcs;
  LCS out = lcs;
  vector<VectorXd> c = lcs.c();
  const double steps_per_knot = lcs.dt() / dt_;
  for (size_t k = 0; k < c.size(); k++) {
    const double t = std::min((k + 1) * steps_per_knot, x_ref.size() - 1.0);
    const int i = std::min<int>(t, x_ref.size() - 2);
    const double f = force(i) + (t - i) * (force(i + 1) - force(i));
    for (int j = n - 4; j < n; j++) {
      const double scale = -F(first + j, first + n + 2 * j);
      c[k](first + j) = scale * f / along;
    }
  }
  out.set_c(c);
  return out;
}

std::pair<double, vector<VectorXd>>
ElastoPlasticSC3Controller::CalcCostFromPlan(
    C3CostComputationType cost_type, const c3::LCS& lcs_for_plan,
    const c3::LCS& lcs_for_cost, const c3::C3::CostMatrices& cost_mats,
    const vector<VectorXd>& x_desired, const vector<VectorXd>& x_plan,
    const vector<VectorXd>& u_plan, const bool& force_tracking_disabled,
    const bool& print_cost_breakdown,
    vector<vector<int>>* mode_guesses, bool dent_yield_applied) const {
  DRAKE_THROW_UNLESS(static_cast<int>(x_plan.size()) == N_ + 1);
  DRAKE_THROW_UNLESS(static_cast<int>(u_plan.size()) == N_);
  if (reduced_model_params_.ninth_vertex_contact_pressure.value_or(0) > 0 &&
      !dent_yield_applied) {
    return CalcCostFromPlan(
        cost_type, WithDentYield(lcs_for_plan, x_plan),
        WithDentYield(lcs_for_cost, x_plan), cost_mats, x_desired, x_plan,
        u_plan, force_tracking_disabled, print_cost_breakdown, mode_guesses,
        true);
  }
  // Initialize the cost-driving trajectories to match the plan.
  vector<VectorXd> XX = x_plan;
  vector<VectorXd> UU = u_plan;

  // Declare the matrices to use for cost computation.
  vector<MatrixXd> Q_cost = cost_mats.Q;
  vector<MatrixXd> R_cost = cost_mats.R;

  // Set a few more variables necessary for some of the cost types.
  auto simulate_config = c3::LCSSimulateConfig();
  simulate_config.regularized = true;
  simulate_config.min_exp = -8;
  simulate_config.mode_guesses = mode_guesses;
  simulate_config.fast_lemke =
      elastoplastic_sc3_options_.rollout_fast_lemke.value_or(false);

  // Compute the states and controls to use for cost computation, and change the
  // cost matrices if necessary.
  if (cost_type == C3CostComputationType::kSimLCS) {
    // Simulate the LCS from initial condition using the C3 plan's controls.
    XX = TrajectoryEvaluator::SimulateLCSOverTrajectory(
        x_plan[0], u_plan, lcs_for_plan, lcs_for_cost, simulate_config);

  } else if (cost_type == C3CostComputationType::kUseC3Plan) {
    // No need to do anything here.

  } else if (cost_type == C3CostComputationType::kSimLCSReplaceC3EEPlan) {
    // Simulate the LCS from initial condition using the C3 plan's controls.
    vector<VectorXd> XX_sim = TrajectoryEvaluator::SimulateLCSOverTrajectory(
        x_plan[0], u_plan, lcs_for_plan, lcs_for_cost, simulate_config);

    // Use the simulated object trajectories but the planned robot trajectory.
    for (int i = 0; i < N_ + 1; i++) {
      XX[i].segment(3, n_q_ - 3) = XX_sim[i].segment(3, n_q_ - 3);
      XX[i].segment(n_q_ + 3, n_v_ - 3) = XX_sim[i].segment(n_q_ + 3, n_v_ - 3);
    }

  } else if (cost_type == C3CostComputationType::kSimImpedance) {
    // Simulate PD with feedforward control using the C3 plan's states and
    // controls from the initial condition.
    auto [XX_sim, UU_sim] = TrajectoryEvaluator::SimulatePDControlWithLCS(
        x_plan, UU, Kp_for_cost_, Kd_for_cost_, lcs_for_plan, lcs_for_cost,
        !force_tracking_disabled, simulate_config);
    XX = XX_sim;
    UU = UU_sim;

  } else if (cost_type == C3CostComputationType::kSimImpedanceReplaceC3EEPlan) {
    // Simulate PD with feedforward control using the C3 plan's states and
    // controls from the initial condition.
    auto [XX_sim, UU_sim] = TrajectoryEvaluator::SimulatePDControlWithLCS(
        x_plan, UU, Kp_for_cost_, Kd_for_cost_, lcs_for_plan, lcs_for_cost,
        !force_tracking_disabled, simulate_config);
    UU = UU_sim;

    // Use the simulated object trajectories but the planned robot trajectory.
    for (int i = 0; i < N_ + 1; i++) {
      XX[i].segment(3, n_q_ - 3) = XX_sim[i].segment(3, n_q_ - 3);
      XX[i].segment(n_q_ + 3, n_v_ - 3) = XX_sim[i].segment(n_q_ + 3, n_v_ - 3);
    }

  } else if (cost_type == C3CostComputationType::kSimImpedanceObjectCostOnly) {
    // Simulate PD with feedforward control using the C3 plan's states and
    // controls from the initial condition.
    auto [XX_sim, UU_sim] = TrajectoryEvaluator::SimulatePDControlWithLCS(
        x_plan, UU, Kp_for_cost_, Kd_for_cost_, lcs_for_plan, lcs_for_cost,
        !force_tracking_disabled, simulate_config);
    XX = XX_sim;
    UU = UU_sim;

    // Set R and the robot portion of the Q matrix to zero so that only the
    // object state errors contribute to cost.
    for (int i = 0; i < N_ + 1; i++) {
      Q_cost[i].block(0, 0, 3, 3) *= 0.0;
      Q_cost[i].block(n_q_, n_q_, 3, 3) *= 0.0;
      if (i < N_) {
        R_cost[i] *= 0.0;
      }
    }
  }

  // Compute the cost.
  // T-006/T-007: the cost that ranks samples must be comparable across
  // samples, but p is a different material point (with a different target)
  // in every sample.  Leave p out until a shape distance replaces node costs.
  double shape_cost = 0;
  if (shape_ranking_cost_scale_ > 0) {
    // T-008: the shape error replaces all node position terms (p's too).
    shape_cost = ShapeRankingCost(XX, Q_cost);
    for (auto& Q : Q_cost) {
      Q.block(3, 0, n_q_ - 3, n_x_).setZero();
      Q.block(0, 3, n_x_, n_q_ - 3).setZero();
    }
  }
  if (use_ninth_vertex_) {
    const int p_pos = 3 + 3 * n_hex_nodes_;
    const int p_vel = n_q_ + 3 + 3 * n_hex_nodes_;
    for (auto& Q : Q_cost) {
      Q.block(p_pos, 0, 3, n_x_).setZero();
      Q.block(0, p_pos, n_x_, 3).setZero();
      Q.block(p_vel, 0, 3, n_x_).setZero();
      Q.block(0, p_vel, n_x_, 3).setZero();
    }
  }
  double cost = shape_cost + TrajectoryEvaluator::ComputeQuadraticTrajectoryCost(
                                 XX, x_desired, Q_cost, UU, R_cost);

  if (print_cost_breakdown) {
    std::cout << "===== NEW COST BREAKDOWN =====" << std::endl;
    // Errors
    MatrixXd Q_identity = MatrixXd::Identity(n_x_, n_x_);
    double error_contrib_ee_pos =
        TrajectoryEvaluator::ComputeQuadraticTrajectoryCost(0, 3, XX, x_desired,
                                                            Q_identity);
    double error_contrib_ee_vel =
        TrajectoryEvaluator::ComputeQuadraticTrajectoryCost(
            n_q_, n_q_ + 3, XX, x_desired, Q_identity);

    double error_contrib_obj_pos =
        TrajectoryEvaluator::ComputeQuadraticTrajectoryCost(
            3, n_q_ - 3, XX, x_desired, Q_identity);
    double error_contrib_obj_vel =
        TrajectoryEvaluator::ComputeQuadraticTrajectoryCost(
            n_v_ + 3, n_v_ - 3, XX, x_desired, Q_identity);

    // Costs
    double cost_contrib_ee_pos =
        TrajectoryEvaluator::ComputeQuadraticTrajectoryCost(0, 3, XX, x_desired,
                                                            Q_cost);
    double cost_contrib_ee_vel =
        TrajectoryEvaluator::ComputeQuadraticTrajectoryCost(n_q_, n_q_ + 3, XX,
                                                            x_desired, Q_cost);
    double cost_contrib_u =
        TrajectoryEvaluator::ComputeQuadraticTrajectoryCost(UU, R_cost);

    double cost_contrib_obj_pos =
        TrajectoryEvaluator::ComputeQuadraticTrajectoryCost(3, n_q_ - 3, XX,
                                                            x_desired, Q_cost);
    double cost_contrib_obj_vel =
        TrajectoryEvaluator::ComputeQuadraticTrajectoryCost(
            n_v_ + 3, n_v_ - 3, XX, x_desired, Q_cost);

    std::cout << "Error breakdown" << std::endl;
    std::cout << "\t total error contribution from x_ee: "
              << error_contrib_ee_pos << std::endl;
    std::cout << "\t total error contribution from x_obj: "
              << error_contrib_obj_pos << std::endl;
    std::cout << "\t total error contribution from v_ee: "
              << error_contrib_ee_vel << std::endl;
    std::cout << "\t total error contribution from v_obj: "
              << error_contrib_obj_vel << std::endl;

    std::cout << "\nCOST BREAKDOWN" << std::endl;
    std::cout << "\t total cost contribution from x_ee: " << cost_contrib_ee_pos
              << std::endl;
    std::cout << "\t total cost contribution from x_obj: "
              << cost_contrib_obj_pos << std::endl;
    std::cout << "\t total cost contribution from v_ee: " << cost_contrib_ee_vel
              << std::endl;
    std::cout << "\t total cost contribution from v_obj: "
              << cost_contrib_obj_vel << std::endl;
    std::cout << "\t total cost contribution from u: " << cost_contrib_u
              << std::endl;

    std::cout << "\t total cost is: " << cost << std::endl;
    std::cout << "\t total cost object terms only is : "
              << cost_contrib_obj_pos + cost_contrib_obj_vel << std::endl;
    std::cout << "\n\n";
  }

  std::pair<double, vector<VectorXd>> ret(cost, XX);
  return ret;
}

std::pair<vector<LCS>, vector<LCS>>
ElastoPlasticSC3Controller::CreateLCSObjectsForSamples(
    const vector<VectorXd>& candidate_states,
    const drake::VectorX<double>& x_lcs_curr,
    const vector<vector<SortedPair<GeometryId>>>& internal_contact_pairs,
    const vector<vector<double>>& yield_forces,
    const vector<double>& ninth_vertex_masses,
    const ElastoPlasticLCSFactoryOptions& eplcs_factory_options) const {
  // Build the LCS candidates.
  const int num_total_samples = candidate_states.size();
  vector<std::optional<LCS>> built(num_total_samples);
  vector<std::optional<LCS>> built_for_cost(num_total_samples);

  // Builds sample i's two LCSs in the given contexts, which must not be in use
  // by another thread.
  auto build_sample = [&](int i, Context<double>* context,
                          Context<drake::AutoDiffXd>* context_ad) {
    // Context needs to be updated to create the LCS objects.
    UpdateContext(n_q_, n_v_, n_u_, plant_, context, plant_ad_, context_ad,
                  candidate_states[i]);
    if (!ninth_vertex_masses.empty()) {
      SetNodeMass(n_nodes_ - 1, ninth_vertex_masses.at(i), context, context_ad);
    }

    // Resolve external contact pairs and create the LCS.
    const auto& contact_pairs =
        turns() ? contact_pairs_per_yaw_.at(sample_yaws_.at(i)) : contact_pairs_;
    vector<SortedPair<GeometryId>> resolved_external_contact_pairs =
        GetResolvedContactPairs(
            plant_, *context, contact_pairs,
            elastoplastic_sc3_options_.resolve_contacts_to,
            elastoplastic_sc3_options_.num_friction_directions_per_contact
                .value(),
            verbose_);
    built[i] =
        ElastoPlasticLCSFactory(plant_, *context, plant_ad_, *context_ad,
                                resolved_external_contact_pairs,
                                internal_contact_pairs.at(i),
                                yield_forces.at(i), eplcs_factory_options)
            .GenerateLCS();

    // Create different LCS objects for cost calculation.
    vector<SortedPair<GeometryId>> resolved_external_contact_pairs_for_cost =
        GetResolvedContactPairs(
            plant_, *context, contact_pairs,
            elastoplastic_sc3_options_.resolve_contacts_to_for_cost,
            elastoplastic_sc3_options_.num_friction_directions_per_contact
                .value(),
            verbose_);
    ElastoPlasticLCSFactoryOptions eplcs_factory_options_for_cost =
        eplcs_factory_options;
    eplcs_factory_options_for_cost.SetLCSFactoryOptionsFromBase(
        eplcs_factory_options);
    eplcs_factory_options_for_cost.N =
        N_ * elastoplastic_sc3_options_.lcs_dt_resolution;
    eplcs_factory_options_for_cost.dt =
        dt_ / elastoplastic_sc3_options_.lcs_dt_resolution;
    eplcs_factory_options_for_cost.num_contacts =
        resolved_external_contact_pairs_for_cost.size();
    eplcs_factory_options_for_cost.spring_stiffness = 0.0;
    eplcs_factory_options_for_cost.num_friction_directions_per_contact =
        elastoplastic_sc3_options_.num_friction_directions_per_contact_for_cost;
    eplcs_factory_options_for_cost.mu_per_contact =
        elastoplastic_sc3_options_.mu_for_cost;
    eplcs_factory_options_for_cost.planar_normal_direction =
        elastoplastic_sc3_options_.planar_normal_direction;
    built_for_cost[i] =
        ElastoPlasticLCSFactory(plant_, *context, plant_ad_, *context_ad,
                                resolved_external_contact_pairs_for_cost,
                                internal_contact_pairs.at(i),
                                yield_forces.at(i),
                                eplcs_factory_options_for_cost)
            .GenerateLCS();
    if (elastoplastic_sc3_options_.rest_ground_contacts.value_or(false)) {
      const int n_internal = internal_contact_pairs.at(i).size();
      RestGroundContacts(candidate_states[i], n_internal, &*built[i]);
      RestGroundContacts(candidate_states[i], n_internal, &*built_for_cost[i]);
    }
    if (rigid_support()) {
      MatrixXd M(n_v_, n_v_);
      plant_.CalcMassMatrix(*context, &M);
      const MatrixXd S = RigidSupportBasis(candidate_states[i].head(n_q_), 1,
                                           n_hex_nodes_);
      for (auto* system : {&built[i], &built_for_cost[i]}) {
        *system = WithRigidSupport(**system, M, S);
      }
    }
    if (reduced_model_params_.elastic_joints.has_value()) {
      for (auto* system : {&built[i], &built_for_cost[i]}) {
        *system = WithSprings(**system, candidate_states[i], yield_forces.at(i),
                              *context);
      }
    }
  };

  if (lcs_thread_contexts_.empty()) {
    for (int i = 0; i < num_total_samples; i++) {
      build_sample(i, context_, context_ad_);
    }
  } else {
    // T-053: one pair of contexts per thread, with the current node masses (the
    // only context parameters this controller changes).
    for (auto& [context, context_ad] : lcs_thread_contexts_) {
      for (int node = 0; node < n_nodes_; node++) {
        SetNodeMass(node,
                    plant_.get_body(node_body_indices_[node]).get_mass(*context_),
                    context, context_ad);
      }
    }
#pragma omp parallel for num_threads(lcs_thread_contexts_.size()) \
    schedule(dynamic, 1)
    for (int i = 0; i < num_total_samples; i++) {
      auto& [context, context_ad] =
          lcs_thread_contexts_[omp_get_thread_num()];
      build_sample(i, context, context_ad);
    }
  }

  vector<LCS> lcs_candidates;
  vector<LCS> lcs_candidates_for_cost;
  for (int i = 0; i < num_total_samples; i++) {
    lcs_candidates.push_back(std::move(*built[i]));
    lcs_candidates_for_cost.push_back(std::move(*built_for_cost[i]));
  }

  // Reset the context to the current lcs state.
  UpdateContext(n_q_, n_v_, n_u_, plant_, context_, plant_ad_, context_ad_,
                x_lcs_curr);
  if (!ninth_vertex_masses.empty()) {
    // Back to p's mass for the current EE location (sample 0).
    SetNodeMass(n_nodes_ - 1,
                ninth_vertex_masses.at(SampleIndex::kCurrentLocation));
  }

  // T-022 diagnostics: with DEFORM_LCS_DUMP_DIR set, write the current
  // location's LCS (first knot) and state to <dir>/lcs_<k>.txt, one file per
  // plan, as "name rows cols" headers followed by row-major values.
  if (const char* dump_dir = std::getenv("DEFORM_LCS_DUMP_DIR")) {
    static int dump_count = 0;
    const LCS& L = lcs_candidates.at(SampleIndex::kCurrentLocation);
    std::ofstream f(std::string(dump_dir) + "/lcs_" +
                    std::to_string(dump_count++) + ".txt");
    f.precision(17);
    auto put = [&f](const std::string& name, const MatrixXd& M) {
      f << name << " " << M.rows() << " " << M.cols() << "\n";
      for (int r = 0; r < M.rows(); r++) {
        for (int c = 0; c < M.cols(); c++) f << M(r, c) << " ";
        f << "\n";
      }
    };
    put("x0", candidate_states.at(SampleIndex::kCurrentLocation));
    put("n_internal",
        MatrixXd::Constant(
            1, 1,
            internal_contact_pairs.at(SampleIndex::kCurrentLocation).size()));
    put("dt", MatrixXd::Constant(1, 1, L.dt()));
    put("A", L.A()[0]);
    put("B", L.B()[0]);
    put("D", L.D()[0]);
    put("d", L.d()[0]);
    put("E", L.E()[0]);
    put("F", L.F()[0]);
    put("H", L.H()[0]);
    put("c", L.c()[0]);
  }

  if (verbose_) {
    // Print the LCS matrices for verbose inspection.
    LCS verbose_lcs = lcs_candidates.at(SampleIndex::kCurrentLocation);
    std::cout << "A: " << std::endl;
    std::cout << verbose_lcs.A()[0] << std::endl;
    std::cout << "B: " << std::endl;
    std::cout << verbose_lcs.B()[0] << std::endl;
    std::cout << "D: " << std::endl;
    std::cout << verbose_lcs.D()[0] << std::endl;
    std::cout << "d: " << std::endl;
    std::cout << verbose_lcs.d()[0] << std::endl;
    std::cout << "E: " << std::endl;
    std::cout << verbose_lcs.E()[0] << std::endl;
    std::cout << "F: " << std::endl;
    std::cout << verbose_lcs.F()[0] << std::endl;
    std::cout << "H: " << std::endl;
    std::cout << verbose_lcs.H()[0] << std::endl;
    std::cout << "c: " << std::endl;
    std::cout << verbose_lcs.c()[0] << std::endl;
  }

  return std::make_pair(lcs_candidates, lcs_candidates_for_cost);
}

void ElastoPlasticSC3Controller::PruneOutdatedSamplesFromBuffer(
    const VectorXd& x_lcs, int* num_in_buffer, MatrixXd* sample_buffer,
    VectorXd* sample_costs_buffer, const double& pos_error_sample_retention,
    [[maybe_unused]] const double& ang_error_sample_retention) const {
  (void)ang_error_sample_retention;  // Unused; network nodes are 3D only.

  int n_buffer_length = sample_costs_buffer->size();

  // Get elastoplastic network node locations, both current and from the
  // buffer.
  vector<Eigen::Array<bool, Eigen::Dynamic, 1>> mask_satisfies_pos;
  for (int i = 0; i < n_hex_nodes_; i++) {
    Vector3d node_curr = x_lcs.segment(3 + 3 * i, 3);
    MatrixXd node_buffer =
        sample_buffer->block(0, 3 + 3 * i, n_buffer_length, 3);

    // Compute the linear difference.
    MatrixXd pos_deltas = node_buffer.rowwise() - node_curr.transpose();
    VectorXd distances = pos_deltas.rowwise().norm();
    mask_satisfies_pos.push_back(distances.array() <
                                 pos_error_sample_retention);
  }

  // T-042: also outdated once the dough closest to the sample's EE is no longer
  // where it was (a press there dents the dough without moving the nodes).
  const double local_tol =
      elastoplastic_sc3_options_.sample_buffer_local_retention.value_or(0);
  if (local_tol > 0 && use_ninth_vertex_ && particles_curr_.cols() > 0) {
    Eigen::Array<bool, Eigen::Dynamic, 1> same(n_buffer_length);
    for (int i = 0; i < n_buffer_length; i++) {
      same[i] = true;
      if (i >= *num_in_buffer) continue;
      const Vector3d ee = sample_buffer->row(i).head(3).transpose();
      const Vector3d p =
          sample_buffer->row(i).segment(3 + 3 * n_hex_nodes_, 3).transpose();
      Eigen::Index nearest;
      (particles_curr_.colwise() - ee).colwise().squaredNorm().minCoeff(
          &nearest);
      same[i] = (particles_curr_.col(nearest) - p).norm() < local_tol;
    }
    mask_satisfies_pos.push_back(same);
  }

  // Keep buffer if none of nodes moved.
  int retained_count = 0;
  MatrixXd retained_samples = MatrixXd::Zero(n_buffer_length, n_q_);
  VectorXd retained_costs = -1 * VectorXd::Ones(n_buffer_length);
  for (int i = 0; i < *num_in_buffer; i++) {
    bool keep = true;
    for (size_t j = 0; j < mask_satisfies_pos.size(); j++) {
      if (!mask_satisfies_pos.at(j)[i]) {
        keep = false;
        break;
      }
    }
    if (keep) {
      retained_samples.row(retained_count) = sample_buffer->row(i);
      retained_costs[retained_count] = (*sample_costs_buffer)[i];
      retained_count++;
    }
    if ((*sample_costs_buffer)[i] < 0) {
      break;
    }
  }
  *num_in_buffer = retained_count;
  *sample_buffer = retained_samples;
  *sample_costs_buffer = retained_costs;
}

void ElastoPlasticSC3Controller::KeepTrackOfC3ModeProgress(
    const drake::VectorX<double>& x_lcs_curr,
    const BasicVector<double>& x_lcs_final_des, bool& met_minimum_progress,
    const bool& print_current_node_cost) const {
  bool updated_cost = false;
  bool updated_config_cost = false;
  bool updated_error = false;
  double cost_progress_fraction = -INFINITY;  // Negative means progress.

  // Accumulate configuration costs across all deformable nodes.
  const int n_hex_q = 3 * n_hex_nodes_;  // p (T-006) excluded
  VectorXd node_error_vec = x_lcs_curr.segment(3, n_hex_q) -
                            x_lcs_final_des.get_value().segment(3, n_hex_q);
  double curr_node_cost = node_error_vec.transpose() *
                          Q_[0].block(3, 3, n_hex_q, n_hex_q) *
                          node_error_vec;

  // Check for progress along different metrics.
  if ((all_sample_costs_[SampleIndex::kCurrentLocation] < lowest_cost_) ||
      (lowest_cost_ == -1.0)) {
    lowest_cost_ = all_sample_costs_[SampleIndex::kCurrentLocation];
    updated_cost = true;
  }
  if ((curr_node_cost < lowest_node_current_cost_) ||
      (lowest_node_current_cost_ == -1.0)) {
    lowest_node_current_cost_ = curr_node_cost;
    updated_config_cost = true;
  }
  if ((current_node_error_ < lowest_node_error_) ||
      (lowest_node_error_ == -1.0)) {
    lowest_node_error_ = current_node_error_;
    updated_error = true;
  }

  // So that the SamplingC3Controller::OutputDebug can report the node costs,
  // set these variables too.
  current_position_error_ = current_node_error_;
  lowest_pos_and_rot_current_cost_ = lowest_node_current_cost_;
  lowest_position_error_ = lowest_node_error_;

  // One of the progress metrics requires a history of object
  // configuration costs.  Maintain this history and check for progress.
  node_cost_history_.push(curr_node_cost);
  int max_history_length = progress_params_.progress_enforced_over_n_loops;
  if (node_cost_history_.size() > max_history_length) {
    node_cost_history_.pop();
  }
  // Check for progress if the history is full.
  if (node_cost_history_.size() == max_history_length) {
    // Note:  front() is the oldest cost, back() is the most recent.
    cost_progress_fraction =  // Negative means progress.
        ((node_cost_history_.back() - node_cost_history_.front()) /
         node_cost_history_.front());
  }

  if (print_current_node_cost) {
    std::cout << "Current node cost: " << curr_node_cost << std::endl;
  }

  // Keep track of how many control loops have passed since the best seen
  // progress metric in this mode.
  ProgressMetric progress_metric = progress_params_.track_c3_progress_via;
  if (((progress_metric == ProgressMetric::kC3Cost) && updated_cost) ||
      ((progress_metric == ProgressMetric::kConfigCost) &&
       updated_config_cost) ||
      ((progress_metric == ProgressMetric::kPosOrRotCost) && updated_error)) {
    best_progress_steps_ago_ = 0;
  } else {
    best_progress_steps_ago_++;
  }

  // Detect if progress was sufficient according to progress metric.
  int num_control_loops_to_wait = progress_params_.num_control_loops_to_wait;
  if (progress_metric == ProgressMetric::kConfigCostDrop) {
    if (cost_progress_fraction >
        -progress_params_.progress_enforced_cost_drop) {
      met_minimum_progress = false;
    }
  } else if (best_progress_steps_ago_ > num_control_loops_to_wait) {
    met_minimum_progress = false;
  }
  // Regression guard (T-027): a C3 segment that makes the node cost clearly
  // worse is cut off at once instead of after the whole progress window.
  if (progress_params_.max_c3_cost_increase_frac.has_value() &&
      progress_params_.max_c3_cost_increase_frac.value() > 0 &&
      lowest_node_current_cost_ > 0 &&
      curr_node_cost >
          (1.0 + progress_params_.max_c3_cost_increase_frac.value()) *
              lowest_node_current_cost_) {
    if (met_minimum_progress) {
      std::cout << "C3 made the node cost " << curr_node_cost / lowest_node_current_cost_
                << "x its segment minimum" << std::endl;
    }
    met_minimum_progress = false;
  }
}

void ElastoPlasticSC3Controller::ResetProgressMetrics() const {
  lowest_cost_ = -1.0;
  lowest_node_current_cost_ = -1.0;
  lowest_node_error_ = -1.0;
  best_progress_steps_ago_ = 0;
  plan_holds_streak_ = 0;  // T-035
  // Clear the stored history of object configuration costs.
  while (!node_cost_history_.empty()) {
    node_cost_history_.pop();
  }
}

std::pair<vector<SortedPair<GeometryId>>, vector<double>>
ElastoPlasticSC3Controller::GetCurrentElastoPlasticProperties(
    const dairlib::lcmt_elastoplastic_network& elastoplastic_network_lcmt)
    const {
  DRAKE_DEMAND(elastoplastic_network_lcmt.num_points == n_nodes_);

  // Extract the appropriate internal contact pairs and yield forces.
  int n_connections = elastoplastic_network_lcmt.num_connections;
  DRAKE_DEMAND(rigid_support() || 3 * n_connections == n_lambda_internal_);
  vector<SortedPair<GeometryId>> internal_contact_pairs;
  vector<double> yield_forces(n_connections);
  vector<double> spring_constants(
      n_connections);  // TODO @bibit:  unused until more
                       // deformation models are implemented
  for (int i = 0; i < n_connections; i++) {
    GeometryId geom_1 = internal_contact_geometries_.at(
        elastoplastic_network_lcmt.connections.at(i)[0]);
    GeometryId geom_2 = internal_contact_geometries_.at(
        elastoplastic_network_lcmt.connections.at(i)[1]);
    internal_contact_pairs.push_back(SortedPair<GeometryId>(geom_1, geom_2));
    yield_forces[i] = elastoplastic_network_lcmt.yield_forces.at(i);
    spring_constants[i] = elastoplastic_network_lcmt.spring_constants.at(i);
  }

  return std::make_pair(internal_contact_pairs, yield_forces);
}

void ElastoPlasticSC3Controller::SetNodeMasses(
    const dairlib::lcmt_elastoplastic_network& elastoplastic_network_lcmt)
    const {
  for (int i = 0; i < n_nodes_; i++) {
    double node_mass = elastoplastic_network_lcmt.node_masses.at(i);
    plant_.get_body(node_body_indices_[i]).SetMass(context_, node_mass);
    plant_ad_.get_body(node_body_indices_[i])
        .SetMass(context_ad_, drake::AutoDiffXd(node_mass));
  }
}

void ElastoPlasticSC3Controller::SetNodeMass(int node, double mass) const {
  SetNodeMass(node, mass, context_, context_ad_);
}

void ElastoPlasticSC3Controller::SetNodeMass(
    int node, double mass, drake::systems::Context<double>* context,
    drake::systems::Context<drake::AutoDiffXd>* context_ad) const {
  plant_.get_body(node_body_indices_[node]).SetMass(context, mass);
  plant_ad_.get_body(node_body_indices_[node])
      .SetMass(context_ad, drake::AutoDiffXd(mass));
}

void ElastoPlasticSC3Controller::AttachNinthVertexToSamples(
    const Eigen::Matrix3Xd& particles, const VectorXd& x_lcs_curr,
    vector<VectorXd>* candidate_states,
    vector<vector<SortedPair<GeometryId>>>* internal_contact_pairs,
    vector<vector<double>>* yield_forces, vector<double>* ninth_vertex_masses,
    vector<Vector3d>* ninth_vertex_targets) const {
  DRAKE_DEMAND(use_ninth_vertex_ && ninth_vertex_topology_.has_value());
  const int num_samples = candidate_states->size();
  const int p_node = n_nodes_ - 1;
  Eigen::Matrix3Xd hex_nodes(3, n_hex_nodes_);
  for (int i = 0; i < n_hex_nodes_; i++) {
    hex_nodes.col(i) = x_lcs_curr.segment(3 + 3 * i, 3);
  }
  ninth_vertex_masses->assign(num_samples, 0.0);
  ninth_vertex_targets->assign(num_samples, Vector3d::Zero());
  for (int s = 0; s < num_samples; s++) {
    const UseTool use_tool(SampleTool(s));  // T-091
    VectorXd& state = candidate_states->at(s);
    const Vector3d ee = state.head(3);
    const NinthVertexAttachment attachment =
        AttachNinthVertex(
            *ninth_vertex_topology_, hex_nodes, particles, ee,
            reduced_model_params_.ninth_vertex_softness.value_or(0), tool());
    // T-090: from here on, the point of the tool's axis that p is closest to.
    const Vector3d tool_point =
        tool().is_sphere() ? ee : attachment.tool_point;
    NinthVertexConnections connections = NinthVertexDynamics(
        attachment, hex_nodes, reduced_model_params_.youngs_modulus,
        reduced_model_params_.yield_stress, reduced_model_params_.density,
        reduced_model_params_.ninth_vertex_min_volume,
        reduced_model_params_.ninth_vertex_min_mass,
        reduced_model_params_.spring_constant_method);
    if (reduced_model_params_.ninth_vertex_dent_yield.value_or(0) > 0) {
      ApplyNinthVertexDentJoints(
          attachment, hex_nodes,
          reduced_model_params_.ninth_vertex_dent_yield.value(),
          reduced_model_params_.youngs_modulus,
          reduced_model_params_.yield_stress,
          std::cbrt(reduced_model_params_.ninth_vertex_min_volume),
          &connections);
    }
    state.segment(3 + 3 * p_node, 3) = attachment.p;
    state.segment(n_q_ + 3 + 3 * p_node, 3).setZero();

    // The network's p connections are its last 4 (NinthVertexAugmenter).
    auto& pairs = internal_contact_pairs->at(s);
    auto& forces = yield_forces->at(s);
    DRAKE_DEMAND(pairs.size() >= 4 && pairs.size() == forces.size());
    const int first = pairs.size() - 4;
    for (int k = 0; k < 4; k++) {
      pairs[first + k] = SortedPair<GeometryId>(
          internal_contact_geometries_.at(connections.nodes[k]),
          internal_contact_geometries_.at(p_node));
      forces[first + k] = connections.yield_forces[k];
    }
    if (rigid_support()) {  // T-109: only p's joints are left
      pairs.erase(pairs.begin(), pairs.begin() + first);
      forces.erase(forces.begin(), forces.begin() + first);
    }
    ninth_vertex_masses->at(s) = connections.mass;
    ninth_vertex_targets->at(s) =
        shape_target_->ClosestSurfacePoint(tool_point);
    // T-078: p on top of the dough goes to where the EE would touch the target
    // straight below (the closest point is often the rim beside a groove).
    if (elastoplastic_sc3_options_.ninth_vertex_target_below_ee.value_or(
            false) &&
        (tool_point - attachment.p).normalized()(2) > 0.5) {
      const std::optional<double> floor = PressFloorZ(ee(0), ee(1));
      if (floor.has_value()) {
        ninth_vertex_targets->at(s) =
            Vector3d(tool_point(0), tool_point(1), *floor - ee_radius_);
      }
    } else if (elastoplastic_sc3_options_.ninth_vertex_side_goal_depth
                   .has_value() &&
               (tool_point - attachment.p).normalized()(2) <= 0.5) {
      Vector3d& goal = ninth_vertex_targets->at(s);
      Vector3d inward = attachment.p - tool_point;
      inward(2) = 0;
      goal += *elastoplastic_sc3_options_.ninth_vertex_side_goal_depth *
              inward / std::max(inward.norm(), 1e-6);
      goal(2) = attachment.p(2);
    }
  }
}

double ElastoPlasticSC3Controller::LearnedCost(const vector<VectorXd>& x_ref,
                                               const vector<VectorXd>& u_ref,
                                               double q_node) const {
  Eigen::Matrix3Xd predicted = particles_curr_;
  if (!x_ref.empty()) {
    Eigen::Matrix3Xd path(3, x_ref.size());
    for (size_t k = 0; k < x_ref.size(); k++) path.col(k) = x_ref[k].head(3);
    Vector3d force = Vector3d::Zero();
    for (const VectorXd& u : u_ref) force += u.head(3) / u_ref.size();
    predicted += particle_net_->Predict(particles_curr_, particle_neighbors_,
                                        path, force);
  }
  StopAtWalls(walls_, particles_curr_, &predicted);
  double error = shape_target_->ParticleDistance(predicted);
  if (full_shape_centroid_weight_ > 0) {
    const Vector2d centroid = predicted.topRows(2).rowwise().mean();
    error += full_shape_centroid_weight_ *
             (centroid - target_centroid_).squaredNorm();
  }
  return (N_ + 1) * shape_ranking_cost_scale_ * n_hex_nodes_ * q_node * error;
}

double ElastoPlasticSC3Controller::ShapeRankingCost(
    const vector<VectorXd>& XX, const vector<MatrixXd>& Q_cost) const {
  DRAKE_DEMAND(shape_target_.has_value() &&
               ninth_vertex_topology_.has_value());
  DRAKE_DEMAND(XX.size() == Q_cost.size());
  double cost = 0;
  Eigen::Matrix3Xd hex_nodes(3, n_hex_nodes_);
  Eigen::Matrix3Xd hex_nodes_start(3, n_hex_nodes_), ee_path(3, XX.size());
  for (size_t t = 0; t < XX.size(); t++) {
    for (int i = 0; i < n_hex_nodes_; i++) {
      hex_nodes.col(i) = XX[t].segment(3 + 3 * i, 3);
    }
    if (full_shape_ranking_cost_) {
      // T-056: the observed particles, moved as the rollout predicts.
      if (t == 0) hex_nodes_start = hex_nodes;
      ee_path.col(t) = XX[t].head(3);
      double weight = 1;
      if (full_shape_terminal_cost_) {
        if (t + 1 < XX.size()) continue;
        weight = XX.size();
      }
      Vector2d centroid;
      double error = PredictedShapeError(
          hex_nodes_start,
          full_shape_node_motion_ ? hex_nodes : hex_nodes_start,
          ee_path.leftCols(t + 1), &centroid);
      if (full_shape_centroid_weight_ > 0) {
        error += full_shape_centroid_weight_ *
                 (centroid - target_centroid_).squaredNorm();
      }
      cost += weight * shape_ranking_cost_scale_ * n_hex_nodes_ *
              Q_cost[t](3, 3) * error;
      continue;
    }
    Vector3d p;
    if (use_ninth_vertex_) p = XX[t].segment(3 + 3 * n_hex_nodes_, 3);
    const double distance = shape_target_->ShapeDistance(
        ReducedSurfaceTriangles(*ninth_vertex_topology_, hex_nodes,
                                use_ninth_vertex_ ? &p : nullptr));
    cost += shape_ranking_cost_scale_ * n_hex_nodes_ * Q_cost[t](3, 3) *
            distance;
  }
  return cost;
}

}  // namespace systems
}  // namespace dairlib
