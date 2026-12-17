#include "LLM_c3_controller.h"

#include <algorithm>
#include <cmath>
#include <ctime>
#include <iostream>
#include <set>
#include <thread>
#include <utility>

#include <Eigen/Dense>

#include "c3/core/c3_miqp.h"
#include "c3/core/c3_plus.h"
#include "c3/core/c3_qp.h"
#include "systems/controllers/contact_pair_selection.h"
#include "c3/core/lcs.h"
#include "c3/multibody/lcs_factory.h"
#include "c3/multibody/geom_geom_collider.h"
#include "systems/controllers/end_effector_tilt.h"
#include "common/quaternion_error_hessian.h"
#include "dairlib/lcmt_radio_out.hpp"
#include "examples/sampling_c3/reposition.h"
#include "multibody/multibody_utils.h"

#include "drake/common/text_logging.h"
#include "drake/common/trajectories/piecewise_polynomial.h"
#include "drake/math/rotation_matrix.h"
#include "drake/multibody/plant/multibody_plant.h"

namespace dairlib {

using c3::C3;
using c3::C3MIQP;
using c3::C3Plus;
using c3::C3QP;
using c3::LCS;
using c3::multibody::LCSContactDescription;
using c3::multibody::LCSFactory;
using c3::systems::C3Output;
using drake::AutoDiffXd;
using drake::SortedPair;
using drake::geometry::GeometryId;
using drake::multibody::ModelInstanceIndex;
using drake::multibody::MultibodyPlant;
using drake::systems::BasicVector;
using drake::systems::Context;
using drake::systems::DiscreteValues;
using drake::trajectories::PiecewisePolynomial;
using Eigen::AngleAxisd;
using Eigen::Array;
using Eigen::Dynamic;
using Eigen::Matrix3d;
using Eigen::MatrixXd;
using Eigen::MatrixXf;
using Eigen::Quaterniond;
using Eigen::RowVectorXd;
using Eigen::seqN;
using Eigen::Vector2d;
using Eigen::Vector3d;
using Eigen::Vector4d;
using Eigen::VectorXd;
using Eigen::VectorXf;
using std::vector;
using systems::TimestampedVector;

namespace systems {

LLMC3Controller::LLMC3Controller(
    MultibodyPlant<double>& plant, Context<double>* context,
    MultibodyPlant<AutoDiffXd>& plant_ad, Context<AutoDiffXd>* context_ad,
    const vector<vector<SortedPair<GeometryId>>>& contact_geoms,
    SamplingC3ControllerParams controller_params, bool verbose)
    : LLMC3Controller(plant, context, plant_ad, context_ad, contact_geoms,
                      std::move(controller_params), 1, verbose) {}

LLMC3Controller::LLMC3Controller(
    MultibodyPlant<double>& plant, Context<double>* context,
    MultibodyPlant<AutoDiffXd>& plant_ad, Context<AutoDiffXd>* context_ad,
    const vector<vector<SortedPair<GeometryId>>>& contact_geoms,
    SamplingC3ControllerParams controller_params, int num_end_effectors,
    bool verbose)
    : LLMC3Controller(plant, context, plant_ad, context_ad, contact_geoms,
                      std::move(controller_params), num_end_effectors,
                      3 * num_end_effectors, false, verbose) {}

LLMC3Controller::LLMC3Controller(
    MultibodyPlant<double>& plant, Context<double>* context,
    MultibodyPlant<AutoDiffXd>& plant_ad, Context<AutoDiffXd>* context_ad,
    const vector<vector<SortedPair<GeometryId>>>& contact_geoms,
    SamplingC3ControllerParams controller_params, JointSpaceActor actor,
    bool verbose)
    : LLMC3Controller(plant, context, plant_ad, context_ad, contact_geoms,
                      std::move(controller_params), actor.num_end_effectors,
                      actor.num_joints, true, verbose) {}

LLMC3Controller::LLMC3Controller(
    MultibodyPlant<double>& plant, Context<double>* context,
    MultibodyPlant<AutoDiffXd>& plant_ad, Context<AutoDiffXd>* context_ad,
    const vector<vector<SortedPair<GeometryId>>>& contact_geoms,
    SamplingC3ControllerParams controller_params, int num_end_effectors,
    int actor_coordinates, bool joint_space, bool verbose)
    : plant_(plant),
      context_(context),
      plant_ad_(plant_ad),
      context_ad_(context_ad),
      contact_pairs_(contact_geoms),
      controller_params_(std::move(controller_params)),
      sampling_c3_options_(controller_params_.sampling_c3_options),
      reposition_params_(controller_params_.reposition_params),
      progress_params_(controller_params_.progress_params),
      goal_params_(controller_params_.goal_params),
      sampling_params_(controller_params_.sampling_params),
      num_end_effectors_(num_end_effectors),
      n_ee_(actor_coordinates),
      joint_space_(joint_space),
      verbose_(verbose),
      N_(sampling_c3_options_.N),
      // tilt_ee_away_from_object adds only the orientation target; the LCS
      // state keeps no end-effector orientation.
      adaptive_ee_tilt_(controller_params_.include_end_effector_orientation ||
                        controller_params_.tilt_ee_away_from_object.value_or(
                            false)),
      G_(vector<MatrixXd>(sampling_c3_options_.N, sampling_c3_options_.G)),
      U_(vector<MatrixXd>(sampling_c3_options_.N, sampling_c3_options_.U)) {
  DRAKE_THROW_UNLESS(num_end_effectors_ > 0 && n_ee_ > 0);
  DRAKE_THROW_UNLESS(
      !joint_space_ ||
      (!sampling_c3_options_.planar_demo && !adaptive_ee_tilt_ &&
       !sampling_c3_options_.use_predicted_x0_repos &&
       sampling_c3_options_.end_effector_workspace_limits.empty()));
  DRAKE_THROW_UNLESS(num_end_effectors_ == 1 || !adaptive_ee_tilt_);
  ee_position_curr_ = VectorXd::Zero(n_ee_);
  reposition_target_ = VectorXd::Zero(n_ee_);
  prev_repositioning_target_ = VectorXd::Zero(n_ee_);
  prev_sample_input_ = VectorXd::Zero(n_ee_);
  this->set_name("LLM_c3_controller");
  auto qp_settings = drake::yaml::LoadYamlFile<c3::SolverOptionsFromYaml>(
      controller_params_.osqp_settings_file);
  // OSQP 1.x rejects time_limit <= 0, which older settings files use to mean
  // "no limit"; drop it so OSQP keeps its default, as FastOsqpSolver does.
  const auto time_limit = qp_settings.double_options.find("time_limit");
  if (time_limit != qp_settings.double_options.end() &&
      time_limit->second <= 0) {
    qp_settings.double_options.erase(time_limit);
  }
  solver_options_ =
      qp_settings.GetAsSolverOptions(drake::solvers::OsqpSolver::id());

  // Build C3Options from SamplingC3Options.
  C3Options c3_options =
      sampling_c3_options_.GetC3Options(crossed_cost_switching_threshold_);

  DRAKE_DEMAND(sampling_c3_options_.lcs_dt_resolution > 0);
  dt_ = sampling_c3_options_.planning_dt_position;

  // Initialize Q_ and R_ to proper size.
  double discount_factor = 1;
  for (int i = 0; i < N_; ++i) {
    Q_.push_back(discount_factor * c3_options.Q);
    R_.push_back(discount_factor * c3_options.R);
    discount_factor *= c3_options.gamma;
  }
  Q_.push_back(discount_factor * c3_options.Q);

  DRAKE_DEMAND(Q_.size() == N_ + 1);
  DRAKE_DEMAND(R_.size() == N_);
  n_q_ = plant_.num_positions();
  n_v_ = plant_.num_velocities();
  n_u_ = plant_.num_actuators();
  n_x_ = n_q_ + n_v_;
  DRAKE_THROW_UNLESS(n_q_ == n_ee_ + 7 * controller_params_.num_objects);
  DRAKE_THROW_UNLESS(n_v_ == n_ee_ + 6 * controller_params_.num_objects);
  DRAKE_THROW_UNLESS(n_u_ == n_ee_);

  if (verbose_) {
    std::cout << "resolution: " << sampling_c3_options_.lcs_dt_resolution
              << std::endl;
    std::cout << "n_q_" << n_q_ << std::endl;
    std::cout << "n_v_" << n_v_ << std::endl;
    std::cout << "n_u_" << n_u_ << std::endl;
    std::cout << "n_x_" << n_x_ << std::endl;
  }
  solve_time_filter_constant_ = sampling_c3_options_.solve_time_filter_alpha;

  DRAKE_DEMAND(sampling_c3_options_.num_contacts.has_value());
  DRAKE_DEMAND(
      sampling_c3_options_.num_friction_directions_per_contact.has_value());
  n_lambda_ = LCSFactory::GetNumContactVariables(
      c3::multibody::GetContactModelMap().at(
          controller_params_.sampling_c3_options.contact_model),
      sampling_c3_options_.num_contacts.value(),
      sampling_c3_options_.num_friction_directions_per_contact.value());

  auto lcs_placeholder =
      LCS::CreatePlaceholderLCS(n_x_, n_u_, n_lambda_, sampling_c3_options_.N,
                                sampling_c3_options_.planning_dt_position);

  auto x_desired_placeholder = vector<VectorXd>(N_ + 1, VectorXd::Zero(n_x_));
  // The placeholder is never solved: no final rollout (it needs a factory).
  C3Options placeholder_options = c3_options;
  placeholder_options.do_final_rollout = false;

  if (sampling_c3_options_.projection_type == "MIQP") {
    c3_curr_plan_ = std::make_unique<C3MIQP>(
        lcs_placeholder, C3::CostMatrices(Q_, R_, G_, U_),
        x_desired_placeholder, placeholder_options);
  } else if (sampling_c3_options_.projection_type == "QP") {
    c3_curr_plan_ = std::make_unique<C3QP>(
        lcs_placeholder, C3::CostMatrices(Q_, R_, G_, U_),
        x_desired_placeholder, placeholder_options);
  } else if (sampling_c3_options_.projection_type == "C3+") {
    c3_curr_plan_ = std::make_unique<C3Plus>(
        lcs_placeholder, C3::CostMatrices(Q_, R_, G_, U_),
        x_desired_placeholder, placeholder_options);
  } else {
    std::cerr << ("Unknown projection type") << std::endl;
    DRAKE_THROW_UNLESS(false);
  }
  n_z_ = c3_curr_plan_->GetZSize();

  // Input ports.
  radio_port_ =
      this->DeclareAbstractInputPort("lcmt_radio_out",
                                     drake::Value<dairlib::lcmt_radio_out>{})
          .get_index();
  lcs_state_input_port_ =
      this->DeclareVectorInputPort("x_lcs", TimestampedVector<double>(n_x_))
          .get_index();
  target_input_port_ =
      this->DeclareVectorInputPort("x_lcs_des", n_x_).get_index();
  final_target_input_port_ =
      this->DeclareVectorInputPort("x_lcs_final_des", n_x_).get_index();
  sample_input_port_ =
      this->DeclareVectorInputPort("sample_point", n_ee_).get_index();
  reposition_ready_input_port_ =
      this->DeclareVectorInputPort("reposition_ready", 1).get_index();
  // Hybrid LQR mode: the LLM's predicted LCS positions (optional).
  lqr_reference_input_port_ =
      this->DeclareAbstractInputPort("lqr_reference",
                                     drake::Value<dairlib::lcmt_saved_traj>{})
          .get_index();
  DRAKE_THROW_UNLESS(sampling_c3_options_.end_effector_workspace_limits.empty() ||
      sampling_c3_options_.end_effector_workspace_limits.size() == num_end_effectors_);

  // Output ports.
  auto c3_solution = C3Output::C3Solution();
  c3_solution.x_sol_ = MatrixXf::Zero(n_q_ + n_v_, N_);
  c3_solution.lambda_sol_ = MatrixXf::Zero(n_lambda_, N_);
  c3_solution.u_sol_ = MatrixXf::Zero(n_u_, N_);
  c3_solution.time_vector_ = VectorXf::Zero(N_);
  auto c3_intermediates = C3Output::C3Intermediates();
  c3_intermediates.z_ = MatrixXf::Zero(n_z_, N_);
  c3_intermediates.w_ = MatrixXf::Zero(n_z_, N_);
  c3_intermediates.delta_ = MatrixXf::Zero(n_z_, N_);
  c3_intermediates.time_vector_ = VectorXf::Zero(N_);
  auto lcs_contact_descriptions = vector<LCSContactDescription>();

  // Current plan output ports.
  c3_solution_curr_plan_port_ =
      this->DeclareAbstractOutputPort(
              "c3_solution_curr_plan", c3_solution,
              &LLMC3Controller::OutputC3SolutionCurrPlan)
          .get_index();
  c3_solution_curr_plan_actor_port_ =
      this->DeclareAbstractOutputPort(
              "c3_solution_curr_plan_actor",
              dairlib::lcmt_timestamped_saved_traj(),
              &LLMC3Controller::OutputC3SolutionCurrPlanActor)
          .get_index();
  c3_solution_curr_plan_object_port_ =
      this->DeclareAbstractOutputPort(
              "c3_solution_curr_plan_object",
              dairlib::lcmt_timestamped_saved_traj(),
              &LLMC3Controller::OutputC3SolutionCurrPlanObject)
          .get_index();
  c3_intermediates_curr_plan_port_ =
      this->DeclareAbstractOutputPort(
              "c3_intermediates_curr_plan", c3_intermediates,
              &LLMC3Controller::OutputC3IntermediatesCurrPlan)
          .get_index();
  lcs_contact_jacobian_curr_plan_port_ =
      this->DeclareAbstractOutputPort(
              "J_lcs_curr_plan, p_lcs_curr_plan", lcs_contact_descriptions,
              &LLMC3Controller::OutputLCSContactJacobianCurrPlan)
          .get_index();

  // Execution trajectory output ports.
  c3_traj_execute_actor_port_ =
      this->DeclareAbstractOutputPort(
              "c3_traj_execute_actor", dairlib::lcmt_timestamped_saved_traj(),
              &LLMC3Controller::OutputC3TrajExecuteActor)
          .get_index();
  repos_traj_execute_actor_port_ =
      this->DeclareAbstractOutputPort(
              "repos_traj_execute_actor",
              dairlib::lcmt_timestamped_saved_traj(),
              &LLMC3Controller::OutputReposTrajExecuteActor)
          .get_index();
  traj_execute_actor_port_ =
      this->DeclareAbstractOutputPort(
              "traj_execute_actor", dairlib::lcmt_timestamped_saved_traj(),
              &LLMC3Controller::OutputTrajExecuteActor)
          .get_index();
  is_c3_mode_port_ =
      this->DeclareAbstractOutputPort("is_c3_mode",
                                      dairlib::lcmt_timestamped_saved_traj(),
                                      &LLMC3Controller::OutputIsC3Mode)
          .get_index();

  // Dynamically feasible plan output ports.
  dynamically_feasible_curr_plan_actor_port_ =
      this->DeclareAbstractOutputPort(
              "dynamically_feasible_curr_plan_actor",
              dairlib::lcmt_timestamped_saved_traj(),
              &LLMC3Controller::OutputDynamicallyFeasibleCurrPlanActor)
          .get_index();
  dynamically_feasible_curr_plan_object_port_ =
      this->DeclareAbstractOutputPort(
              "dynamically_feasible_curr_plan_object",
              dairlib::lcmt_timestamped_saved_traj(),
              &LLMC3Controller::OutputDynamicallyFeasibleCurrPlanObject)
          .get_index();

  // Debug output port.
  debug_lcmt_port_ =
      this->DeclareAbstractOutputPort("sampling_c3_debug",
                                      dairlib::lcmt_sampling_c3_debug(),
                                      &LLMC3Controller::OutputDebug)
          .get_index();
  c3_inspection_port_ =
      this->DeclareAbstractOutputPort("c3_inspection",
                                      dairlib::lcmt_c3_inspection(),
                                      &LLMC3Controller::OutputC3Inspection)
          .get_index();

  plan_start_time_index_ = DeclareDiscreteState(1);
  x_pred_curr_plan_ = VectorXd::Zero(n_x_);
  x_from_last_control_loop_ = VectorXd::Zero(n_x_);
  x_pred_from_last_control_loop_ = VectorXd::Zero(n_x_);
  x_final_target_ = VectorXd::Zero(n_x_);
  dynamically_feasible_curr_plan_ =
      vector<VectorXd>(N_ + 1, VectorXd::Zero(n_x_));

  ResetProgressMetrics();

  DeclareForcedDiscreteUpdateEvent(&LLMC3Controller::ComputePlan);
}

drake::systems::EventStatus LLMC3Controller::ComputePlan(
    const Context<double>& context,
    DiscreteValues<double>* discrete_state) const {
  auto start = std::chrono::high_resolution_clock::now();
  auto stage_start = start;
  const auto record_stage = [&](int stage) {
    const auto now = std::chrono::high_resolution_clock::now();
    plan_timing_[stage] =
        std::chrono::duration<double, std::milli>(now - stage_start).count();
    stage_start = now;
  };

  // Evaluate input ports.
  const auto& radio_out =
      this->EvalInputValue<dairlib::lcmt_radio_out>(context, radio_port_);
  const BasicVector<double>& x_lcs_des =
      *this->template EvalVectorInput<BasicVector>(context, target_input_port_);
  const BasicVector<double>& x_lcs_final_des =
      *this->template EvalVectorInput<BasicVector>(context,
                                                   final_target_input_port_);
  const TimestampedVector<double>* lcs_x_curr =
      (TimestampedVector<double>*)this->EvalVectorInput(context,
                                                        lcs_state_input_port_);
  const BasicVector<double>& sample_input =
      *this->template EvalVectorInput<BasicVector>(context, sample_input_port_);

  // Hybrid LQR: the policy rollout costs about a millisecond, so plan at the
  // LCS dt, as often as C3 would. Mode switching and progress tracking count
  // control loops (e.g. progress_enforced_over_n_loops).
  if (hybrid_lqr_ && lqr_last_update_ >= 0 &&
      lcs_x_curr->get_timestamp() - lqr_last_update_ <
          sampling_c3_options_.GetLCSFactoryOptions(crossed_cost_switching_threshold_).dt -
              1e-6 &&
      lcs_x_curr->get_timestamp() >= lqr_last_update_)
    return drake::systems::EventStatus::Succeeded();
  if (hybrid_lqr_) lqr_last_update_ = lcs_x_curr->get_timestamp();

  // Set the target repositioning point as the one from the input port.
  reposition_target_ = sample_input.get_value().head(n_ee_);
  const Eigen::VectorXd current_subgoal = x_lcs_des.get_value();

  // std::cout << "xd " << current_subgoal.segment(15, 7).transpose() << std::endl;

  // Detect change in sample or subgoal input ports.
  if (!has_initialized_input_ports_) {
    prev_sample_input_ = reposition_target_;
    prev_subgoal_input_ = current_subgoal;
    prev_repositioning_target_ = reposition_target_;
    has_initialized_input_ports_ = true;
    if (reposition_target_.norm() > 1e-4) {
      llm_sample_is_valid_ = true;
      reposition_timed_out_ = false;
      if (verbose_) {
        std::cout << "LLMC3Controller: initial sample valid (norm: "
                  << reposition_target_.norm()
                  << "). Setting llm_sample_is_valid_ = true." << std::endl;
      }
    }
  } else {
    bool sample_changed =
        (reposition_target_ - prev_sample_input_).norm() > 1e-4;
    bool subgoal_changed =
        (current_subgoal - prev_subgoal_input_).norm() > 1e-4;
    if ((sample_changed || subgoal_changed) && reposition_target_.norm() > 1e-4 &&
        (!(reposition_timed_out_ || c3_failure_pending_) || sample_changed)) {
      llm_sample_is_valid_ = true;
      reposition_timed_out_ = false;
      if (verbose_) {
        std::cout << "LLMC3Controller: detected change in input ports (sample_changed: "
                  << sample_changed << ", subgoal_changed: " << subgoal_changed
                  << "). Setting llm_sample_is_valid_ = true." << std::endl;
      }
    }
    prev_sample_input_ = reposition_target_;
    prev_subgoal_input_ = current_subgoal;
  }

  // Store the current LCS state.
  drake::VectorX<double> x_lcs_curr = lcs_x_curr->get_data();
  NormalizeObjectQuaternions(&x_lcs_curr);
  ee_position_curr_ = x_lcs_curr.head(n_ee_);

  if (!joint_space_ && num_end_effectors_ > 1 && !is_doing_c3_) {
    // A previous trajectory reaching its endpoint does not mean every actor
    // has arrived now. Check each measured XYZ block against the current
    // sample before prediction or mode switching (including sample changes).
    double farthest = 0;
    for (int ee = 0; ee < num_end_effectors_; ++ee) {
      farthest = std::max(farthest, (ee_position_curr_.segment<3>(3 * ee) -
                                     reposition_target_.segment<3>(3 * ee))
                                        .norm());
    }
    finished_reposition_flag_ = llm_sample_is_valid_ && farthest <= .005;
    // An actor that cannot reach its sample (e.g. blocked by an object) would
    // hold repositioning mode forever: once the actors stop approaching the
    // sample (no 1 mm gain in 1 s), start C3 from where they are.
    const double now = lcs_x_curr->get_timestamp();
    if (!llm_sample_is_valid_ || approach_target_.size() != n_ee_ ||
        (reposition_target_ - approach_target_).norm() > 1e-9 ||
        farthest < closest_approach_ - .001) {
      approach_target_ = reposition_target_;
      closest_approach_ = farthest;
      approach_time_ = now;
    } else if (!finished_reposition_flag_ && now - approach_time_ > 1.) {
      finished_reposition_flag_ = true;
      if (verbose_) {
        std::cout << "Repositioning stalled " << farthest
                  << " m from the sample; switching to C3" << std::endl;
      }
    }
  }

  if (verbose_) {
    // std::cout << "x_lcs_curr: " << x_lcs_curr.transpose() << std::endl;
    // std::cout << "x_lcs_des: " << x_lcs_des.get_value().transpose()
    //           << std::endl;
    // std::cout << "x_lcs_final_des: " << x_lcs_final_des.get_value().transpose()
    //           << std::endl;
    // std::cout << "reposition_target_: " << reposition_target_.transpose()
    //           << std::endl;
    // std::cout << "is_doing_c3_: " << is_doing_c3_
    //           << ", llm_sample_is_valid_: " << llm_sample_is_valid_
    //           << std::endl;
  }

  // Track radio channel 13 (Xbox B button) edge transitions for sample validity
  bool radio_sample_valid = (radio_out->channel[13] > 0.5);
  if (radio_sample_valid && !prev_radio_13_valid_) {
    llm_sample_is_valid_ = true;
  } else if (!radio_sample_valid && prev_radio_13_valid_) {
    llm_sample_is_valid_ = false;
    std::cout << "llm sample is valid false edge transition" << std::endl;
  }
  prev_radio_13_valid_ = radio_sample_valid;

  // Use a predicted EE state, if desired.
  bool is_teleop = radio_out->channel[14];
  ResolvePredictedEEState(is_teleop, x_lcs_curr);

  discrete_state->get_mutable_value(plan_start_time_index_)[0] =
      lcs_x_curr->get_timestamp();

  // Check for workspace limit violations; if any, the controller stops
  // (joint space: measured joints outside their limits end the C3 stage
  // instead, and the state C3 plans from is clamped back to the limits).
  joint_limit_violation_ = false;
  if (workspace_checks_enabled_) CheckForWorkspaceLimitViolations(lcs_x_curr);
  if (joint_limit_violation_) {
    x_lcs_curr.head(n_ee_) = x_lcs_curr.head(n_ee_)
                                 .cwiseMax(plant_.GetPositionLowerLimits().head(n_ee_))
                                 .cwiseMin(plant_.GetPositionUpperLimits().head(n_ee_));
  }

  // Compute the current position and orientation errors.
  current_position_error_ = 0;
  current_orientation_error_ = 0;

  for (int i = 0; i < controller_params_.num_objects; i++) {
    double error = (x_lcs_curr.segment(n_ee_ + 4 + 7 * i, 3) -
                    x_lcs_final_des.get_value().segment(n_ee_ + 4 + 7 * i, 3))
                       .norm();
    current_position_error_ += error;

    Quaterniond curr_quat(x_lcs_curr[n_ee_ + 7 * i], x_lcs_curr[n_ee_ + 1 + 7 * i],
                          x_lcs_curr[n_ee_ + 2 + 7 * i], x_lcs_curr[n_ee_ + 3 + 7 * i]);
    Quaterniond des_quat(x_lcs_final_des.get_value()[n_ee_ + 7 * i],
                         x_lcs_final_des.get_value()[n_ee_ + 1 + 7 * i],
                         x_lcs_final_des.get_value()[n_ee_ + 2 + 7 * i],
                         x_lcs_final_des.get_value()[n_ee_ + 3 + 7 * i]);
    AngleAxisd angle_axis_diff(des_quat * curr_quat.inverse());
    current_orientation_error_ += angle_axis_diff.angle();
  }

  // Detect if the final target has changed.
  if (!x_final_target_.segment(n_ee_, n_x_ - n_ee_)
           .isApprox(x_lcs_final_des.value().segment(n_ee_, n_x_ - n_ee_), 1e-5)) {
    if (verbose_) {
      std::cout << "Detected goal change!" << std::endl;
    }
    crossed_cost_switching_threshold_ = false;
    dt_ = sampling_c3_options_.planning_dt_position;
    x_final_target_ = x_lcs_final_des.value();
    detected_goal_changes_++;
    achieved_fixed_goal_ = false;
  }

  // If the object is close to desired XY location, track its full pose.
  if (!crossed_cost_switching_threshold_) {
    double pose_diff = 0;
    for (int i = 0; i < controller_params_.num_objects; i++) {
      pose_diff += (x_lcs_curr.segment(n_ee_ + 4 + 7 * i, 2) -
                    x_lcs_final_des.value().segment(n_ee_ + 4 + 7 * i, 2))
                       .norm();
    }
    if (pose_diff < progress_params_.cost_switching_threshold_distance *
                        controller_params_.num_objects) {
      crossed_cost_switching_threshold_ = true;
      dt_ = sampling_c3_options_.planning_dt_pose;
      if (verbose_) {
        std::cout << "Crossed cost switching threshold." << std::endl;
      }
      if (is_doing_c3_) {
        ResetProgressMetrics();
      }
    }
  }

  // Build C3Options and LCSFactoryOptions.
  C3Options c3_options =
      sampling_c3_options_.GetC3Options(crossed_cost_switching_threshold_);
  LCSFactoryOptions lcs_factory_options =
      sampling_c3_options_.GetLCSFactoryOptions(
          crossed_cost_switching_threshold_);

  // Update the cost matrices: Q_, R_, G_, and U_.
  UpdateCostMatrices(x_lcs_curr, x_lcs_des, c3_options);

  // Detect if all final goals have been reached.
  const int position_dimension = goal_params_.only_use_xy_position ? 2 : 3;
  bool all_reached = true;
  for (int i = 0; i < controller_params_.num_objects; i++) {
    double object_position_error =
        (x_lcs_curr.segment(n_ee_ + 4 + 7 * i, position_dimension) -
         x_lcs_final_des.get_value().segment(n_ee_ + 4 + 7 * i, position_dimension))
            .norm();
    Quaterniond q_des(x_lcs_final_des.get_value()[n_ee_ + 7 * i],
                      x_lcs_final_des.get_value()[n_ee_ + 1 + 7 * i],
                      x_lcs_final_des.get_value()[n_ee_ + 2 + 7 * i],
                      x_lcs_final_des.get_value()[n_ee_ + 3 + 7 * i]);
    Quaterniond q_curr(x_lcs_curr[n_ee_ + 7 * i], x_lcs_curr[n_ee_ + 1 + 7 * i],
                       x_lcs_curr[n_ee_ + 2 + 7 * i], x_lcs_curr[n_ee_ + 3 + 7 * i]);

    AngleAxisd angle_axis_diff(q_des * q_curr.inverse());
    double object_angular_error = angle_axis_diff.angle();

    bool object_on_target =
        ((crossed_cost_switching_threshold_) &&
         (object_position_error < goal_params_.position_success_threshold) &&
         (object_angular_error < goal_params_.orientation_success_threshold)) ||
        ((!crossed_cost_switching_threshold_) &&
         (object_position_error < goal_params_.position_success_threshold));
    all_reached = all_reached && object_on_target;
  }
  if (goal_params_.goal_mode == GoalMode::kFixedGoal) {
    achieved_fixed_goal_ = all_reached;
  } else {
    achieved_fixed_goal_ = false;
  }

  // Mode switching logic between C3 mode and repositioning mode.
  bool force_c3_mode = radio_out->channel[12];
  const bool reposition_requested = reposition_requested_;
  reposition_requested_ = false;
  mode_switch_reason_ = ModeSwitchReason::kNoSwitch;
  const bool descending = !joint_space_ && num_end_effectors_ == 1 &&
      !is_doing_c3_ && llm_sample_is_valid_ &&
      IsRepositionDescent(x_lcs_curr.head<3>(), reposition_target_.head<3>(),
                          reposition_params_);
  if (descent_timer_.Expired(descending, reposition_target_,
                             context.get_time(), 6.0)) {
    AbortReposition();
    std::cout << "Reposition aborted: downward phase exceeded 6 seconds\n";
  }

  if (is_doing_c3_) {
    pursued_target_source_ = PursuedTargetSource::kNoTarget;

    bool met_minimum_progress = true;
    bool print_current_pos_and_rot_cost = radio_out->channel[6];
    KeepTrackOfC3ModeProgress(x_lcs_curr, x_lcs_final_des, met_minimum_progress,
                              print_current_pos_and_rot_cost);

    // Switch to repositioning if fixed goals have all been met.
    if (achieved_fixed_goal_) {
      is_doing_c3_ = false;
      llm_sample_is_valid_ = false;
      if (verbose_) {
        std::cout << "All objects on target, switching to repositioning mode"
                  << std::endl;
      }
    }
    // Hybrid LQR: the stage ends with the LLM's predicted horizon.
    else if (hybrid_lqr_ && !force_c3_mode &&
             lcs_x_curr->get_timestamp() - lqr_stage_start_ >=
                 hybrid_lqr_options_.horizon) {
      is_doing_c3_ = false;
      llm_sample_is_valid_ = false;
      mode_switch_reason_ = ModeSwitchReason::kLQRHorizonEnd;
      if (verbose_) {
        std::cout << "Hybrid LQR horizon ended; repositioning" << std::endl;
      }
    }
    // Switch to repositioning if progress in C3 mode was insufficient (C3
    // only: a hybrid LQR stage runs the LLM's whole predicted horizon).
    else if (!met_minimum_progress && !force_c3_mode && !hybrid_lqr_) {
      is_doing_c3_ = false;
      llm_sample_is_valid_ = false;
      mode_switch_reason_ = ModeSwitchReason::kToReposUnproductive;
      if (verbose_) {
        std::cout << "Repositioning after not making progress in C3"
                  << std::endl;
      }
    }
    // Switch to repositioning on request (a lower-cost sample).
    else if (reposition_requested && !force_c3_mode) {
      is_doing_c3_ = false;
      llm_sample_is_valid_ = false;
      mode_switch_reason_ = ModeSwitchReason::kToReposCost;
    }

    if (!is_doing_c3_) {
      finished_reposition_flag_ = false;
      ResetProgressMetrics();
      pursued_target_source_ = PursuedTargetSource::kNoTarget;
    }
  } else {
    // Currently repositioning.
    if (force_c3_mode) {
      if (verbose_) {
        std::cout << "Forcing into C3 mode" << std::endl;
      }
      is_doing_c3_ = true;
      llm_sample_is_valid_ = false;
      mode_switch_reason_ = ModeSwitchReason::kToC3Xbox;
      pursued_target_source_ = PursuedTargetSource::kNoTarget;
      ResetProgressMetrics();
    } else if (!llm_sample_is_valid_) {
      // Waiting for valid LLM sample before starting repositioning.
      finished_reposition_flag_ = false;
      pursued_target_source_ = PursuedTargetSource::kNoTarget;
      // if (verbose_) {
      //   std::cout << "In repositioning mode, waiting for valid LLM sample"
      //             << std::endl;
      // }
    } else if (achieved_fixed_goal_) {
      finished_reposition_flag_ = false;
      if (verbose_) {
        std::cout << "All objects at fixed goals; stay out of the way."
                  << std::endl;
      }
      if ((reposition_target_ - prev_repositioning_target_).norm() < 1e-4) {
        pursued_target_source_ = PursuedTargetSource::kPrevious;
      } else {
        pursued_target_source_ = PursuedTargetSource::kNewSample;
      }
    } else if ((finished_reposition_flag_ ||
                (reposition_ready_decides_ &&
                 get_input_port_reposition_ready().HasValue(context))) &&
               (!get_input_port_reposition_ready().HasValue(context) ||
                get_input_port_reposition_ready().Eval(context)[0] > 0.5)) {
      // Reached reposition target, switch to C3 mode.
      is_doing_c3_ = true;
      finished_reposition_flag_ = false;
      llm_sample_is_valid_ = false;
      mode_switch_reason_ = ModeSwitchReason::kToC3ReachedReposTarget;
      if (verbose_) {
        std::cout << "Switching to C3 because reached repositioning target"
                  << std::endl;
      }
      pursued_target_source_ = PursuedTargetSource::kNoTarget;
      ResetProgressMetrics();
    } else {
      if ((reposition_target_ - prev_repositioning_target_).norm() < 1e-4) {
        pursued_target_source_ = PursuedTargetSource::kPrevious;
      } else {
        pursued_target_source_ = PursuedTargetSource::kNewSample;
      }
    }
  }
  prev_repositioning_target_ = reposition_target_;

  // llm_sample_is_valid_ becomes false when entering C3 mode.
  if (!prev_is_doing_c3_ && is_doing_c3_) {
    llm_sample_is_valid_ = false;
    lqr_stage_start_ = lcs_x_curr->get_timestamp();
    if (verbose_) {
      std::cout
          << "LLMC3Controller: entered C3 mode. Setting llm_sample_is_valid_ = false."
          << std::endl;
    }
  }
  // When leaving C3 mode and entering repositioning mode, ensure sample is invalid
  // and sync prev_sample_input_ so old sample is not reused.
  if (prev_is_doing_c3_ && !is_doing_c3_) {
    llm_sample_is_valid_ = false;
    // A hybrid LQR policy serves one stage; the next needs a new reference.
    lqr_policy_valid_ = false;
    prev_sample_input_ = reposition_target_;
    if (verbose_) {
      std::cout
          << "LLMC3Controller: entered repositioning mode. Setting llm_sample_is_valid_ = false."
          << std::endl;
    }
  }
  prev_is_doing_c3_ = is_doing_c3_;
  if (is_doing_c3_ || llm_sample_is_valid_) c3_failure_pending_ = false;
  if (is_doing_c3_ && joint_limit_violation_)
    EndC3StageOnFailure("measured joints more than 1 mrad outside their limits");

  // Determine state for C3 plan:
  // When in C3 mode, plan starts from current system state.
  // When in repositioning mode, plan starts from sample location from input port.
  VectorXd plan_init_state = x_lcs_curr;
  if (!is_doing_c3_ && llm_sample_is_valid_) {
    plan_init_state.head(n_ee_) = reposition_target_;
    plan_init_state.segment(n_q_, n_ee_).setZero();
  }
  const bool enforce_planar_reference = sampling_c3_options_.planar_demo &&
      (is_doing_c3_ || llm_sample_is_valid_);
  if (enforce_planar_reference) {
    // Plan in the same horizontal plane that OSC executes. Otherwise the LCS
    // can drop the EE onto the table and exploit ground friction, while the
    // outgoing trajectory silently discards that vertical motion.
    for (int ee = 0; ee < num_end_effectors_; ++ee) {
      plan_init_state[3 * ee + 2] =
          PlanarEndEffectorHeight(plan_init_state.segment<3>(3 * ee));
      plan_init_state[n_q_ + 3 * ee + 2] = 0;
    }
  }

  if (hybrid_lqr_) {
    record_stage(0);
    // A new reference (or a new subgoal before the stage starts) rebuilds the
    // policy. The policy is consumed by one stage.
    if (get_input_port_lqr_reference().HasValue(context) && !is_doing_c3_) {
      const auto& message =
          get_input_port_lqr_reference().Eval<lcmt_saved_traj>(context);
      std::vector<uint8_t> bytes(message.getEncodedSize());
      if (!bytes.empty()) message.encode(bytes.data(), 0, bytes.size());
      const bool new_reference =
          message.num_trajectories > 0 && bytes != lqr_reference_bytes_;
      const bool new_goal = lqr_policy_valid_ &&
          (lqr_goal_.size() != n_x_ ||
           (lqr_goal_ - x_lcs_des.get_value()).norm() > 1e-6);
      if (new_reference || new_goal) {
        lqr_reference_bytes_ = bytes;
        try {
          BuildHybridLQR(LcmTrajectory(message), x_lcs_des.get_value(),
                         x_lcs_curr, lcs_factory_options);
        } catch (const std::exception& e) {
          lqr_policy_valid_ = false;
          drake::log()->warn("LLMC3Controller: hybrid LQR reference rejected: {}",
                             e.what());
        }
        UpdateModelContext(x_lcs_curr);
      }
    }
    if (is_doing_c3_ && !lqr_policy_valid_)
      EndC3StageOnFailure("no hybrid LQR policy for this stage");
    record_stage(1);
    ComputeHybridLQRPlan(plan_init_state, is_doing_c3_,
                         lcs_x_curr->get_timestamp());
    record_stage(2);
    record_stage(3);
  } else {
  // Create LCS for the plan initial state.
  record_stage(0);
  UpdateModelContext(plan_init_state);
  vector<SortedPair<GeometryId>> resolved_contact_pairs =
      GetResolvedContactPairs(
          plant_, *context_, contact_pairs_,
          sampling_c3_options_.resolve_contacts_to,
          sampling_c3_options_.num_friction_directions_per_contact.value(),
          verbose_);
  // C3's final rollout (do_final_rollout) relinearizes with this factory
  // during Solve, so it is kept with the plan (lcs_factory_curr_plan_).
  auto lcs_factory = std::make_shared<LCSFactory>(
      plant_, *context_, plant_ad_, *context_ad_, resolved_contact_pairs,
      lcs_factory_options);
  LCS lcs_curr = lcs_factory->GenerateLCS();
  // Revert context to current system state.
  UpdateModelContext(x_lcs_curr);

  // Set up and solve C3 for current plan.
  record_stage(1);
  vector<VectorXd> x_desired(N_ + 1, x_lcs_des.value());
  // Approximate quaternion norm drift using the previous solve's inputs.
  // Read them before replacing c3_curr_plan_; the first solve uses zeros.
  vector<VectorXd> nominal_inputs(N_, VectorXd::Zero(n_u_));
  if (c3_curr_plan_) {
    nominal_inputs = c3_curr_plan_->GetInputSolution();
  }
  DRAKE_THROW_UNLESS(static_cast<int>(nominal_inputs.size()) == N_);
  c3::LCSSimulateConfig quaternion_rollout_config;
  quaternion_rollout_config.regularized = true;
  quaternion_rollout_config.min_exp = -16;
  quaternion_rollout_config.max_exp = -6;
  VectorXd nominal_state = plan_init_state;
  for (int stage = 0; stage <= N_; ++stage) {
    for (int object = 0; object < controller_params_.num_objects; ++object) {
      const int quaternion_offset = n_ee_ + 7 * object;
      const double quaternion_norm =
          nominal_state.segment<4>(quaternion_offset).stableNorm();
      DRAKE_THROW_UNLESS(std::isfinite(quaternion_norm));
      x_desired[stage].segment<4>(quaternion_offset) *= quaternion_norm;
    }
    if (stage == N_) break;
    DRAKE_THROW_UNLESS(nominal_inputs[stage].size() == n_u_ &&
                       nominal_inputs[stage].allFinite());
    // The pinned LCS::Simulate API uses index zero. A one-step LCS selects
    // the correct stage, including when the dynamics are time varying.
    const LCS stage_lcs(
        lcs_curr.A()[stage], lcs_curr.B()[stage], lcs_curr.D()[stage],
        lcs_curr.d()[stage], lcs_curr.E()[stage], lcs_curr.F()[stage],
        lcs_curr.H()[stage], lcs_curr.c()[stage], 1, lcs_curr.dt());
    // Preserve norm drift in this rollout; only its initial state is unit.
    nominal_state = stage_lcs.Simulate(nominal_state, nominal_inputs[stage],
                                     quaternion_rollout_config);
    DRAKE_THROW_UNLESS(nominal_state.allFinite());
  }
  C3::CostMatrices c3_costmat(Q_, R_, G_, U_);
  const bool final_rollout = c3_options.do_final_rollout.value_or(false);
  // One slack cost for every contact variable.
  for (auto* costs : {&c3_options.rollout_lambda_slack_costs,
                      &c3_options.rollout_eta_slack_costs}) {
    if (final_rollout && costs->has_value() && (*costs)->size() == 1)
      *costs = std::vector<double>(n_lambda_, (*costs)->front());
  }
  c3::multibody::LCSFactory* rollout_factory =
      final_rollout ? lcs_factory.get() : nullptr;
  if (sampling_c3_options_.projection_type == "MIQP") {
    c3_curr_plan_ = std::make_shared<C3MIQP>(lcs_curr, c3_costmat, x_desired,
                                             c3_options, rollout_factory);
  } else if (sampling_c3_options_.projection_type == "QP") {
    c3_curr_plan_ = std::make_shared<C3QP>(lcs_curr, c3_costmat, x_desired,
                                           c3_options, rollout_factory);
  } else if (sampling_c3_options_.projection_type == "C3+") {
    c3_curr_plan_ = std::make_shared<C3Plus>(lcs_curr, c3_costmat, x_desired,
                                             c3_options, rollout_factory);
  }
  lcs_factory_curr_plan_ = lcs_factory;
  if (acceleration_cost_ > 0)
    c3_curr_plan_->AddAccelerationCost(
        n_q_, acceleration_cost_num_v_ > 0 ? acceleration_cost_num_v_ : n_v_,
        acceleration_cost_);

  if (!joint_space_ && !sampling_c3_options_.include_walls &&
      position_constraints_enabled_) {
    for (int ee = 0; ee < num_end_effectors_; ++ee) {
      for (int i = 0; i < sampling_c3_options_.workspace_limits.size(); ++i) {
        RowVectorXd A = VectorXd::Zero(n_x_);
        A.segment(3 * ee, 3) =
            sampling_c3_options_.workspace_limits[i].segment(0, 3);
        c3_curr_plan_->AddLinearConstraint(
            A,
            sampling_c3_options_.workspace_limits[i][3] -
                sampling_c3_options_.workspace_margins,
            sampling_c3_options_.workspace_limits[i][4] +
                sampling_c3_options_.workspace_margins,
            c3::ConstraintVariable::STATE);
      }
    }
    for (int i = 0; i < sampling_c3_options_.workspace_limits.size(); ++i) {
      for (int j = 0; j < controller_params_.num_objects; j++) {
        RowVectorXd A = VectorXd::Zero(n_x_);
        A.segment(n_ee_ + 4 + 7 * j, 3) =
            sampling_c3_options_.workspace_limits[i].segment(0, 3);
        c3_curr_plan_->AddLinearConstraint(
            A,
            sampling_c3_options_.workspace_limits[i][3] -
                sampling_c3_options_.workspace_margins,
            sampling_c3_options_.workspace_limits[i][4] +
                sampling_c3_options_.workspace_margins,
            c3::ConstraintVariable::STATE);
      }
    }
  }

  // Joint space: state constraints act on the actor's joints only (limits
  // here, velocities below). No object pose or fingertip position limits.
  if (joint_space_) {
    const VectorXd lower = plant_.GetPositionLowerLimits();
    const VectorXd upper = plant_.GetPositionUpperLimits();
    const MatrixXd actuation = plant_.MakeActuationMatrix().topRows(n_ee_);
    DRAKE_THROW_UNLESS(actuation.isApprox(MatrixXd::Identity(n_ee_, n_ee_)));
    for (int joint = 0; joint_limit_constraints_enabled_ && joint < n_ee_; ++joint) {
      RowVectorXd row = RowVectorXd::Zero(n_x_);
      row[joint] = 1;
      c3_curr_plan_->AddLinearConstraint(row, lower[joint], upper[joint],
                                         c3::ConstraintVariable::STATE);
    }
  }
  for (const auto& c : extra_state_constraints_)
    c3_curr_plan_->AddLinearConstraint(c.row, c.lower, c.upper,
                                       c3::ConstraintVariable::STATE);
  for (int ee = 0; position_constraints_enabled_ &&
                  ee < sampling_c3_options_.end_effector_workspace_limits.size();
       ++ee) {
    for (const auto& limit : sampling_c3_options_.end_effector_workspace_limits[ee]) {
      DRAKE_THROW_UNLESS(limit.size() == 5);
      RowVectorXd A = RowVectorXd::Zero(n_x_);
      A.segment<3>(3 * ee) = limit.head<3>();
      c3_curr_plan_->AddLinearConstraint(A, limit[3], limit[4],
                                        c3::ConstraintVariable::STATE);
    }
  }

  if (enforce_planar_reference) {
    for (int ee = 0; ee < num_end_effectors_; ++ee) {
      RowVectorXd height = RowVectorXd::Zero(n_x_);
      height[3 * ee + 2] = 1;
      c3_curr_plan_->AddLinearConstraint(
          height, plan_init_state[3 * ee + 2], plan_init_state[3 * ee + 2],
          c3::ConstraintVariable::STATE);
      RowVectorXd vertical_velocity = RowVectorXd::Zero(n_x_);
      vertical_velocity[n_q_ + 3 * ee + 2] = 1;
      c3_curr_plan_->AddLinearConstraint(
          vertical_velocity, 0, 0, c3::ConstraintVariable::STATE);
    }
  }

  for (int i = 0; velocity_constraints_enabled_ && i < n_ee_; ++i) {
    RowVectorXd A = VectorXd::Zero(n_x_);
    A(n_q_ + i) = 1.0;
    c3_curr_plan_->AddLinearConstraint(
        A,
        joint_space_ ? std::max(plant_.GetVelocityLowerLimits()[i],
                                sampling_c3_options_.ee_velocity_limits[0])
                     : sampling_c3_options_.ee_velocity_limits[0],
        joint_space_ ? std::min(plant_.GetVelocityUpperLimits()[i],
                                sampling_c3_options_.ee_velocity_limits[1])
                     : sampling_c3_options_.ee_velocity_limits[1],
        c3::ConstraintVariable::STATE);
  }

  for (int i = 0; i < n_ee_; ++i) {
    const auto& limits = i % 3 == 2 ? sampling_c3_options_.u_vertical_limits
                                  : sampling_c3_options_.u_horizontal_limits;
    RowVectorXd A = VectorXd::Zero(n_u_);
    A(i) = 1.0;
    const double effort =
        joint_space_
            ? plant_.get_joint_actuator(drake::multibody::JointActuatorIndex(i))
                  .effort_limit()
            : std::numeric_limits<double>::infinity();
    c3_curr_plan_->AddLinearConstraint(A, joint_space_ ? -effort : limits[0],
                                       joint_space_ ? effort : limits[1],
                                       c3::ConstraintVariable::INPUT);
  }

  // Box constraint [0, 2] on the lambdas corresponding to finger-cube contacts.
  std::unordered_map<GeometryId, const drake::multibody::Body<double>*>
      geom_to_body;
  for (drake::multibody::BodyIndex b(0); b < plant_.num_bodies(); ++b) {
    const auto& body = plant_.get_body(b);
    for (const auto& g : plant_.GetCollisionGeometriesForBody(body)) {
      geom_to_body[g] = &body;
    }
  }

  std::vector<int> friction_dirs =
      lcs_factory_options.ResolveNumFrictionDirections();
  const std::string& contact_model = lcs_factory_options.contact_model;
  std::vector<int> finger_lambda_indices;

  int lambda_offset = 0;
  for (size_t c = 0; c < resolved_contact_pairs.size(); ++c) {
    const auto& pair = resolved_contact_pairs[c];
    const auto it_A = geom_to_body.find(pair.first());
    const auto it_B = geom_to_body.find(pair.second());
    bool is_finger_cube = false;
    if (it_A != geom_to_body.end() && it_B != geom_to_body.end()) {
      const std::string& name_A = it_A->second->name();
      const std::string& name_B = it_B->second->name();
      bool has_cube = (name_A.find("cube") != std::string::npos ||
                       name_B.find("cube") != std::string::npos);
      for (const auto& base : controller_params_.base_names) {
        if (name_A == base || name_B == base) has_cube = true;
      }
      bool has_finger = (name_A.find("finger") != std::string::npos ||
                         name_A.find("thumb") != std::string::npos ||
                         name_A.find("pinky") != std::string::npos ||
                         name_B.find("finger") != std::string::npos ||
                         name_B.find("thumb") != std::string::npos ||
                         name_B.find("pinky") != std::string::npos);
      bool has_palm = (name_A.find("palm") != std::string::npos ||
                       name_B.find("palm") != std::string::npos);
      if (has_cube && has_finger && !has_palm) {
        is_finger_cube = true;
      }
    }

    int n_fric = (c < friction_dirs.size()) ? friction_dirs[c] : 2;
    if (contact_model == "anitescu") {
      int count = 2 * n_fric;
      if (is_finger_cube) {
        for (int k = 0; k < count; ++k) {
          finger_lambda_indices.push_back(lambda_offset + k);
        }
      }
      lambda_offset += count;
    } else if (contact_model == "stewart_and_trinkle") {
      int count = 2 * n_fric;
      if (is_finger_cube) {
        finger_lambda_indices.push_back(resolved_contact_pairs.size() + c);
        for (int k = 0; k < count; ++k) {
          finger_lambda_indices.push_back(2 * resolved_contact_pairs.size() +
                                          lambda_offset + k);
        }
      }
      lambda_offset += count;
    } else {
      if (is_finger_cube) {
        finger_lambda_indices.push_back(c);
      }
      lambda_offset += 1;
    }
  }

  // for (int idx : finger_lambda_indices) {
  //   RowVectorXd A = RowVectorXd::Zero(n_lambda_);
  //   A(idx) = 1.0;
  //   c3_curr_plan_->AddLinearConstraint(A, 0.0, 2.0,
  //                                      c3::ConstraintVariable::FORCE);
  // }

  c3_curr_plan_->SetSolverOptions(solver_options_);
  // The rollout's mode-fixed QP uses the same OSQP settings as C3's QPs.
  c3_curr_plan_->SetRolloutQPSolverOptions(solver_options_);
  c3_curr_plan_->SetRecordIterates(c3_inspection_);
  record_stage(2);
  c3_curr_plan_->Solve(plan_init_state);
  record_stage(3);
  // The rollout moved the model contexts along its trajectory.
  if (final_rollout) UpdateModelContext(x_lcs_curr);
  if (c3_inspection_) {
    ++inspection_solve_count_;
    inspection_time_ = context.get_time();
    inspection_is_c3_mode_ = is_doing_c3_;
    inspection_plan_init_state_ = plan_init_state;
    inspection_contact_pairs_ = resolved_contact_pairs;
    inspection_lcs_factory_options_ = lcs_factory_options;
  }
  // A failed solve (a QP fell back in C3) or a non-finite plan is never
  // executed: the stage ends, the hand freezes, and a new proposal is asked.
  bool solve_failed = c3_curr_plan_->last_solve_failed();
  for (const auto& z : c3_curr_plan_->GetFullSolution())
    if (!z.allFinite()) solve_failed = true;
  if (is_doing_c3_ && solve_failed) EndC3StageOnFailure("C3 solve failed");

  // Compute dynamically feasible plan from the C3 solution.
  dynamically_feasible_curr_plan_.resize(N_ + 1);
  vector<VectorXd> z_plan = c3_curr_plan_->GetFullSolution();
  for (int i = 0; i < N_; i++) {
    dynamically_feasible_curr_plan_[i] = z_plan[i].segment(0, n_x_);
  }
  MatrixXd A_N = lcs_curr.A().back();
  MatrixXd B_N = lcs_curr.B().back();
  MatrixXd D_N = lcs_curr.D().back();
  VectorXd d_N = lcs_curr.d().back();
  dynamically_feasible_curr_plan_[N_] =
      A_N * dynamically_feasible_curr_plan_[N_ - 1] +
      B_N * z_plan[N_ - 1].segment(n_x_ + n_lambda_, n_u_) +
      D_N * z_plan[N_ - 1].segment(n_x_, n_lambda_) + d_N;

  // for (int i = 0; i < N_; i++) {
  //   std::cout << "c3 x cube " << i << ": " << z_plan[i].segment(15, 7).transpose() << std::endl;
  // }
  // std::cout << std::endl;

  // Tuning diagnostic: per resolved contact, the current signed distance (mm)
  // and the planned normal force (sum of cone rays) at every stage.
  if (std::getenv("C3_DEBUG_CONTACTS") && contact_model == "anitescu") {
    const auto& query =
        plant_.get_geometry_query_input_port()
            .Eval<drake::geometry::QueryObject<double>>(*context_);
    const auto& inspector = query.inspector();
    std::cout << "C3DBG t=" << lcs_x_curr->get_timestamp();
    int offset = 0;
    for (size_t c = 0; c < resolved_contact_pairs.size(); ++c) {
      const auto& pair = resolved_contact_pairs[c];
      const int rays = 2 * friction_dirs.at(c);
      const double gap = query.ComputeSignedDistancePairClosestPoints(
                             pair.first(), pair.second()).distance;
      std::cout << " | "
                << plant_.GetBodyFromFrameId(inspector.GetFrameId(pair.first()))
                       ->name()
                << " [" << inspector.GetName(pair.first()) << " ~ "
                << inspector.GetName(pair.second()) << "]"
                << " " << 1e3 * gap << " :";
      for (int i = 0; i < N_; ++i)
        std::cout << " " << z_plan[i].segment(n_x_ + offset, rays).sum();
      offset += rays;
    }
    // Sources of the planned stage-0 cube angular velocity change: finger
    // forces, palm forces, inputs, and drift (A x + d - x).
    {
      const int w = n_q_ + n_ee_;  // cube angular velocity block
      const VectorXd& lam = z_plan[0].segment(n_x_, n_lambda_);
      const VectorXd& u = z_plan[0].segment(n_x_ + n_lambda_, n_u_);
      const MatrixXd& D = lcs_curr.D()[0];
      Vector3d finger = Vector3d::Zero(), palm = Vector3d::Zero();
      // The last resolve-list entry counts the palm pairs (listed last).
      const size_t palm_pairs =
          sampling_c3_options_.resolve_contacts_to_lists.at(0).back();
      int off = 0;
      for (size_t c = 0; c < resolved_contact_pairs.size(); ++c) {
        const int rays = 2 * friction_dirs.at(c);
        const Vector3d part =
            D.block(w, off, 3, rays) * lam.segment(off, rays);
        (c + palm_pairs < resolved_contact_pairs.size() ? finger : palm) += part;
        off += rays;
      }
      const Vector3d input = lcs_curr.B()[0].block(w, 0, 3, n_u_) * u;
      const VectorXd& x0 = z_plan[0].head(n_x_);
      const Vector3d drift = (lcs_curr.A()[0] * x0 + lcs_curr.d()[0]).segment<3>(w) -
                             x0.segment<3>(w);
      // Joint velocity change at stage 0: drift, input, contact parts.
      const int jv = n_q_;
      const VectorXd jdrift = (lcs_curr.A()[0] * x0 + lcs_curr.d()[0]).segment(jv, n_ee_) -
                              x0.segment(jv, n_ee_);
      const VectorXd jin = lcs_curr.B()[0].block(jv, 0, n_ee_, n_u_) * u;
      const VectorXd jcon = D.block(jv, 0, n_ee_, n_lambda_) * lam;
      std::cout << " | jdrift " << jdrift.transpose() << " | jin " << jin.transpose()
                << " | jcon " << jcon.transpose() << " | v1 "
                << z_plan[std::min(1, N_ - 1)].segment(jv, n_ee_).transpose();
      std::cout << " | dw finger " << finger.transpose() << " palm "
                << palm.transpose() << " u " << input.transpose() << " drift "
                << drift.transpose() << " w1 "
                << z_plan[std::min(1, N_ - 1)].segment<3>(w).transpose();
    }
    // Projection modes at stage 0 (C: delta keeps force, -: delta keeps slack)
    // and final-solution slack per contact (min over rays, scaled units).
    {
      const auto delta = c3_curr_plan_->GetDualDeltaSolution();
      std::cout << " | modes ";
      int off = 0;
      for (size_t c = 0; c < resolved_contact_pairs.size(); ++c) {
        const int rays = 2 * friction_dirs.at(c);
        std::cout << (delta[0].segment(n_x_ + off, rays).sum() > 0 ? 'C' : '-');
        off += rays;
      }
      // Per ray at stage 0: L = force kept, e = slack kept, 0 = both zero.
      std::cout << " | rays ";
      off = 0;
      for (size_t c = 0; c < resolved_contact_pairs.size(); ++c) {
        const int rays = 2 * friction_dirs.at(c);
        for (int r = 0; r < rays; ++r) {
          const double lam = delta[0][n_x_ + off + r];
          const double eta = delta[0][n_x_ + n_lambda_ + n_u_ + off + r];
          std::cout << (lam > 0 ? 'L' : eta > 0 ? 'e' : '0');
        }
        std::cout << ' ';
        off += rays;
      }
      std::cout << " | eta0 "
                << z_plan[0].segment(n_x_ + n_lambda_ + n_u_, n_lambda_).transpose()
                << " | lam0s "
                << c3_curr_plan_->GetForceSolution()[0].transpose();
    }
    std::cout << " | u0 " << z_plan[0].segment(n_x_ + n_lambda_, n_u_).transpose()
              << " | ms " << plan_timing_[0] << " " << plan_timing_[1] << " "
              << plan_timing_[2] << " " << plan_timing_[3] << std::endl;
  }
  }  // C3 (not hybrid LQR)

  // Update execution trajectories.
  // The outgoing DiscreteValues contains this solve's timestamp; Context
  // still contains the previous solve (zero on startup).
  // Measure full joint-space latency for the predicted state. Execution knots
  // retain their measurement clock because x_sol[0] was not advanced in time.
  if (joint_space_) {
    const double elapsed =
        std::chrono::duration<double>(
            std::chrono::high_resolution_clock::now() - start)
            .count();
    filtered_solve_time_ =
        elapsed + controller_params_.control_loop_delay_ms / 1000.;
  }
  const double t = lcs_x_curr->get_timestamp();
  UpdateC3ExecutionTrajectory(x_lcs_curr, t);
  UpdateRepositioningExecutionTrajectory(x_lcs_curr, t);

  // Add delay.
  std::this_thread::sleep_for(
      std::chrono::milliseconds(controller_params_.control_loop_delay_ms));

  // End of control loop cleanup.
  auto finish = std::chrono::high_resolution_clock::now();
  auto elapsed = finish - start;
  double solve_time =
      std::chrono::duration_cast<std::chrono::microseconds>(elapsed).count() /
      1e6;
  filtered_solve_time_ = (1 - solve_time_filter_constant_) * solve_time +
                         (solve_time_filter_constant_)*filtered_solve_time_;
  record_stage(4);
  plan_timing_[5] = 1000 * solve_time;

  return drake::systems::EventStatus::Succeeded();
}

void LLMC3Controller::NormalizeObjectQuaternions(VectorXd* state) const {
  DRAKE_THROW_UNLESS(state != nullptr && state->size() == n_x_);
  for (int object = 0; object < controller_params_.num_objects; ++object) {
    auto quaternion = state->segment<4>(n_ee_ + 7 * object);
    const double norm = quaternion.stableNorm();
    DRAKE_THROW_UNLESS(quaternion.allFinite() && std::isfinite(norm) && norm > 0);
    quaternion /= norm;
  }
}

void LLMC3Controller::UpdateModelContext(const VectorXd& state) const {
  // Both LCS generation and contact-description queries use these contexts.
  // Normalize before initializing either the double or AutoDiff plant so the
  // factory linearizes about unit object quaternions in every actor mode.
  VectorXd normalized_state = state;
  NormalizeObjectQuaternions(&normalized_state);
  if (!joint_space_) {
    UpdateContext(n_q_, n_v_, n_u_, plant_, context_, plant_ad_, context_ad_,
                  normalized_state);
    return;
  }
  // M(q)^-1 depends strongly on articulated joint angles. Linearizing it at
  // the legacy 1000-valued input creates fictitious stiffness of order 1e9,
  // freezing distal coordinates and making the QPs poorly conditioned.
  // Use a feasible gravity-balancing torque at the current configuration.
  plant_.SetPositionsAndVelocities(context_, normalized_state);
  VectorXd nominal = -plant_.MakeActuationMatrix().transpose() *
                     plant_.CalcGravityGeneralizedForces(*context_);
  for (int i = 0; i < n_u_; ++i) {
    const auto& actuator =
        plant_.get_joint_actuator(drake::multibody::JointActuatorIndex(i));
    nominal[i] = std::clamp(nominal[i], -actuator.effort_limit(),
                            actuator.effort_limit());
  }
  UpdateContext(n_q_, n_v_, n_u_, plant_, context_, plant_ad_, context_ad_,
                normalized_state, nominal);
}

void LLMC3Controller::ResolvePredictedEEState(
    const bool& is_teleop, drake::VectorX<double>& x_lcs_curr) const {
  x_from_last_control_loop_ = x_lcs_curr;

  bool in_c3_mode_and_predict =
      sampling_c3_options_.use_predicted_x0_c3 && is_doing_c3_;
  bool in_repos_mode_and_predict =
      sampling_c3_options_.use_predicted_x0_repos && !is_doing_c3_ &&
      llm_sample_is_valid_;

  if (!x_pred_curr_plan_.isZero() && !is_teleop &&
      (in_c3_mode_and_predict || in_repos_mode_and_predict)) {
    // sampling_c3 predicts its single spherical end effector. Predict each
    // spherical end effector (XYZ block) independently, so one actor's reset
    // does not discard the others' predictions. Joint-space actors remain one
    // block.
    const int blocks = joint_space_ ? 1 : num_end_effectors_;
    DRAKE_DEMAND(n_ee_ % blocks == 0);
    const int width = n_ee_ / blocks;
    for (int ee = 0; ee < blocks; ++ee) {
      const int start = ee * width;
      VectorXd curr_ee = x_lcs_curr.segment(start, width);
      VectorXd last_ee = x_from_last_control_loop_.segment(start, width);
      VectorXd pred_ee = x_pred_from_last_control_loop_.segment(start, width);

      if (((curr_ee - last_ee).norm() < (curr_ee - pred_ee).norm()) &&
          (curr_ee - pred_ee).norm() > 0.01 &&
          !x_pred_from_last_control_loop_.isZero() &&
          sampling_c3_options_.use_predicted_x0_reset_mechanism) {
        if (verbose_) {
          std::cout << "RESET x_pred for actor " << ee << " in mode: C3 "
                    << in_c3_mode_and_predict << ", or Repositioning "
                    << in_repos_mode_and_predict << std::endl;
        }
      } else {
        ClampEndEffectorAcceleration(x_lcs_curr, start, width);
      }
    }
  }

  x_pred_from_last_control_loop_ = x_lcs_curr;
}

void LLMC3Controller::ClampEndEffectorAcceleration(
    drake::VectorX<double>& x_lcs_curr, int start, int size) const {
  float approx_loop_dt = std::min(0.1, filtered_solve_time_);
  float nominal_accel = sampling_c3_options_.nominal_ee_accel;
  for (int i = start; i < start + size; i++) {
    x_lcs_curr[i] = std::clamp(
        x_pred_curr_plan_[i],
        x_lcs_curr[i] - nominal_accel * approx_loop_dt * approx_loop_dt,
        x_lcs_curr[i] + nominal_accel * approx_loop_dt * approx_loop_dt);
    x_lcs_curr[n_q_ + i] =
        std::clamp(x_pred_curr_plan_[n_q_ + i],
                   x_lcs_curr[n_q_ + i] - nominal_accel * approx_loop_dt,
                   x_lcs_curr[n_q_ + i] + nominal_accel * approx_loop_dt);
  }
}

void LLMC3Controller::CheckForWorkspaceLimitViolations(
    const TimestampedVector<double>* lcs_x_curr) const {
  if (joint_space_) {
    const auto lower = plant_.GetPositionLowerLimits().head(n_ee_).eval();
    const auto upper = plant_.GetPositionUpperLimits().head(n_ee_).eval();
    const VectorXd current = lcs_x_curr->get_data().head(n_ee_);
    // Drake's simulated mechanical joint stops have small numerical
    // excursions; beyond 1 mrad (e.g. contact pushing a finger past its stop)
    // the C3 stage ends (ComputePlan) instead of the controller throwing.
    const bool inside = (current.array() >= lower.array() - .001).all() &&
                        (current.array() <= upper.array() + .001).all();
    if (!inside && !joint_limit_violation_) {
      int worst = 0;
      const VectorXd excess = (lower - current).cwiseMax(current - upper);
      excess.maxCoeff(&worst);
      drake::log()->warn("LLMC3Controller: joint {} is {:.4f} rad outside its limits",
                         worst, excess[worst]);
    }
    joint_limit_violation_ = !inside;
    if (llm_sample_is_valid_)
      DRAKE_THROW_UNLESS((reposition_target_.array() >= lower.array()).all() &&
                         (reposition_target_.array() <= upper.array()).all());
    return;
  }
  auto check = [this](const Vector3d& p, int ee, const char* source) {
    for (const auto& limit : sampling_c3_options_.workspace_limits) {
      const double value = p.dot(limit.head<3>());
      if (value <= limit[3] || value >= limit[4]) {
        throw std::runtime_error(std::string(source) + " end-effector " +
            std::to_string(ee) + " violates workspace limits");
      }
    }
    if (!sampling_c3_options_.end_effector_workspace_limits.empty()) {
      for (const auto& limit : sampling_c3_options_.end_effector_workspace_limits[ee]) {
        const double value = p.dot(limit.head<3>());
        if (value < limit[3] || value > limit[4]) {
          throw std::runtime_error(std::string(source) + " end-effector " +
              std::to_string(ee) + " violates its individual workspace");
        }
      }
    }
    const double r = p.head<2>().norm();
    if (r < sampling_c3_options_.robot_radius_limits[0] ||
        r > sampling_c3_options_.robot_radius_limits[1]) {
      throw std::runtime_error(std::string(source) + " end-effector " +
          std::to_string(ee) + " violates robot radius limits");
    }
  };
  for (int ee = 0; ee < num_end_effectors_; ++ee) {
    check(lcs_x_curr->get_data().segment<3>(3 * ee), ee, "Current");
    if (llm_sample_is_valid_) {
      check(reposition_target_.segment<3>(3 * ee), ee, "Sample");
    }
  }
}

MatrixXd LLMC3Controller::QuaternionCostBlock(const VectorXd& quat,
                                             const VectorXd& quat_desired) const {
  MatrixXd Q_quaternion_dependent_cost =
      hessian_of_squared_quaternion_angle_difference(quat, quat_desired);
  double min_eigval =
      Q_quaternion_dependent_cost.eigenvalues().real().minCoeff();
  MatrixXd Q_quaternion_dependent_regularizers_part_1 =
      std::max(0.0, -min_eigval) * MatrixXd::Identity(4, 4);
  MatrixXd Q_quaternion_dependent_regularizers_part_2 =
      quat_desired * quat_desired.transpose();
  // As in iC3's UpdateQuaternionCosts: keep the block strictly positive
  // definite, since the regularized Hessian can still be singular.
  MatrixXd Q_quaternion_dependent_regularizers_part_3 =
      1e-4 * MatrixXd::Identity(4, 4);
  return sampling_c3_options_.q_quaternion_dependent_weight *
         (Q_quaternion_dependent_cost +
          Q_quaternion_dependent_regularizers_part_1 +
          sampling_c3_options_.q_quaternion_dependent_regularizer_fraction *
              Q_quaternion_dependent_regularizers_part_2 +
          Q_quaternion_dependent_regularizers_part_3);
}

void LLMC3Controller::UpdateCostMatrices(
    const drake::VectorX<double>& x_lcs_curr,
    const BasicVector<double>& x_lcs_des, const C3Options& c3_options) const {
  Q_.clear();
  R_.clear();
  G_.clear();
  U_.clear();
  double discount_factor = 1;

  for (int i = 0; i < N_ + 1; ++i) {
    Q_.push_back(discount_factor * c3_options.Q);
    discount_factor *= c3_options.gamma;
    if (i < N_) {
      R_.push_back(discount_factor * c3_options.R);
      G_.push_back(c3_options.G);
      U_.push_back(c3_options.U);
    }
  }

  if (sampling_c3_options_.use_quaternion_dependent_cost &&
      crossed_cost_switching_threshold_) {
    for (int i = 0; i < controller_params_.num_objects; i++) {
      VectorXd quat = (x_lcs_curr.segment(n_ee_ + 7 * i, 4));
      VectorXd quat_desired = x_lcs_des.get_value().segment(n_ee_ + 7 * i, 4);
      const MatrixXd block = QuaternionCostBlock(quat, quat_desired);
      double discount_factor_q = 1;
      for (int timestep_i = 0; timestep_i < N_ + 1; ++timestep_i) {
        Q_[timestep_i].block(n_ee_ + 7 * i, n_ee_ + 7 * i, 4, 4) =
            discount_factor_q * block;
        discount_factor_q *= sampling_c3_options_.gamma;
      }
    }
  }
}

vector<SortedPair<GeometryId>> LLMC3Controller::GetClosestPairsOnePerObjectGeometry(
    const MultibodyPlant<double>& plant, const Context<double>& context,
    const vector<SortedPair<GeometryId>>& pairs, int num_to_select) {
  return ClosestContactPairsOnePerObjectGeometry(plant, context, pairs,
                                                 num_to_select);
}

vector<SortedPair<GeometryId>> LLMC3Controller::GetClosestPairsOnePerBodyPair(
    const MultibodyPlant<double>& plant, const Context<double>& context,
    const vector<SortedPair<GeometryId>>& pairs, int num_to_select,
    const std::map<drake::multibody::BodyIndex, drake::multibody::BodyIndex>&
        body_alias) {
  if (num_to_select == 0) return {};
  DRAKE_DEMAND(num_to_select <= static_cast<int>(pairs.size()));
  const auto& inspector =
      plant.get_geometry_query_input_port()
          .Eval<drake::geometry::QueryObject<double>>(context)
          .inspector();
  const auto body_of = [&](GeometryId id) {
    const auto body = plant.GetBodyFromFrameId(inspector.GetFrameId(id))->index();
    const auto alias = body_alias.find(body);
    return alias == body_alias.end() ? body : alias->second;
  };
  vector<std::pair<double, int>> order;
  for (int k = 0; k < static_cast<int>(pairs.size()); ++k) {
    c3::multibody::GeomGeomCollider collider(plant, pairs[k]);
    order.emplace_back(collider.GetGeometryQueryResult(context).distance, k);
  }
  std::sort(order.begin(), order.end());
  vector<SortedPair<GeometryId>> selected;
  vector<SortedPair<drake::multibody::BodyIndex>> used;
  vector<int> skipped;
  for (const auto& [distance, k] : order) {
    if (static_cast<int>(selected.size()) == num_to_select) break;
    const SortedPair<drake::multibody::BodyIndex> bodies(
        body_of(pairs[k].first()), body_of(pairs[k].second()));
    if (std::find(used.begin(), used.end(), bodies) != used.end()) {
      skipped.push_back(k);
      continue;
    }
    used.push_back(bodies);
    selected.push_back(pairs[k]);
  }
  for (int k : skipped) {
    if (static_cast<int>(selected.size()) == num_to_select) break;
    selected.push_back(pairs[k]);
  }
  return selected;
}

vector<SortedPair<GeometryId>> LLMC3Controller::GetResolvedContactPairs(
    const MultibodyPlant<double>& plant, const Context<double>& context,
    const vector<vector<SortedPair<GeometryId>>>& contact_geoms,
    const vector<int>& resolve_contacts_to_list,
    vector<int> num_friction_directions, bool verbose) const {
  int n_contacts = std::accumulate(resolve_contacts_to_list.begin(),
                                   resolve_contacts_to_list.end(), 0);
  vector<SortedPair<GeometryId>> resolved_contacts;
  resolved_contacts.clear();

  for (int i = 0; i < contact_geoms.size(); i++) {
    DRAKE_DEMAND(contact_geoms[i].size() >= resolve_contacts_to_list[i]);

    const int num_to_select = resolve_contacts_to_list[i];
    const bool one_per_object_geometry =
        std::find(one_contact_per_object_geometry_groups_.begin(),
                  one_contact_per_object_geometry_groups_.end(),
                  i) != one_contact_per_object_geometry_groups_.end();
    const bool one_per_body_pair =
        std::find(one_contact_per_body_pair_groups_.begin(),
                  one_contact_per_body_pair_groups_.end(),
                  i) != one_contact_per_body_pair_groups_.end();
    const bool spread =
        std::find(spread_contact_groups_.begin(), spread_contact_groups_.end(),
                  i) != spread_contact_groups_.end();
    DRAKE_DEMAND(!(one_per_object_geometry && one_per_body_pair));
    DRAKE_DEMAND(!(spread && (one_per_object_geometry || one_per_body_pair)));
    auto active_contacts =
        spread ? SpreadContactPairsOnePerObjectGeometry(
                     plant, context, contact_geoms[i], num_to_select,
                     spread_touch_distance_)
        : one_per_object_geometry
            ? GetClosestPairsOnePerObjectGeometry(plant, context,
                                                  contact_geoms[i],
                                                  num_to_select)
        : one_per_body_pair
            ? GetClosestPairsOnePerBodyPair(plant, context, contact_geoms[i],
                                            num_to_select,
                                            contact_resolution_body_alias_)
            : LCSFactory::GetNClosestContactPairs(plant, context,
                                                  contact_geoms[i],
                                                  num_to_select);
    if (!active_contacts.empty()) {
      resolved_contacts.insert(resolved_contacts.end(), active_contacts.begin(),
                               active_contacts.end());
    }
  }
  DRAKE_DEMAND(resolved_contacts.size() == n_contacts);
  return resolved_contacts;
}

double LLMC3Controller::PlanarEndEffectorHeight(
    const Eigen::Vector3d& position) const {
  if (sampling_c3_options_.include_walls && sampling_params_.sample_on_wall) {
    for (int axis : {0, 1}) {
      const double lower = sampling_c3_options_.workspace_limits[axis][3];
      const double upper = sampling_c3_options_.workspace_limits[axis][4];
      const double margin = sampling_c3_options_.workspace_margins;
      if ((position[axis] <= lower + 0.05 && position[axis] >= lower - margin) ||
          (position[axis] >= upper - 0.05 && position[axis] <= upper + margin)) {
        return sampling_params_.z_height + 0.01;
      }
    }
  }
  return sampling_params_.z_height;
}

void LLMC3Controller::UpdateC3ExecutionTrajectory(
    const VectorXd& x_lcs, const double& t_context) const {
  vector<VectorXd> u_sol = PlanInputSolution();
  vector<VectorXd> x_sol = PlanStateSolution();
  const double plan_dt = PlanDt();  // The plan's knot spacing.

  MatrixXd knots = MatrixXd::Zero(n_x_, N_);
  VectorXd timestamps = VectorXd::Zero(N_);

  for (int i = 0; i < N_; i++) {
    knots.col(i) = x_sol[i];
    // Without use_predicted_x0_c3, joint-space x_sol[0] is the measured
    // state at t_context, not a state predicted at the solver's arrival time:
    // keep that measurement clock so the executor consumes the appropriate
    // future knot when the plan arrives. With it (as the Franka), x_sol[0] is
    // the previous plan's state one solve later: the plan starts then.
    const bool predicted = sampling_c3_options_.use_predicted_x0_c3 && is_doing_c3_;
    timestamps[i] =
        t_context +
        (!predicted && (joint_space_ || measurement_clock_) ? 0. : filtered_solve_time_) +
        i * plan_dt;
  }

  if (is_doing_c3_) {
    if (filtered_solve_time_ < (N_ - 1) * plan_dt) {
      int last_passed_index = filtered_solve_time_ / plan_dt;
      double fraction_to_next_index =
          (filtered_solve_time_ / plan_dt) - (double)last_passed_index;
      x_pred_curr_plan_ =
          knots.col(last_passed_index) +
          fraction_to_next_index *
              (knots.col(last_passed_index + 1) - knots.col(last_passed_index));
    } else {
      x_pred_curr_plan_ = knots.col(N_ - 1);
    }
  }

  // For planar demos, overwrite the C3 plan to keep the EE height constant and
  // EE velocity zero.
  if (sampling_c3_options_.planar_demo) {
    for (int i = 0; i < N_; i++) {
      for (int ee = 0; ee < num_end_effectors_; ++ee) {
        knots(3 * ee + 2, i) =
            PlanarEndEffectorHeight(x_sol[0].segment<3>(3 * ee));
        knots(n_q_ + 3 * ee + 2, i) = 0;
      }
    }
  }

  // Add end effector position target to LCM Trajectory.
  LcmTrajectory::Trajectory ee_traj;
  ee_traj.traj_name = ActorPositionName();
  ee_traj.datatypes = vector<std::string>(n_ee_, "double");
  ee_traj.datapoints = knots(seqN(0, n_ee_), seqN(0, N_));
  ee_traj.time_vector = timestamps.cast<double>();
  c3_execution_lcm_traj_.ClearTrajectories();
  c3_execution_lcm_traj_.AddTrajectory(ee_traj.traj_name, ee_traj);
  if (joint_space_) {
    auto velocity = ee_traj;
    velocity.traj_name = "joint_velocity_target";
    velocity.datapoints = knots.middleRows(n_q_, n_ee_);
    c3_execution_lcm_traj_.AddTrajectory(velocity.traj_name, velocity);
    auto acceleration = velocity;
    acceleration.traj_name = "joint_acceleration_target";
    for (int i = 0; i < N_; ++i) {
      const VectorXd& next = i + 1 < N_ ? x_sol[i + 1]
          : dynamically_feasible_curr_plan_[N_];
      acceleration.datapoints.col(i) =
          (next.segment(n_q_, n_ee_) - x_sol[i].segment(n_q_, n_ee_)) / plan_dt;
    }
    c3_execution_lcm_traj_.AddTrajectory(acceleration.traj_name, acceleration);
  }

  // Add end effector orientation target, if enabled.
  IncludeEEOrientationTargetIfEnabled(&c3_execution_lcm_traj_,
                                      ee_position_curr_.head<3>(), timestamps);

  // Add end effector force target to LCM Trajectory.
  MatrixXd force_samples = MatrixXd::Zero(n_ee_, N_);
  for (int i = 0; i < N_; i++) {
    force_samples.col(i) = u_sol[i];
  }
  if (remove_actor_gravity_) {
    // tau_g < 0 along z: adding it removes the actor's weight from u.
    const VectorXd actor_gravity =
        plant_.MakeActuationMatrix().transpose() *
        plant_.CalcGravityGeneralizedForces(*context_);
    force_samples.colwise() += actor_gravity;
  }
  LcmTrajectory::Trajectory force_traj;
  force_traj.traj_name = ActorInputName();
  force_traj.datatypes = vector<std::string>(force_samples.rows(), "double");
  force_traj.datapoints = force_samples;
  force_traj.time_vector = timestamps.cast<double>();
  c3_execution_lcm_traj_.AddTrajectory(force_traj.traj_name, force_traj);
}

void LLMC3Controller::UpdateRepositioningExecutionTrajectory(
    const VectorXd& x_lcs, const double& t_context) const {
  MatrixXd knots;
  if (!is_doing_c3_ && llm_sample_is_valid_) {
    // 1. If llm_sample_is_valid_ = true and the controller is in repositioning mode,
    // reposition to the sample.
    knots = x_lcs.replicate(1, N_);
    finished_reposition_flag_ = true;
    holding_ = false;
    if (joint_space_) {
      const VectorXd delta = reposition_target_ - x_lcs.head(n_ee_);
      const double speed =
          std::min(std::abs(sampling_c3_options_.ee_velocity_limits[1]),
                   reposition_params_.speed);
      const double duration = delta.cwiseAbs().maxCoeff() / speed;
      finished_reposition_flag_ = delta.cwiseAbs().maxCoeff() < .005;
      for (int i = 0; i < N_; ++i) {
        const double time = i * dt_;
        const double fraction =
            duration > 1e-9 ? std::min(1., time / duration) : 1.;
        knots.col(i).head(n_ee_) += fraction * delta;
        knots.col(i).segment(n_q_, n_ee_) =
            time < duration ? (delta / duration).eval() : VectorXd::Zero(n_ee_);
      }
    } else {
      const int single_nq = n_q_ - n_ee_ + 3;
      const int single_nx = n_x_ - 2 * n_ee_ + 6;
      for (int ee = 0; ee < num_end_effectors_; ++ee) {
        VectorXd single_state(single_nx);
        single_state << x_lcs.segment(3 * ee, 3),
            x_lcs.segment(n_ee_, n_q_ - n_ee_), x_lcs.segment(n_q_ + 3 * ee, 3),
            x_lcs.tail(n_v_ - n_ee_);
        bool finished = false;
        const MatrixXd single_knots =
            Reposition(single_nq, single_nx, N_, single_state,
                       reposition_target_.segment<3>(3 * ee), dt_, is_doing_c3_,
                       finished, reposition_params_, sampling_c3_options_);
        knots.middleRows(3 * ee, 3) = single_knots.topRows(3);
        knots.middleRows(n_q_ + 3 * ee, 3) =
            single_knots.middleRows(single_nq, 3);
        finished_reposition_flag_ = finished_reposition_flag_ && finished;
      }
    }

    if (filtered_solve_time_ < (N_ - 1) * dt_) {
      int last_passed_index = filtered_solve_time_ / dt_;
      double fraction_to_next_index =
          (filtered_solve_time_ / dt_) - (double)last_passed_index;
      x_pred_curr_plan_ =
          knots.col(last_passed_index) +
          fraction_to_next_index *
              (knots.col(last_passed_index + 1) - knots.col(last_passed_index));
    } else {
      x_pred_curr_plan_ = knots.col(N_ - 1);
    }
  } else {
    // 2. If in repositioning mode and llm_sample_is_valid_ = false (or in C3 mode),
    // hold still: at the actor positions where the wait for a sample began
    // (re-targeting the measured positions every solve would let them drift).
    if (is_doing_c3_) {
      holding_ = false;
    } else if (!holding_) {
      holding_ = true;
      hold_ee_position_ = x_lcs.head(n_ee_);
    }
    VectorXd held = x_lcs;
    if (holding_) held.head(n_ee_) = hold_ee_position_;
    held.segment(n_q_, n_v_).setZero();
    knots = held.replicate(1, N_);
    finished_reposition_flag_ = false;
    x_pred_curr_plan_ = held;
  }

  VectorXd timestamps = VectorXd::Zero(N_);
  for (int i = 0; i < N_; i++) {
    timestamps[i] = t_context + filtered_solve_time_ + (i)*dt_;
  }

  LcmTrajectory::Trajectory ee_traj;
  ee_traj.traj_name = ActorPositionName();
  ee_traj.datatypes = vector<std::string>(n_ee_, "double");
  ee_traj.datapoints = knots(seqN(0, n_ee_), seqN(0, N_));
  ee_traj.time_vector = timestamps.cast<double>();
  repos_execution_lcm_traj_.ClearTrajectories();
  repos_execution_lcm_traj_.AddTrajectory(ee_traj.traj_name, ee_traj);
  if (joint_space_) {
    auto velocity = ee_traj;
    velocity.traj_name = "joint_velocity_target";
    velocity.datapoints = knots.middleRows(n_q_, n_ee_);
    repos_execution_lcm_traj_.AddTrajectory(velocity.traj_name, velocity);
  }

  IncludeEEOrientationTargetIfEnabled(&repos_execution_lcm_traj_,
                                      ee_position_curr_.head<3>(), timestamps);

  MatrixXd force_samples = MatrixXd::Zero(n_ee_, N_);
  LcmTrajectory::Trajectory force_traj;
  force_traj.traj_name = ActorInputName();
  force_traj.datatypes = vector<std::string>(force_samples.rows(), "double");
  force_traj.datapoints = force_samples;
  force_traj.time_vector = timestamps.cast<double>();
  repos_execution_lcm_traj_.AddTrajectory(force_traj.traj_name, force_traj);
}

void LLMC3Controller::KeepTrackOfC3ModeProgress(
    const drake::VectorX<double>& x_lcs_curr,
    const BasicVector<double>& x_lcs_final_des, bool& met_minimum_progress,
    const bool& print_current_pos_and_rot_cost) const {
  bool updated_cost = false;
  bool updated_config_cost = false;
  bool updated_pos_or_rot = false;
  double cost_progress_fraction = -INFINITY;  // Negative means progress.

  // Accumulate costs across all objects.
  double curr_pos_and_rot_cost = 0;
  for (int i = 0; i < controller_params_.num_objects; i++) {
    MatrixXd Q_pos_and_rot = Q_[0].block(n_ee_ + 7 * i, n_ee_ + 7 * i, 7, 7);
    VectorXd pos_and_rot_error_vec =
        x_lcs_curr.segment(n_ee_ + 7 * i, 7) -
        x_lcs_final_des.get_value().segment(n_ee_ + 7 * i, 7);
    curr_pos_and_rot_cost += pos_and_rot_error_vec.transpose() * Q_pos_and_rot *
                             pos_and_rot_error_vec;
  }

  // Check C3 plan cost if available.
  if (c3_curr_plan_) {
    double c3_cost = 0;
    auto z_sol = PlanFullSolution();
    for (int i = 0; i < N_; i++) {
      VectorXd x_err = z_sol[i].head(n_x_) - x_lcs_final_des.get_value();
      VectorXd u_val = z_sol[i].tail(n_u_);
      c3_cost += (x_err.transpose() * Q_[i] * x_err).value() +
                 (u_val.transpose() * R_[i] * u_val).value();
    }
    if ((c3_cost < lowest_cost_) || (lowest_cost_ == -1.0)) {
      lowest_cost_ = c3_cost;
      updated_cost = true;
    }
  }

  if ((curr_pos_and_rot_cost < lowest_pos_and_rot_current_cost_) ||
      (lowest_pos_and_rot_current_cost_ == -1.0)) {
    lowest_pos_and_rot_current_cost_ = curr_pos_and_rot_cost;
    updated_config_cost = true;
  }
  if ((current_position_error_ < lowest_position_error_) ||
      (lowest_position_error_ == -1.0)) {
    lowest_position_error_ = current_position_error_;
    updated_pos_or_rot = true;
  }
  if ((current_orientation_error_ < lowest_orientation_error_) ||
      (lowest_orientation_error_ == -1.0)) {
    lowest_orientation_error_ = current_orientation_error_;
    updated_pos_or_rot = true;
  }

  object_config_cost_history_.push(curr_pos_and_rot_cost);
  int max_history_length = progress_params_.progress_enforced_over_n_loops;
  if (object_config_cost_history_.size() > max_history_length) {
    object_config_cost_history_.pop();
  }
  if (object_config_cost_history_.size() == max_history_length) {
    cost_progress_fraction =
        ((object_config_cost_history_.back() -
          object_config_cost_history_.front()) /
         object_config_cost_history_.front());
  }

  if (print_current_pos_and_rot_cost) {
    std::cout << "Current rot and pos cost: " << curr_pos_and_rot_cost
              << std::endl;
  }

  ProgressMetric progress_metric = progress_params_.track_c3_progress_via;
  if (((progress_metric == ProgressMetric::kC3Cost) && updated_cost) ||
      ((progress_metric == ProgressMetric::kConfigCost) &&
       updated_config_cost) ||
      ((progress_metric == ProgressMetric::kPosOrRotCost) &&
       updated_pos_or_rot)) {
    best_progress_steps_ago_ = 0;
  } else {
    best_progress_steps_ago_++;
  }

  int num_control_loops_to_wait = progress_params_.num_control_loops_to_wait;
  if (!crossed_cost_switching_threshold_) {
    num_control_loops_to_wait =
        progress_params_.num_control_loops_to_wait_position;
  }
  if (progress_metric == ProgressMetric::kConfigCostDrop) {
    if (cost_progress_fraction >
        -progress_params_.progress_enforced_cost_drop) {
      met_minimum_progress = false;
    }
  } else if (best_progress_steps_ago_ > num_control_loops_to_wait) {
    met_minimum_progress = false;
  }
}

void LLMC3Controller::EndC3StageOnFailure(const std::string& why) const {
  drake::log()->warn(
      "LLMC3Controller: {}; ending the C3 stage (the hand freezes and a new "
      "proposal is requested).", why);
  is_doing_c3_ = false;
  lqr_policy_valid_ = false;
  prev_is_doing_c3_ = false;
  llm_sample_is_valid_ = false;
  prev_sample_input_ = reposition_target_;
  finished_reposition_flag_ = false;
  pursued_target_source_ = PursuedTargetSource::kNoTarget;
  mode_switch_reason_ = kC3SolveFailure;
  c3_failure_pending_ = true;
  ResetProgressMetrics();
}

void LLMC3Controller::ResetProgressMetrics() const {
  lowest_cost_ = -1.0;
  lowest_pos_and_rot_current_cost_ = -1.0;
  lowest_position_error_ = -1.0;
  lowest_orientation_error_ = -1.0;
  best_progress_steps_ago_ = 0;
  while (!object_config_cost_history_.empty()) {
    object_config_cost_history_.pop();
  }
}

void LLMC3Controller::IncludeEEOrientationTargetIfEnabled(
    LcmTrajectory* lcm_trajectory, const Vector3d& ee_position,
    const VectorXd& timestamps) const {
  if (adaptive_ee_tilt_) {
    int num_knots = timestamps.size();
    MatrixXd ee_orientations = MatrixXd::Zero(4, num_knots);

    if (controller_params_.tilt_ee_away_from_object.value_or(false)) {
      // Fixed tilt with the flange pointing away from the (first) object, so
      // only the ball can touch it.
      const Vector3d object = x_from_last_control_loop_.segment<3>(n_ee_ + 4);
      Quaterniond q = TiltEndEffectorToward(
          TiltLeanAway(ee_position, object, tilt_footprint_),
          reposition_params_.max_tilt_angle * M_PI / 180.0);
      if (!TiltAllowedAtRadius(ee_position,
                               controller_params_.tilt_ee_radius_limits)) {
        q = Quaterniond::Identity();  // Near the reach limits: stay vertical.
      }
      ee_orientations.colwise() = Vector4d(q.w(), q.x(), q.y(), q.z());
      LcmTrajectory::Trajectory ee_orientation_traj;
      ee_orientation_traj.traj_name = "end_effector_orientation_target";
      ee_orientation_traj.datatypes = vector<std::string>(4, "double");
      ee_orientation_traj.datapoints = ee_orientations;
      ee_orientation_traj.time_vector = timestamps.cast<double>();
      lcm_trajectory->AddTrajectory(ee_orientation_traj.traj_name,
                                    ee_orientation_traj);
      return;
    }

    Vector3d direction = ee_position - workspace_center_;
    Matrix3d rot;
    rot << 0, 1, 0, -1, 0, 0, 0, 0, 1;

    direction[2] = 0;
    direction = rot * direction;

    double theta = (direction.norm() / max_ee_dist_from_workspace_center_) *
                   reposition_params_.max_tilt_angle * M_PI / 180.0;
    direction.normalize();

    AngleAxisd angle_axis(theta, direction);
    Quaterniond q_rotated(angle_axis);
    Vector4d q_vec(q_rotated.w(), q_rotated.x(), q_rotated.y(), q_rotated.z());

    for (int i = 0; i < num_knots; i++) {
      ee_orientations.col(i) = q_vec;
    }

    LcmTrajectory::Trajectory ee_orientation_traj;
    ee_orientation_traj.traj_name = "end_effector_orientation_target";
    ee_orientation_traj.datatypes =
        vector<std::string>(ee_orientations.rows(), "double");
    ee_orientation_traj.datapoints = ee_orientations;
    ee_orientation_traj.time_vector = timestamps.cast<double>();

    lcm_trajectory->AddTrajectory(ee_orientation_traj.traj_name,
                                  ee_orientation_traj);
  }
}

// Output port handlers for current plan
void LLMC3Controller::OutputC3SolutionCurrPlanActor(
    const drake::systems::Context<double>& context,
    dairlib::lcmt_timestamped_saved_traj* output) const {
  double t = context.get_discrete_state(plan_start_time_index_)[0] +
             (joint_space_ ? 0. : filtered_solve_time_);

  auto c3_solution = std::make_unique<C3Output::C3Solution>();
  c3_solution->x_sol_ = MatrixXf::Zero(n_q_ + n_v_, N_);
  c3_solution->lambda_sol_ = MatrixXf::Zero(n_lambda_, N_);
  c3_solution->u_sol_ = MatrixXf::Zero(n_u_, N_);
  c3_solution->time_vector_ = VectorXf::Zero(N_);

  auto z_sol = PlanFullSolution();
  for (int i = 0; i < N_; i++) {
    c3_solution->time_vector_(i) = t + i * PlanDt();
    c3_solution->x_sol_.col(i) = z_sol[i].segment(0, n_x_).cast<float>();
    c3_solution->lambda_sol_.col(i) =
        z_sol[i].segment(n_x_, n_lambda_).cast<float>();
    c3_solution->u_sol_.col(i) =
        z_sol[i].segment(n_x_ + n_lambda_, n_u_).cast<float>();
  }

  MatrixXd knots = MatrixXd::Zero(2 * n_ee_, N_);
  knots.topRows(n_ee_) = c3_solution->x_sol_.topRows(n_ee_).cast<double>();
  knots.bottomRows(n_ee_) =
      c3_solution->x_sol_.bottomRows(n_v_).topRows(n_ee_).cast<double>();

  LcmTrajectory::Trajectory end_effector_traj;
  end_effector_traj.traj_name = ActorPositionName();
  end_effector_traj.datatypes = vector<std::string>(knots.rows(), "double");
  end_effector_traj.datapoints = knots;
  end_effector_traj.time_vector = c3_solution->time_vector_.cast<double>();
  LcmTrajectory lcm_traj({end_effector_traj}, {ActorPositionName()},
                         ActorPositionName(), ActorPositionName(), false);

  VectorXd ee_pos =
      (is_doing_c3_ || !llm_sample_is_valid_) ? ee_position_curr_
                                              : reposition_target_;
  IncludeEEOrientationTargetIfEnabled(&lcm_traj, ee_pos.head<3>(),
                                      c3_solution->time_vector_.cast<double>());

  MatrixXd force_samples = c3_solution->u_sol_.cast<double>();
  LcmTrajectory::Trajectory force_traj;
  force_traj.traj_name = ActorInputName();
  force_traj.datatypes = vector<std::string>(force_samples.rows(), "double");
  force_traj.datapoints = force_samples;
  force_traj.time_vector = c3_solution->time_vector_.cast<double>();
  lcm_traj.AddTrajectory(force_traj.traj_name, force_traj);

  output->saved_traj = lcm_traj.GenerateLcmObject();
  output->utime = context.get_time() * 1e6;
}

void LLMC3Controller::OutputC3SolutionCurrPlanObject(
    const drake::systems::Context<double>& context,
    dairlib::lcmt_timestamped_saved_traj* output) const {
  double t = context.get_discrete_state(plan_start_time_index_)[0] +
             (joint_space_ ? 0. : filtered_solve_time_);

  auto c3_solution = std::make_unique<C3Output::C3Solution>();
  c3_solution->x_sol_ = MatrixXf::Zero(n_q_ + n_v_, N_);
  c3_solution->lambda_sol_ = MatrixXf::Zero(n_lambda_, N_);
  c3_solution->u_sol_ = MatrixXf::Zero(n_u_, N_);
  c3_solution->time_vector_ = VectorXf::Zero(N_);
  auto z_sol = PlanFullSolution();

  for (int i = 0; i < N_; i++) {
    c3_solution->time_vector_(i) = t + i * PlanDt();
    c3_solution->x_sol_.col(i) = z_sol[i].segment(0, n_x_).cast<float>();
    c3_solution->lambda_sol_.col(i) =
        z_sol[i].segment(n_x_, n_lambda_).cast<float>();
    c3_solution->u_sol_.col(i) =
        z_sol[i].segment(n_x_ + n_lambda_, n_u_).cast<float>();
  }

  vector<LcmTrajectory::Trajectory> object_trajs;
  vector<std::string> traj_names;
  for (int i = 0; i < controller_params_.num_objects; i++) {
    MatrixXd knots = MatrixXd::Zero(6, N_);
    knots.topRows(3) =
        c3_solution->x_sol_.middleRows(n_ee_ + 4 + 7 * i, 3).cast<double>();
    knots.bottomRows(3) =
        c3_solution->x_sol_.middleRows(n_q_ + n_ee_ + 3 + 6 * i, 3).cast<double>();

    LcmTrajectory::Trajectory object_traj;
    object_traj.traj_name = "object_position_target_" + std::to_string(i);
    object_traj.datatypes = vector<std::string>(knots.rows(), "double");
    object_traj.datapoints = knots;
    object_traj.time_vector = c3_solution->time_vector_.cast<double>();

    object_trajs.push_back(object_traj);
    traj_names.push_back("object_position_target_" + std::to_string(i));
  }
  LcmTrajectory lcm_traj(object_trajs, traj_names, "object_targets",
                         "object_targets", false);

  for (int i = 0; i < controller_params_.num_objects; i++) {
    LcmTrajectory::Trajectory object_orientation_traj;
    MatrixXd orientation_sample =
        c3_solution->x_sol_.middleRows(n_ee_ + 7 * i, 4).cast<double>();

    object_orientation_traj.traj_name =
        "object_orientation_target_" + std::to_string(i);
    object_orientation_traj.datatypes =
        vector<std::string>(orientation_sample.rows(), "double");
    object_orientation_traj.datapoints = orientation_sample;
    object_orientation_traj.time_vector =
        c3_solution->time_vector_.cast<double>();
    lcm_traj.AddTrajectory(object_orientation_traj.traj_name,
                           object_orientation_traj);
  }

  output->saved_traj = lcm_traj.GenerateLcmObject();
  output->utime = context.get_time() * 1e6;
}

void LLMC3Controller::OutputC3SolutionCurrPlan(
    const drake::systems::Context<double>& context,
    C3Output::C3Solution* c3_solution) const {
  double t = context.get_discrete_state(plan_start_time_index_)[0] +
             (joint_space_ ? 0. : filtered_solve_time_);

  auto z_sol = PlanFullSolution();
  for (int i = 0; i < N_; i++) {
    c3_solution->time_vector_(i) = t + i * PlanDt();
    c3_solution->x_sol_.col(i) = z_sol[i].segment(0, n_x_).cast<float>();
    c3_solution->lambda_sol_.col(i) =
        z_sol[i].segment(n_x_, n_lambda_).cast<float>();
    c3_solution->u_sol_.col(i) =
        z_sol[i].segment(n_x_ + n_lambda_, n_u_).cast<float>();
  }
}

void LLMC3Controller::OutputC3IntermediatesCurrPlan(
    const drake::systems::Context<double>& context,
    C3Output::C3Intermediates* c3_intermediates) const {
  double t = context.get_discrete_state(plan_start_time_index_)[0] +
             (joint_space_ ? 0. : filtered_solve_time_);
  auto z_sol_curr_plan = PlanFullSolution();
  // The hybrid LQR has no ADMM duals.
  auto delta_curr_plan = hybrid_lqr_ ? vector<VectorXd>(N_, VectorXd::Zero(n_z_))
                                     : c3_curr_plan_->GetDualDeltaSolution();
  auto w_curr_plan = hybrid_lqr_ ? vector<VectorXd>(N_, VectorXd::Zero(n_z_))
                                 : c3_curr_plan_->GetDualWSolution();

  for (int i = 0; i < N_; i++) {
    c3_intermediates->time_vector_(i) = t + i * dt_;
    c3_intermediates->z_.col(i) = z_sol_curr_plan[i].cast<float>();
    c3_intermediates->w_.col(i) = w_curr_plan[i].cast<float>();
    c3_intermediates->delta_.col(i) = delta_curr_plan[i].cast<float>();
  }
}

void LLMC3Controller::OutputLCSContactJacobianCurrPlan(
    const drake::systems::Context<double>& context,
    vector<LCSContactDescription>* lcs_contact_descriptions) const {
  const TimestampedVector<double>* lcs_x =
      (TimestampedVector<double>*)this->EvalVectorInput(context,
                                                        lcs_state_input_port_);

  VectorXd x = lcs_x->get_data();
  // When in repositioning mode, linearize about the sample location from the input port.
  if (!is_doing_c3_ && llm_sample_is_valid_) {
    const BasicVector<double>* sample =
        this->template EvalVectorInput<BasicVector>(context,
                                                     sample_input_port_);
    if (sample != nullptr) {
      x.head(n_ee_) = sample->get_value().head(n_ee_);
    } else {
      x.head(n_ee_) = reposition_target_;
    }
    x.segment(n_q_, n_ee_).setZero();
  }

  UpdateModelContext(x);

  LCSFactoryOptions lcs_factory_options =
      sampling_c3_options_.GetLCSFactoryOptions(
          crossed_cost_switching_threshold_);

  vector<SortedPair<GeometryId>> resolved_contact_pairs =
      GetResolvedContactPairs(
          plant_, *context_, contact_pairs_,
          sampling_c3_options_.resolve_contacts_to,
          sampling_c3_options_.num_friction_directions_per_contact.value(),
          verbose_);

  *lcs_contact_descriptions =
      LCSFactory(plant_, *context_, plant_ad_, *context_ad_,
                 resolved_contact_pairs, lcs_factory_options)
          .GetContactDescriptions();

  // Revert context to current system state.
  UpdateModelContext(lcs_x->get_data());
}

// Output port handlers for executing C3 and repositioning ports
void LLMC3Controller::OutputC3TrajExecuteActor(
    const drake::systems::Context<double>& context,
    dairlib::lcmt_timestamped_saved_traj* output_c3_execution_lcm_traj) const {
  if (joint_space_) {
    output_c3_execution_lcm_traj->saved_traj =
        c3_execution_lcm_traj_.GenerateLcmObject();
    output_c3_execution_lcm_traj->utime =
        std::llround(context.get_time() * 1e6);
    return;
  }

  LcmTrajectory::Trajectory end_effector_traj =
      c3_execution_lcm_traj_.GetTrajectory(ActorPositionName());
  DRAKE_DEMAND(end_effector_traj.datapoints.rows() == n_ee_);
  LcmTrajectory lcm_traj({end_effector_traj}, {ActorPositionName()},
                         ActorPositionName(), ActorPositionName(), false);

  if (adaptive_ee_tilt_) {
    LcmTrajectory::Trajectory ee_orientation_traj =
        c3_execution_lcm_traj_.GetTrajectory("end_effector_orientation_target");
    lcm_traj.AddTrajectory(ee_orientation_traj.traj_name, ee_orientation_traj);
  }

  LcmTrajectory::Trajectory force_traj =
      c3_execution_lcm_traj_.GetTrajectory(ActorInputName());
  lcm_traj.AddTrajectory(force_traj.traj_name, force_traj);

  output_c3_execution_lcm_traj->saved_traj = lcm_traj.GenerateLcmObject();
  output_c3_execution_lcm_traj->utime = context.get_time() * 1e6;
}

void LLMC3Controller::OutputReposTrajExecuteActor(
    const drake::systems::Context<double>& context,
    dairlib::lcmt_timestamped_saved_traj* output_repos_execution_lcm_traj)
    const {
  if (joint_space_) {
    output_repos_execution_lcm_traj->saved_traj =
        repos_execution_lcm_traj_.GenerateLcmObject();
    output_repos_execution_lcm_traj->utime =
        std::llround(context.get_time() * 1e6);
    return;
  }

  LcmTrajectory::Trajectory end_effector_traj =
      repos_execution_lcm_traj_.GetTrajectory(ActorPositionName());
  DRAKE_DEMAND(end_effector_traj.datapoints.rows() == n_ee_);
  LcmTrajectory lcm_traj({end_effector_traj}, {ActorPositionName()},
                         ActorPositionName(), ActorPositionName(), false);

  if (adaptive_ee_tilt_) {
    LcmTrajectory::Trajectory ee_orientation_traj =
        repos_execution_lcm_traj_.GetTrajectory(
            "end_effector_orientation_target");
    lcm_traj.AddTrajectory(ee_orientation_traj.traj_name, ee_orientation_traj);
  }

  LcmTrajectory::Trajectory force_traj =
      repos_execution_lcm_traj_.GetTrajectory(ActorInputName());
  lcm_traj.AddTrajectory(force_traj.traj_name, force_traj);

  output_repos_execution_lcm_traj->saved_traj = lcm_traj.GenerateLcmObject();
  output_repos_execution_lcm_traj->utime = context.get_time() * 1e6;
}

void LLMC3Controller::OutputTrajExecuteActor(
    const drake::systems::Context<double>& context,
    dairlib::lcmt_timestamped_saved_traj* output_execution_lcm_traj) const {
  if (joint_space_) {
    output_execution_lcm_traj->saved_traj =
        (is_doing_c3_ ? c3_execution_lcm_traj_ : repos_execution_lcm_traj_)
            .GenerateLcmObject();
    output_execution_lcm_traj->utime = std::llround(context.get_time() * 1e6);
    return;
  }

  LcmTrajectory execution_lcm_traj =
      is_doing_c3_ ? c3_execution_lcm_traj_ : repos_execution_lcm_traj_;

  LcmTrajectory::Trajectory end_effector_traj =
      execution_lcm_traj.GetTrajectory(ActorPositionName());
  DRAKE_DEMAND(end_effector_traj.datapoints.rows() == n_ee_);

  LcmTrajectory lcm_traj({end_effector_traj}, {ActorPositionName()},
                         ActorPositionName(), ActorPositionName(), false);

  if (adaptive_ee_tilt_) {
    LcmTrajectory::Trajectory ee_orientation_traj =
        execution_lcm_traj.GetTrajectory("end_effector_orientation_target");
    lcm_traj.AddTrajectory(ee_orientation_traj.traj_name, ee_orientation_traj);
  }

  MatrixXd force_samples = MatrixXd::Zero(n_ee_, N_);
  LcmTrajectory::Trajectory force_traj =
      execution_lcm_traj.GetTrajectory(ActorInputName());
  lcm_traj.AddTrajectory(force_traj.traj_name, force_traj);

  output_execution_lcm_traj->saved_traj = lcm_traj.GenerateLcmObject();
  output_execution_lcm_traj->utime = context.get_time() * 1e6;
}

void LLMC3Controller::OutputIsC3Mode(
    const drake::systems::Context<double>& context,
    dairlib::lcmt_timestamped_saved_traj* output) const {
  VectorXd vec = VectorXd::Constant(1, is_doing_c3_);
  MatrixXd c3_mode_data = MatrixXd::Zero(1, 1);
  VectorXd timestamp = VectorXd::Zero(1);

  c3_mode_data(0, 0) = vec(0);

  LcmTrajectory::Trajectory c3_mode;
  c3_mode.traj_name = "is_c3_mode";
  c3_mode.datatypes = vector<std::string>(1, "bool");
  c3_mode.datapoints = c3_mode_data;
  c3_mode.time_vector = timestamp.cast<double>();
  LcmTrajectory c3_mode_traj({c3_mode}, {"is_c3_mode"}, "is_c3_mode",
                             "is_c3_mode", false);

  output->saved_traj = c3_mode_traj.GenerateLcmObject();
  output->utime = context.get_time() * 1e6;
}

void LLMC3Controller::OutputDynamicallyFeasibleCurrPlanActor(
    const drake::systems::Context<double>& context,
    dairlib::lcmt_timestamped_saved_traj* dynamically_feasible_curr_plan_actor)
    const {
  MatrixXd knots = MatrixXd::Zero(n_ee_, N_ + 1);
  VectorXd timestamps = VectorXd::Zero(N_ + 1);
  for (int i = 0; i < N_ + 1; i++) {
    knots.col(i) = dynamically_feasible_curr_plan_[i].head(n_ee_);
    timestamps(i) = i;  // dummy (just needs to monotonically increase)
  }

  LcmTrajectory::Trajectory ee_traj;
  ee_traj.traj_name = "ee_position_target";
  ee_traj.datatypes = vector<std::string>(n_ee_, "double");
  ee_traj.datapoints = knots;
  ee_traj.time_vector = timestamps.cast<double>();

  LcmTrajectory ee_traj_lcm({ee_traj}, {"ee_position_target"},
                            "ee_position_target", "ee_position_target", false);

  VectorXd ee_pos =
      (is_doing_c3_ || !llm_sample_is_valid_) ? ee_position_curr_
                                              : reposition_target_;
  IncludeEEOrientationTargetIfEnabled(&ee_traj_lcm, ee_pos.head<3>(), timestamps);

  dynamically_feasible_curr_plan_actor->saved_traj =
      ee_traj_lcm.GenerateLcmObject();
  dynamically_feasible_curr_plan_actor->utime = context.get_time() * 1e6;
}

void LLMC3Controller::OutputDynamicallyFeasibleCurrPlanObject(
    const drake::systems::Context<double>& context,
    dairlib::lcmt_timestamped_saved_traj* dynamically_feasible_curr_plan_object)
    const {
  VectorXd timestamps = VectorXd::Zero(N_ + 1);
  for (int i = 0; i < N_ + 1; i++) {
    timestamps(i) = i;  // dummy (just needs to monotonically increase)
  }

  vector<LcmTrajectory::Trajectory> object_trajs;
  vector<std::string> traj_names;
  vector<MatrixXd> knots_vec;
  for (int i = 0; i < controller_params_.num_objects; i++) {
    MatrixXd knots = MatrixXd::Zero(7, N_ + 1);
    for (int j = 0; j < N_ + 1; j++) {
      knots.col(j) = dynamically_feasible_curr_plan_[j].segment(n_ee_ + 7 * i, 7);
    }
    knots_vec.push_back(knots);

    LcmTrajectory::Trajectory object_traj;
    MatrixXd position_sample = knots.bottomRows(3);
    object_traj.traj_name = "object_position_target_" + std::to_string(i);
    object_traj.datatypes =
        vector<std::string>(position_sample.rows(), "double");
    object_traj.datapoints = position_sample;
    object_traj.time_vector = timestamps.cast<double>();

    object_trajs.push_back(object_traj);
    traj_names.push_back("object_position_target_" + std::to_string(i));
  }

  LcmTrajectory lcm_traj(object_trajs, traj_names, "object_target",
                         "object_target", false);

  for (int i = 0; i < controller_params_.num_objects; i++) {
    LcmTrajectory::Trajectory object_orientation_traj;
    MatrixXd orientation_sample = knots_vec.at(i).topRows(4);
    object_orientation_traj.traj_name =
        "object_orientation_target_" + std::to_string(i);
    object_orientation_traj.datatypes =
        vector<std::string>(orientation_sample.rows(), "double");
    object_orientation_traj.datapoints = orientation_sample;
    object_orientation_traj.time_vector = timestamps.cast<double>();
    lcm_traj.AddTrajectory(object_orientation_traj.traj_name,
                           object_orientation_traj);
  }

  dynamically_feasible_curr_plan_object->saved_traj =
      lcm_traj.GenerateLcmObject();
  dynamically_feasible_curr_plan_object->utime = context.get_time() * 1e6;
}

void LLMC3Controller::OutputDebug(
    const drake::systems::Context<double>& context,
    dairlib::lcmt_sampling_c3_debug* debug_msg) const {
  debug_msg->utime = context.get_time() * 1e6;
  debug_msg->is_c3_mode = is_doing_c3_;

  const auto& radio_out =
      this->EvalInputValue<dairlib::lcmt_radio_out>(context, radio_port_);
  debug_msg->is_teleop = radio_out->channel[14];
  debug_msg->is_force_tracking = !radio_out->channel[11];
  debug_msg->is_forced_into_c3 = radio_out->channel[12];
  debug_msg->in_pose_tracking_mode = crossed_cost_switching_threshold_;
  debug_msg->llm_sample_is_valid = llm_sample_is_valid_;
  debug_msg->mode_switch_reason =
      reposition_timed_out_ && !is_doing_c3_ ? kRepositionTimeout
      : c3_failure_pending_ && !is_doing_c3_ ? kC3SolveFailure
                                             : mode_switch_reason_;
  debug_msg->source_of_pursued_target = pursued_target_source_;
  debug_msg->detected_goal_changes = detected_goal_changes_;
  debug_msg->best_progress_steps_ago = best_progress_steps_ago_;
  debug_msg->lowest_cost = lowest_cost_;
  debug_msg->lowest_pos_and_rot_current_cost = lowest_pos_and_rot_current_cost_;
  debug_msg->lowest_position_error = lowest_position_error_;
  debug_msg->lowest_orientation_error = lowest_orientation_error_;
  debug_msg->current_pos_error = current_position_error_;
  debug_msg->current_rot_error = current_orientation_error_;
}

namespace {
// The contact (index into the resolved pairs) of each contact variable, -1
// for slack variables, following LCSFactory's stacking (as the finger-lambda
// loop in ComputePlan). Empty if the sizes do not add up.
std::vector<int> ContactOfLambda(const std::string& contact_model,
                                 const std::vector<int>& friction_dirs,
                                 int n_contacts, int n_lambda) {
  std::vector<int> owner;
  owner.reserve(n_lambda);
  const auto rays = [&](int c) {
    return 2 * (c < static_cast<int>(friction_dirs.size()) ? friction_dirs[c]
                                                           : 2);
  };
  if (contact_model == "anitescu") {
    for (int c = 0; c < n_contacts; ++c) owner.insert(owner.end(), rays(c), c);
  } else if (contact_model == "stewart_and_trinkle") {
    owner.assign(n_contacts, -1);  // slack
    for (int c = 0; c < n_contacts; ++c) owner.push_back(c);  // normal
    for (int c = 0; c < n_contacts; ++c) owner.insert(owner.end(), rays(c), c);
  } else {
    for (int c = 0; c < n_contacts; ++c) owner.push_back(c);
  }
  if (static_cast<int>(owner.size()) != n_lambda) owner.clear();
  return owner;
}

// Anitescu contact variable r of a contact with k >= 2 friction directions,
// as the force it applies to geometry B: n + mu * d_r, n = -nhat_BA_W, with
// d = {t1, -t1, t2, -t2} for k = 2 -- iC3::GetLambdaFromContacts' convention
// (cuie23/iC3, MS-iC3, systems/iC3.cc). The tangents are the ones C3's LCS
// dynamics use: GeomGeomCollider::EvalPolytope builds J from
// R_WC = MakeFromOneVector(nhat_BA_W, 0) and the polytope rows
// (0, cos(pi i / k), sin(pi i / k)) and their negatives, and D = dt M^-1 J^T
// applies -R_WC * row to B. In terms of n: t1 = MakeFromOneVector(n, 0)'s
// second column and t2 = t1 x n. (iC3 takes t1 = n.unitOrthogonal() and
// t2 = n x t1, and c3's LCSContactDescription::force_basis takes t2 = n x t1:
// both rotate or mirror the friction relative to the LCS.)
Vector3d AnitescuForceOnB(const Vector3d& n, double mu, int k, int r) {
  const Vector3d t1 =
      drake::math::RotationMatrix<double>::MakeFromOneVector(n, 0)
          .matrix()
          .col(1);
  const Vector3d t2 = t1.cross(n);
  const double theta = M_PI * (r / 2) / k;
  const Vector3d d = (r % 2 ? -1. : 1.) * (cos(theta) * t1 + sin(theta) * t2);
  return n + mu * d;
}

void Fill(const std::vector<VectorXd>& rows, int cols,
          std::vector<std::vector<float>>* out) {
  out->assign(rows.size(), std::vector<float>(cols, 0.f));
  for (size_t i = 0; i < rows.size(); ++i)
    for (int j = 0; j < cols && j < rows[i].size(); ++j)
      (*out)[i][j] = rows[i][j];
}
}  // namespace

void LLMC3Controller::OutputC3Inspection(
    const drake::systems::Context<double>& context,
    dairlib::lcmt_c3_inspection* out) const {
  *out = dairlib::lcmt_c3_inspection();
  out->utime = inspection_time_ * 1e6;
  out->solve_count = inspection_solve_count_;
  out->is_c3_mode = inspection_is_c3_mode_;
  out->n_x = n_x_;
  out->n_lambda = n_lambda_;
  out->n_u = n_u_;
  out->N = N_;
  out->admm_iter = sampling_c3_options_.admm_iter;
  out->joint_space = joint_space_;
  out->n_actor = n_ee_;
  out->num_objects = controller_params_.num_objects;
  for (int i = 0; i < out->num_objects; ++i)
    out->object_pose_start.push_back(n_ee_ + 7 * i);
  out->solve_time = plan_timing_[3] * 1e-3;
  out->num_layers = 0;
  out->num_contacts = 0;
  out->num_contact_types = 0;
  out->lambda_contact.assign(n_lambda_, -1);
  if (!c3_inspection_ || inspection_solve_count_ == 0 || !c3_curr_plan_ ||
      inspection_plan_init_state_.size() != n_x_)
    return;
  const C3& c3 = *c3_curr_plan_;
  const c3::RolloutModeFixedQP* rollout = c3.GetRolloutQP();
  out->final_rollout = rollout != nullptr;

  // Body of geometry B (the pair's second geometry) of each resolved contact.
  const auto& pairs = inspection_contact_pairs_;
  const int n_c = pairs.size();
  std::unordered_map<GeometryId, drake::multibody::BodyIndex> geom_to_body;
  for (drake::multibody::BodyIndex b(0); b < plant_.num_bodies(); ++b)
    for (const auto& g :
         plant_.GetCollisionGeometriesForBody(plant_.get_body(b)))
      geom_to_body[g] = b;
  // Forces are drawn on the object: the contact's body in a model instance
  // with a floating base (e.g. the jack, not the ground or a fingertip),
  // else geometry B. LCSFactory's force basis is the force on geometry B, so
  // drawing on A negates it.
  std::set<drake::multibody::ModelInstanceIndex> floating;
  for (const auto b : plant_.GetFloatingBaseBodies())
    floating.insert(plant_.get_body(b).model_instance());
  const auto is_object = [&](GeometryId id) {
    const auto it = geom_to_body.find(id);
    return it != geom_to_body.end() &&
           floating.count(plant_.get_body(it->second).model_instance()) > 0;
  };
  std::vector<const drake::multibody::Body<double>*> body_B(n_c, nullptr);
  std::vector<bool> on_A(n_c, false);
  for (int c = 0; c < n_c; ++c) {
    on_A[c] = !is_object(pairs[c].second()) && is_object(pairs[c].first());
    const auto it =
        geom_to_body.find(on_A[c] ? pairs[c].first() : pairs[c].second());
    if (it != geom_to_body.end()) body_B[c] = &plant_.get_body(it->second);
  }
  const auto& factory_options = inspection_lcs_factory_options_;
  const std::vector<int> owner = ContactOfLambda(
      factory_options.contact_model,
      factory_options.ResolveNumFrictionDirections(), n_c, n_lambda_);
  if (owner.empty()) return;

  // Contact names and pair types: GetResolvedContactPairs concatenates the
  // contact-pair groups, resolve_contacts_to[i] contacts each; a type is
  // named by its group's bodies.
  const auto body_name = [&](GeometryId id) {
    const auto it = geom_to_body.find(id);
    return it == geom_to_body.end() ? std::string("?")
                                    : plant_.get_body(it->second).name();
  };
  const auto& counts = sampling_c3_options_.resolve_contacts_to;
  out->num_contacts = n_c;
  out->num_contact_types = counts.size();
  for (size_t g = 0; g < counts.size(); ++g) {
    // "<the other bodies> / <the object's model instance>", e.g.
    // "fingertip_1 / jack" or "ground / jack".
    std::set<std::string> others, objects;
    const auto body_of = [&](GeometryId id) -> const drake::multibody::Body<double>* {
      const auto it = geom_to_body.find(id);
      return it == geom_to_body.end() ? nullptr : &plant_.get_body(it->second);
    };
    if (g < contact_pairs_.size())
      for (const auto& pair : contact_pairs_[g])
        for (const auto id : {pair.first(), pair.second()}) {
          const auto* body = body_of(id);
          if (!body) continue;
          if (is_object(id))
            objects.insert(plant_.GetModelInstanceName(body->model_instance()));
          else
            others.insert(body->name());
        }
    const auto join = [](const std::set<std::string>& names) {
      std::string text;
      int shown = 0;
      for (const auto& name : names) {
        if (shown == 3) {
          text += ", +" + std::to_string(names.size() - 3) + " more";
          break;
        }
        text += (shown++ ? ", " : "") + name;
      }
      return text;
    };
    std::string label = join(others);
    if (!objects.empty()) label += (label.empty() ? "" : " / ") + join(objects);
    out->contact_type_names.push_back(label);
    for (int k = 0; k < counts[g]; ++k)
      out->contact_type.push_back(g);
  }
  out->contact_type.resize(n_c, out->num_contact_types - 1);
  for (int c = 0; c < n_c; ++c)
    out->contact_names.push_back(body_name(pairs[c].first()) + " / " +
                                 body_name(pairs[c].second()));
  out->lambda_contact = owner;

  // Contact geometry at a state: per contact, the witness point on B, the
  // force basis of each of its contact variables, and B's pose.
  struct Geometry {
    std::vector<Vector3d> point;
    std::vector<Vector3d> basis;  // per contact variable
    std::vector<drake::math::RigidTransformd> X_WB;
  };
  const auto poses_at = [&](const VectorXd& x) {
    UpdateModelContext(x);
    std::vector<drake::math::RigidTransformd> X(n_c);
    for (int c = 0; c < n_c; ++c)
      if (body_B[c]) X[c] = plant_.EvalBodyPoseInWorld(*context_, *body_B[c]);
    return X;
  };
  const std::vector<double> mu = factory_options.ResolveMu();
  const auto geometry_at = [&](const VectorXd& x) {
    Geometry g;
    g.X_WB = poses_at(x);
    const auto descriptions =
        LCSFactory(plant_, *context_, plant_ad_, *context_ad_, pairs,
                   factory_options)
            .GetContactDescriptions();
    g.point.assign(n_c, Vector3d::Zero());
    g.basis.assign(n_lambda_, Vector3d::Zero());
    for (int j = 0; j < n_lambda_ && j < static_cast<int>(descriptions.size());
         ++j) {
      if (owner[j] < 0 || descriptions[j].is_slack) continue;
      const bool a = on_A[owner[j]];
      g.basis[j] = a ? Vector3d(-descriptions[j].force_basis)
                     : Vector3d(descriptions[j].force_basis);
      g.point[owner[j]] =
          a ? descriptions[j].witness_point_A : descriptions[j].witness_point_B;
    }
    // Anitescu with k >= 2 friction directions: the iC3 conversion in C3's
    // LCS tangent frame (AnitescuForceOnB), with the contact's resolved mu.
    // c3's force_basis rays are normalize(n + mu * t) with tangents that
    // cancel, so their mean is along n; their tangents and lengths are not
    // the LCS's (see AnitescuForceOnB).
    if (factory_options.contact_model == "anitescu" &&
        static_cast<int>(descriptions.size()) == n_lambda_) {
      for (int j = 0; j < n_lambda_;) {
        const int c = owner[j];
        int rays = 0;
        Vector3d sum = Vector3d::Zero();
        while (j + rays < n_lambda_ && owner[j + rays] == c)
          sum += descriptions[j + rays++].force_basis;
        if (c >= 0 && c < static_cast<int>(mu.size()) && rays >= 4 &&
            sum.norm() > 1e-9) {
          const Vector3d n = sum.normalized();
          for (int r = 0; r < rays; ++r) {
            const Vector3d f = AnitescuForceOnB(n, mu[c], rays / 2, r);
            g.basis[j + r] = on_A[c] ? Vector3d(-f) : f;
          }
        } else if (c >= 0 && c < static_cast<int>(mu.size()) && rays == 2) {
          // Planar (k = 1): the directions match the LCS; only the length
          // |n + mu t| = sqrt(1 + mu^2) was normalized away.
          for (int r = 0; r < rays; ++r)
            g.basis[j + r] *= std::sqrt(1 + mu[c] * mu[c]);
        }
        j += rays;
      }
    }
    return g;
  };

  const auto add_layer = [&](const std::string& name, int kind, int iteration,
                             bool ok, const std::vector<VectorXd>& x,
                             const std::vector<VectorXd>& lambda,
                             const std::vector<VectorXd>& u) {
    dairlib::lcmt_c3_inspection_layer layer;
    layer.name = name;
    layer.kind = kind;
    layer.admm_iteration = iteration;
    layer.ok = ok;
    layer.slack_norm = 0;
    layer.lambda_slack_norm = 0;
    layer.n_x = n_x_;
    layer.n_lambda = n_lambda_;
    layer.n_u = n_u_;
    layer.num_states = x.size();
    layer.num_steps = lambda.size();
    Fill(x, n_x_, &layer.x);
    Fill(lambda, n_lambda_, &layer.lambda_sol);
    Fill(u, n_u_, &layer.u);
    layer.num_contacts = n_c;
    layer.contact_point.assign(
        layer.num_steps,
        std::vector<std::vector<float>>(n_c, std::vector<float>(3, 0.f)));
    layer.contact_force = layer.contact_point;
    out->layers.push_back(std::move(layer));
    return &out->layers.back();
  };
  // Net force and anchor of each contact at step k: the anchor is `from`'s
  // witness point carried with B's body to the layer's state.
  const auto set_forces = [&](dairlib::lcmt_c3_inspection_layer* layer, int k,
                              const Geometry& from, const VectorXd& lambda,
                              const VectorXd& x) {
    const auto X = poses_at(x);
    std::vector<Vector3d> force(n_c, Vector3d::Zero());
    for (int j = 0; j < n_lambda_; ++j)
      if (owner[j] >= 0) force[owner[j]] += lambda[j] * from.basis[j];
    for (int c = 0; c < n_c; ++c) {
      const Vector3d p = X[c] * (from.X_WB[c].inverse() * from.point[c]);
      for (int a = 0; a < 3; ++a) {
        layer->contact_point[k][c][a] = p[a];
        layer->contact_force[k][c][a] = force[c][a];
      }
    }
  };

  // C3's LCS: linearized at the plan's initial state.
  const Geometry initial = geometry_at(inspection_plan_init_state_);
  const auto add_c3_layer = [&](const std::string& name, int kind,
                                const C3::RecordedSolution& r) {
    if (static_cast<int>(r.x.size()) != N_ + 1 ||
        static_cast<int>(r.lambda.size()) != N_)
      return;
    auto* layer = add_layer(name, kind, r.admm_iteration, !r.qp_failed, r.x,
                            r.lambda, r.u);
    for (int k = 0; k < N_; ++k)
      set_forces(layer, k, initial, r.lambda[k], r.x[k]);
  };
  const auto& iterates = c3.GetQPIterates();
  // add_layer returns a pointer into out->layers: never reallocate.
  out->layers.reserve(iterates.size() + 3);
  for (size_t i = 0; i < iterates.size(); ++i) {
    const auto& r = iterates[i];
    add_c3_layer(r.is_final_solve
                     ? std::string("final QP")
                     : "ADMM QP " + std::to_string(r.admm_iteration + 1),
                 0, r);
  }
  add_c3_layer("C3 solution", 1, c3.GetPreRolloutSolution());

  // After an LCP failure the rollout stopped partway and the mode-fixed QP
  // was not solved (C3 fell back): there is nothing current to draw.
  if (rollout &&
      rollout->GetStatus() != c3::RolloutModeFixedQP::Status::kLcpFailed) {
    const auto& rx = rollout->GetRolloutStateTrajectory();
    const auto& rl = rollout->GetRolloutForceTrajectory();
    const auto& ru = rollout->GetRolloutInputTrajectory();
    std::vector<Geometry> step(N_);
    for (int k = 0; k < N_; ++k) step[k] = geometry_at(rx[k]);
    auto* layer = add_layer("LCS rollout", 2, -1, true, rx, rl, ru);
    for (int k = 0; k < N_; ++k) set_forces(layer, k, step[k], rl[k], rx[k]);
    // A failed mode-fixed QP has no solution of its own (C3 fell back).
    if (rollout->Succeeded()) {
      const auto& qx = rollout->GetStateSolution();
      const auto& ql = rollout->GetForceSolution();
      layer = add_layer("mode-fixed QP", 3, -1, true, qx, ql,
                        rollout->GetInputSolution());
      double eta_slack = 0, lambda_slack = 0;
      for (const auto& e : rollout->GetEtaSlackSolution())
        eta_slack += e.squaredNorm();
      for (const auto& e : rollout->GetLambdaSlackSolution())
        lambda_slack += e.squaredNorm();
      layer->slack_norm = std::sqrt(eta_slack);
      layer->lambda_slack_norm = std::sqrt(lambda_slack);
      for (int k = 0; k < N_; ++k) set_forces(layer, k, step[k], ql[k], qx[k]);
    }
  }
  out->num_layers = out->layers.size();

  // Revert the model contexts to the current system state.
  const TimestampedVector<double>* lcs_x =
      (TimestampedVector<double>*)this->EvalVectorInput(context,
                                                        lcs_state_input_port_);
  UpdateModelContext(lcs_x->get_data());
}

// ---------------------------------------------------------------------------
// Hybrid LQR low-level controller (set_hybrid_lqr).

vector<VectorXd> LLMC3Controller::PlanFullSolution() const {
  if (!hybrid_lqr_) return c3_curr_plan_->GetFullSolution();
  if (static_cast<int>(lqr_plan_z_.size()) != N_)
    return vector<VectorXd>(N_, VectorXd::Zero(n_z_));
  return lqr_plan_z_;
}

vector<VectorXd> LLMC3Controller::PlanStateSolution() const {
  if (!hybrid_lqr_) return c3_curr_plan_->GetStateSolution();
  vector<VectorXd> x;
  for (const auto& z : PlanFullSolution()) x.push_back(z.head(n_x_));
  return x;
}

vector<VectorXd> LLMC3Controller::PlanInputSolution() const {
  if (!hybrid_lqr_) return c3_curr_plan_->GetInputSolution();
  vector<VectorXd> u;
  for (const auto& z : PlanFullSolution())
    u.push_back(z.segment(n_x_ + n_lambda_, n_u_));
  return u;
}

namespace {
// A resolved contact pair at a reference state: signed distance, the
// contact-frame relative velocity Jacobian (rows: normal, two tangents; the
// velocity of the witness point on geometry A relative to the one on B), and
// the signed distance gradient with respect to q.
struct PairGeometry {
  double phi;
  MatrixXd J;
  RowVectorXd dphi_dq;
};

PairGeometry ComputePairGeometry(const MultibodyPlant<double>& plant,
                                 const Context<double>& context,
                                 const SortedPair<GeometryId>& pair) {
  const auto& query =
      plant.get_geometry_query_input_port()
          .Eval<drake::geometry::QueryObject<double>>(context);
  const auto& inspector = query.inspector();
  const auto result =
      query.ComputeSignedDistancePairClosestPoints(pair.first(), pair.second());
  const int n_v = plant.num_velocities(), n_q = plant.num_positions();
  MatrixXd J_A(3, n_v), J_B(3, n_v);
  const auto witness_jacobian = [&](GeometryId id, const Vector3d& p_GC,
                                    MatrixXd* J) {
    const auto& body = *plant.GetBodyFromFrameId(inspector.GetFrameId(id));
    const Vector3d p_BoC = inspector.GetPoseInFrame(id) * p_GC;
    plant.CalcJacobianTranslationalVelocity(
        context, drake::multibody::JacobianWrtVariable::kV, body.body_frame(),
        p_BoC, plant.world_frame(), plant.world_frame(), J);
  };
  witness_jacobian(result.id_A, result.p_ACa, &J_A);
  witness_jacobian(result.id_B, result.p_BCb, &J_B);
  const Vector3d n = result.nhat_BA_W;
  // Tangent basis orthogonal to n.
  const Vector3d seed = std::abs(n.x()) < .9 ? Vector3d::UnitX() : Vector3d::UnitY();
  const Vector3d t1 = n.cross(seed).normalized(), t2 = n.cross(t1);
  Eigen::Matrix3d basis;
  basis << n.transpose(), t1.transpose(), t2.transpose();
  PairGeometry geometry;
  geometry.phi = result.distance;
  geometry.J = basis * (J_A - J_B);
  // phi_dot = n^T J_rel v and v = N+(q) qdot.
  MatrixXd N_plus(n_v, n_q);
  VectorXd column(n_v);
  for (int i = 0; i < n_q; ++i) {
    plant.MapQDotToVelocity(context, VectorXd::Unit(n_q, i), &column);
    N_plus.col(i) = column;
  }
  geometry.dphi_dq = geometry.J.row(0) * N_plus;
  return geometry;
}
}  // namespace

void LLMC3Controller::BuildHybridLQR(const LcmTrajectory& reference,
                                     const VectorXd& goal, const VectorXd& x_now,
                                     const LCSFactoryOptions& lcs_factory_options) const {
  const auto build_start = std::chrono::steady_clock::now();
  lqr_policy_valid_ = false;
  const auto& knots = reference.GetTrajectory("lcs_position_reference");
  const VectorXd times = knots.time_vector;
  const MatrixXd positions = knots.datapoints;
  const int num_knots = times.size();
  DRAKE_THROW_UNLESS(positions.rows() == n_q_ && positions.cols() == num_knots &&
                     num_knots >= 2 && positions.allFinite() && times.allFinite());
  DRAKE_THROW_UNLESS(std::abs(times[0]) < 1e-6);
  for (int i = 1; i < num_knots; ++i) DRAKE_THROW_UNLESS(times[i] > times[i - 1]);
  DRAKE_THROW_UNLESS(lcs_factory_options.contact_model == "anitescu");

  LCSFactoryOptions options = lcs_factory_options;
  options.N = 1;
  const double dt = options.dt;
  DRAKE_THROW_UNLESS(dt > 0);
  const int K = std::max(1, static_cast<int>(std::lround(
                                hybrid_lqr_options_.horizon / dt)));
  const int num_objects = controller_params_.num_objects;
  const auto quaternion = [](const VectorXd& q, int offset) {
    return Quaterniond(q[offset], q[offset + 1], q[offset + 2], q[offset + 3])
        .normalized();
  };

  // Knot quaternions with consistent signs, then the dense reference at dt:
  // actor coordinates and object positions interpolated linearly, object
  // orientations by slerp; velocities are backward differences (zero at the
  // start, which follows a reposition), as in the LCS's semi-implicit steps.
  MatrixXd aligned = positions;
  for (int object = 0; object < num_objects; ++object) {
    const int offset = n_ee_ + 7 * object;
    for (int i = 0; i < num_knots; ++i) {
      aligned.col(i).segment<4>(offset).normalize();
      if (i && aligned.col(i).segment<4>(offset).dot(
                   aligned.col(i - 1).segment<4>(offset)) < 0)
        aligned.col(i).segment<4>(offset) *= -1;
    }
  }
  vector<VectorXd> q_ref(K + 1, VectorXd::Zero(n_q_));
  for (int k = 0; k <= K; ++k) {
    const double tau = std::min(k * dt, times[num_knots - 1]);
    int i = 0;
    while (i + 2 < num_knots && times[i + 1] <= tau) ++i;
    const double alpha =
        std::clamp((tau - times[i]) / (times[i + 1] - times[i]), 0., 1.);
    q_ref[k] = (1 - alpha) * aligned.col(i) + alpha * aligned.col(i + 1);
    for (int object = 0; object < num_objects; ++object) {
      const int offset = n_ee_ + 7 * object;
      const Quaterniond slerp = quaternion(aligned.col(i), offset)
                                    .slerp(alpha, quaternion(aligned.col(i + 1), offset));
      q_ref[k].segment<4>(offset) << slerp.w(), slerp.x(), slerp.y(), slerp.z();
    }
  }
  vector<VectorXd> x_ref(K + 1, VectorXd::Zero(n_x_));
  for (int k = 0; k <= K; ++k) {
    x_ref[k].head(n_q_) = q_ref[k];
    if (k == 0) continue;
    auto v = x_ref[k].segment(n_q_, n_v_);
    v.head(n_ee_) = (q_ref[k].head(n_ee_) - q_ref[k - 1].head(n_ee_)) / dt;
    for (int object = 0; object < num_objects; ++object) {
      const int offset = n_ee_ + 7 * object;
      const AngleAxisd rotation(quaternion(q_ref[k], offset) *
                                quaternion(q_ref[k - 1], offset).inverse());
      double angle = rotation.angle();
      Vector3d axis = rotation.axis();
      if (angle > M_PI) angle -= 2 * M_PI;
      v.segment<3>(n_ee_ + 6 * object) = axis * angle / dt;
      v.segment<3>(n_ee_ + 6 * object + 3) =
          (q_ref[k].segment<3>(offset + 4) - q_ref[k - 1].segment<3>(offset + 4)) / dt;
    }
  }

  // Input bounds (as C3's input constraints).
  VectorXd u_lower(n_u_), u_upper(n_u_);
  for (int i = 0; i < n_u_; ++i) {
    if (joint_space_) {
      const double effort =
          plant_.get_joint_actuator(drake::multibody::JointActuatorIndex(i))
              .effort_limit();
      u_lower[i] = -effort;
      u_upper[i] = effort;
    } else {
      const auto& limits = i % 3 == 2 ? sampling_c3_options_.u_vertical_limits
                                      : sampling_c3_options_.u_horizontal_limits;
      u_lower[i] = limits[0];
      u_upper[i] = limits[1];
    }
  }

  // Contact resolution and modes at every reference state; each step's LCS
  // with its mode fixed.
  struct StepData {
    vector<SortedPair<GeometryId>> pairs;
    vector<PairGeometry> geometry;
    vector<int> offsets, counts;
    // touching: within contact_distance (Drake signed distance); in_contact:
    // touching and loaded (some cone edge active); sliding: loaded on some
    // but not all of its edges.
    vector<bool> touching, in_contact, sliding;
    MatrixXd M;
  };
  vector<StepData> data(K);
  HybridLQRProblem problem;
  problem.x_ref = x_ref;
  problem.steps.resize(K);
  problem.u_ref.resize(K);
  int min_contacts = 1 << 30, max_contacts = 0;
  for (int k = 0; k < K; ++k) {
    UpdateModelContext(x_ref[k]);
    auto& step_data = data[k];
    step_data.pairs = GetResolvedContactPairs(
        plant_, *context_, contact_pairs_, sampling_c3_options_.resolve_contacts_to,
        sampling_c3_options_.num_friction_directions_per_contact.value(), false);
    LCSFactory factory(plant_, *context_, plant_ad_, *context_ad_,
                       step_data.pairs, options);
    const LCS lcs = factory.GenerateLCS();
    LCSStep lcs_step{lcs.A()[0], lcs.B()[0], lcs.D()[0], lcs.E()[0],
                     lcs.F()[0], lcs.H()[0], lcs.d()[0], lcs.c()[0]};
    DRAKE_THROW_UNLESS(lcs_step.D.cols() == n_lambda_);
    step_data.M.resize(n_v_, n_v_);
    plant_.CalcMassMatrix(*context_, &step_data.M);
    const vector<int> friction = options.ResolveNumFrictionDirections();
    // Drake's signed distance decides which resolved pairs touch; the
    // nonnegative contact impulses that best explain the predicted step decide
    // which of their friction-cone edges carry load (all: sticking; some:
    // sliding against the slip; none: touching but unloaded). Active contacts
    // therefore only push.
    vector<int> candidates;
    int offset = 0;
    for (size_t c = 0; c < step_data.pairs.size(); ++c) {
      const int count = 2 * friction.at(c);
      const PairGeometry geometry =
          ComputePairGeometry(plant_, *context_, step_data.pairs[c]);
      step_data.touching.push_back(geometry.phi <= hybrid_lqr_options_.contact_distance);
      if (step_data.touching.back()) {
        for (int j = 0; j < count; ++j) candidates.push_back(offset + j);
        // A touching pair is closed at the reference: drop its gap phi/dt
        // from the Anitescu rows (LCSFactory's c), so the mode's equality
        // rows constrain only deviations rather than closing a predicted
        // millimeter gap within one step.
        lcs_step.c.segment(offset, count).array() -= geometry.phi / dt;
      }
      step_data.geometry.push_back(geometry);
      step_data.offsets.push_back(offset);
      step_data.counts.push_back(count);
      offset += count;
    }
    const VectorXd impulses =
        FitContactImpulses(lcs_step, x_ref[k], x_ref[k + 1], candidates);
    const double load_tolerance = 1e-6 * std::max(impulses.maxCoeff(), 1e-9);
    // The fit decides whether a touching pair carries load; the predicted
    // motion decides how. A pair whose predicted relative motion at its
    // witness points slips (tangential speed above slide_speed) slides: only
    // its cone edge most opposed to the slip is active (Anitescu's sliding
    // mode, one equality: no penetration, the slip itself free). Otherwise
    // it sticks: every edge is active. (Loading several edges of a sliding
    // contact makes its rows velocity equalities that, over a few supports,
    // pin the object kinematically: no input can then move it.)
    const MatrixXd M_D = step_data.M * lcs_step.D.bottomRows(n_v_);
    const VectorXd& v_next = x_ref[k + 1].segment(n_q_, n_v_);
    vector<int> active;
    int contacts = 0;
    for (size_t c = 0; c < step_data.pairs.size(); ++c) {
      const int offset = step_data.offsets[c], count = step_data.counts[c];
      bool loaded = false;
      for (int j = 0; j < count; ++j)
        loaded = loaded || impulses[offset + j] > load_tolerance;
      const double slip = (step_data.geometry[c].J.bottomRows(2) * v_next).norm();
      const bool sliding = loaded && slip > hybrid_lqr_options_.slide_speed;
      if (sliding) {
        // The edge with the smallest gap velocity (M D's column is the
        // edge's Jacobian up to a positive factor).
        int best = 0;
        double lowest = std::numeric_limits<double>::infinity();
        for (int j = 0; j < count; ++j) {
          const double rate = M_D.col(offset + j).dot(v_next);
          if (rate < lowest) {
            lowest = rate;
            best = j;
          }
        }
        active.push_back(offset + best);
      } else if (loaded) {
        for (int j = 0; j < count; ++j) active.push_back(offset + j);
      }
      step_data.in_contact.push_back(loaded);
      step_data.sliding.push_back(sliding);
      contacts += loaded;
    }
    min_contacts = std::min(min_contacts, contacts);
    max_contacts = std::max(max_contacts, contacts);
    problem.steps[k] = FixContactMode(lcs_step, active);
    // Tuning diagnostic: where the input's path to the object vanishes, at
    // the first step whose actor contact (pair 0) is loaded.
    static bool explained = false;
    if (std::getenv("LQR_DEBUG") && !explained && !step_data.in_contact.empty() &&
        step_data.in_contact[0]) {
      explained = true;
      const int object_v = n_q_ + n_ee_;
      MatrixXd S = MatrixXd::Zero(active.size(), n_lambda_);
      for (size_t i = 0; i < active.size(); ++i) S(i, active[i]) = 1;
      const MatrixXd F_SS = S * lcs_step.F * S.transpose();
      Eigen::JacobiSVD<MatrixXd> f_svd(F_SS);
      std::cout << "LQRDBG explain k=" << k << " active " << active.size()
                << " |B_obj raw| " << lcs_step.B.middleRows(object_v, 6).norm()
                << " |H_S| " << (S * lcs_step.H).norm()
                << " |D_S obj| " << (lcs_step.D * S.transpose()).middleRows(object_v, 6).norm()
                << "\n  F_SS sv " << f_svd.singularValues().transpose()
                << "\n  H_S rows " << (S * lcs_step.H).rowwise().norm().transpose()
                << "\n  B_m obj rows (u -> object v) " << problem.steps[k].B.middleRows(object_v, 6)
                << "\n  B raw actor rows " << lcs_step.B.middleRows(n_q_, n_ee_)
                << "\n  D actor contact cols, actor v rows "
                << lcs_step.D.block(n_q_, 0, n_ee_, step_data.counts[0])
                << "\n  D actor contact cols, object v rows "
                << lcs_step.D.block(object_v, 0, 6, step_data.counts[0]) << std::endl;
    }
    // Reference input: with the fitted (pushing-only) contact impulses, the
    // input that best explains the predicted step in the full LCS, within the
    // input bounds. (The mode-fixed step is unsuitable: its active rows move
    // the touching bodies together whatever the input.)
    const VectorXd residual =
        x_ref[k + 1] - lcs_step.A * x_ref[k] - lcs_step.D * impulses - lcs_step.d;
    MatrixXd normal = lcs_step.B.transpose() * lcs_step.B;
    const double scale = std::max(normal.diagonal().maxCoeff(), 1e-12);
    normal.diagonal().array() += 1e-8 * scale;
    problem.u_ref[k] = normal.ldlt()
                           .solve(lcs_step.B.transpose() * residual)
                           .cwiseMax(u_lower)
                           .cwiseMin(u_upper);
  }

  // Saltation matrices at contact transitions between consecutive steps.
  problem.saltation.assign(K, MatrixXd::Identity(n_x_, n_x_));
  int transitions = 0;
  const auto flow = [&](int k) {
    const auto& step = problem.steps[k];
    return VectorXd((step.A * x_ref[k] + step.B * problem.u_ref[k] + step.d -
                     x_ref[k]) / dt);
  };
  for (int k = 0; k + 1 < K; ++k) {
    const auto& before = data[k];
    const auto& after = data[k + 1];
    // Contact changes are geometric (a pair starts or stops touching); a
    // touching pair whose load the impulse fit shifts between cone edges or
    // drops only changes the active rows.
    const auto touching = [](const StepData& step_data, const SortedPair<GeometryId>& pair) {
      for (size_t c = 0; c < step_data.pairs.size(); ++c)
        if (step_data.pairs[c] == pair) return static_cast<bool>(step_data.touching[c]);
      return false;
    };
    const VectorXd f_minus = flow(k), f_plus = flow(k + 1);
    MatrixXd xi = MatrixXd::Identity(n_x_, n_x_);
    bool changed = false;
    // Contact made: plastic impact on the new contact, guard phi = 0.
    for (size_t c = 0; c < after.pairs.size(); ++c) {
      if (!after.in_contact[c] || touching(before, after.pairs[c])) continue;
      const auto& geometry = after.geometry[c];
      const MatrixXd J = after.sliding[c] ? MatrixXd(geometry.J.topRows(1))
                                          : geometry.J;
      MatrixXd R = MatrixXd::Identity(n_x_, n_x_);
      R.bottomRightCorner(n_v_, n_v_) = ImpactVelocityReset(after.M, J);
      RowVectorXd g_x = RowVectorXd::Zero(n_x_);
      g_x.head(n_q_) = geometry.dphi_dq;
      xi = Saltation(R, f_minus, f_plus, g_x) * xi;
      changed = true;
    }
    // Contact broken: guard on the contact's normal impulse (the sum of its
    // cone edges), no reset.
    for (size_t c = 0; c < before.pairs.size(); ++c) {
      if (!before.in_contact[c] || touching(after, before.pairs[c])) continue;
      const RowVectorXd g_x = problem.steps[k]
                                  .Lx.middleRows(before.offsets[c], before.counts[c])
                                  .colwise()
                                  .sum();
      xi = Saltation(MatrixXd::Identity(n_x_, n_x_), f_minus, f_plus, g_x) * xi;
      changed = true;
    }
    if (changed) {
      problem.saltation[k] = xi;
      ++transitions;
      if (std::getenv("LQR_DEBUG"))
        std::cout << "LQRDBG saltation k=" << k << " |Xi - I|="
                  << (xi - MatrixXd::Identity(n_x_, n_x_)).norm()
                  << " max " << (xi - MatrixXd::Identity(n_x_, n_x_)).cwiseAbs().maxCoeff()
                  << std::endl;
    }
  }

  // Cost: C3's Q and R toward the subgoal (and optionally the reference).
  VectorXd target = goal;
  for (int object = 0; object < num_objects; ++object) {
    const int offset = n_ee_ + 7 * object;
    target.segment<4>(offset).normalize();
    if (target.segment<4>(offset).dot(x_ref[K].segment<4>(offset)) < 0)
      target.segment<4>(offset) *= -1;
  }
  problem.x_goal = target;
  // C3's Q and R (Q_, R_ from UpdateCostMatrices; gamma discounts C3's knots
  // and is not applied over the LQR's steps). Each step's state cost is
  // expanded about the reference state: quadratic terms toward the subgoal,
  // and, with C3's quaternion-dependent cost, each object's orientation cost
  // weight * angle(q, q_goal)^2 by its second-order expansion about the
  // REFERENCE quaternion: gradient weight * grad f(q_ref_k) and Hessian C3's
  // regularized weight * H(q_ref_k) (C3 evaluates H at the measured one).
  problem.Q.assign(K + 1, Q_.front());
  problem.Q.back() = Q_.back();
  problem.stage_gradient.resize(K + 1);
  const bool quaternion_cost = sampling_c3_options_.use_quaternion_dependent_cost &&
                               crossed_cost_switching_threshold_;
  for (int k = 0; k <= K; ++k) {
    if (quaternion_cost)
      for (int object = 0; object < num_objects; ++object) {
        const int offset = n_ee_ + 7 * object;
        problem.Q[k].block(offset, offset, 4, 4) = QuaternionCostBlock(
            x_ref[k].segment<4>(offset), target.segment<4>(offset));
      }
    problem.stage_gradient[k] = problem.Q[k] * (x_ref[k] - target);
    if (quaternion_cost)
      for (int object = 0; object < num_objects; ++object) {
        const int offset = n_ee_ + 7 * object;
        problem.stage_gradient[k].segment<4>(offset) =
            sampling_c3_options_.q_quaternion_dependent_weight *
            gradient_of_squared_quaternion_angle_difference(
                x_ref[k].segment<4>(offset), target.segment<4>(offset));
      }
  }
  problem.Q_ref.clear();
  for (const auto& Q : problem.Q)
    problem.Q_ref.push_back(hybrid_lqr_options_.reference_weight * Q);
  problem.R.assign(K, R_.front());

  if (std::getenv("LQR_DEBUG")) {
    for (int k : {0, 10, 19, 20, 21, 30, 60, K - 1}) {
      if (k >= K) continue;
      const auto& step = problem.steps[k];
      const VectorXd defect = step.A * x_ref[k] + step.B * problem.u_ref[k] + step.d - x_ref[k + 1];
      const VectorXd lambda = step.Lx * x_ref[k] + step.Lu * problem.u_ref[k] + step.lc;
      std::cout << "LQRDBG step " << k << " |defect| " << defect.norm()
                << " defect v " << defect.tail(n_v_).transpose()
                << "\n  max|A| " << step.A.cwiseAbs().maxCoeff() << " max|B| "
                << step.B.cwiseAbs().maxCoeff() << " lambda " << lambda.transpose()
                << "\n  contacts:";
      for (size_t c = 0; c < data[k].pairs.size(); ++c)
        std::cout << " [phi " << data[k].geometry[c].phi << (data[k].in_contact[c] ? (data[k].sliding[c] ? " slide" : " stick") : " unloaded") << "]";
      std::cout << std::endl;
    }
  }
  if (std::getenv("LQR_DEBUG"))
    std::cout << "LQRDBG goal " << target.transpose() << "\n  diag Q "
              << problem.Q[0].diagonal().transpose() << "\n  diag QN "
              << problem.Q[K].diagonal().transpose() << "\n  diag R "
              << problem.R[0].diagonal().transpose() << "\n  x_ref K "
              << x_ref[K].transpose() << std::endl;
  lqr_policy_ = SolveHybridLQR(problem);
  // Tuning diagnostic: per step, the input's reach into the object velocities
  // (object rows of the mode-fixed B), the policy's gain on object position
  // error, and the loaded contacts (s: sticking, l: sliding, -: unloaded or
  // apart).
  if (std::getenv("LQR_DEBUG")) {
    const int object_v = n_q_ + n_ee_;
    for (int k = 0; k < K; k += std::max(1, K / 25)) {
      // Reach of the inputs over the next 10 steps into the object's
      // position and velocity (rows of the 10-step controllability matrix).
      MatrixXd reach = MatrixXd::Zero(n_x_, 0);
      MatrixXd transition = MatrixXd::Identity(n_x_, n_x_);
      for (int j = std::min(K - 1, k + 9); j >= k; --j) {
        const MatrixXd B_j = problem.saltation[j] * problem.steps[j].B;
        MatrixXd extended(n_x_, reach.cols() + n_u_);
        extended << reach, transition * B_j;
        reach = extended;
        transition = transition * problem.saltation[j] * problem.steps[j].A;
      }
      MatrixXd object_rows(13 * num_objects, reach.cols());
      for (int object = 0; object < num_objects; ++object) {
        object_rows.middleRows(13 * object, 7) = reach.middleRows(n_ee_ + 7 * object, 7);
        object_rows.middleRows(13 * object + 7, 6) = reach.middleRows(object_v + 6 * object, 6);
      }
      const Eigen::JacobiSVD<MatrixXd> svd(object_rows);
      std::cout << "LQRDBG mode k=" << k << " t=" << k * dt << " |B_obj| "
                << problem.steps[k].B.middleRows(object_v, 6).norm()
                << " reach10 sv " << svd.singularValues().head(3).transpose()
                << " |K_objpos| "
                << lqr_policy_.gain[k].middleCols(n_ee_, 7 * num_objects).norm()
                << " |K_actor| " << lqr_policy_.gain[k].leftCols(n_ee_).norm()
                << " contacts ";
      for (size_t c = 0; c < data[k].pairs.size(); ++c)
        std::cout << (data[k].in_contact[c] ? (data[k].sliding[c] ? 'l' : 's') : '-');
      std::cout << std::endl;
    }
  }
  lqr_policy_valid_ = true;
  lqr_dt_ = dt;
  lqr_goal_ = goal;
  UpdateModelContext(x_now);
  const double build_ms =
      std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() -
                                                build_start)
          .count();
  drake::log()->info(
      "LLMC3Controller: hybrid LQR over {} steps of {} s ({} reference knots): "
      "{}-{} contacts per step, {} mode transitions, built in {:.0f} ms",
      K, dt, num_knots, min_contacts, max_contacts, transitions, build_ms);
}

void LLMC3Controller::ComputeHybridLQRPlan(const VectorXd& x_init, bool in_stage,
                                           double time) const {
  lqr_plan_z_.assign(N_, VectorXd::Zero(n_z_));
  dynamically_feasible_curr_plan_.assign(N_ + 1, x_init);
  if (!in_stage || !lqr_policy_valid_) {
    // Repositioning: hold the plan's initial state (the executor follows the
    // reposition trajectory).
    for (auto& z : lqr_plan_z_) z.head(n_x_) = x_init;
    return;
  }
  const int K = lqr_policy_.num_steps();
  const double tau = time - lqr_stage_start_;
  const int k0 = std::clamp(static_cast<int>(std::floor(tau / lqr_dt_ + 1e-9)), 0, K - 1);
  VectorXd x0 = x_init;
  const auto& reference = lqr_policy_.problem.x_ref[k0];
  for (int object = 0; object < controller_params_.num_objects; ++object) {
    const int offset = n_ee_ + 7 * object;
    if (x0.segment<4>(offset).dot(reference.segment<4>(offset)) < 0)
      x0.segment<4>(offset) *= -1;
  }
  VectorXd u_lower(n_u_), u_upper(n_u_);
  for (int i = 0; i < n_u_; ++i) {
    if (joint_space_) {
      const double effort =
          plant_.get_joint_actuator(drake::multibody::JointActuatorIndex(i))
              .effort_limit();
      u_lower[i] = -effort;
      u_upper[i] = effort;
    } else {
      const auto& limits = i % 3 == 2 ? sampling_c3_options_.u_vertical_limits
                                      : sampling_c3_options_.u_horizontal_limits;
      u_lower[i] = limits[0];
      u_upper[i] = limits[1];
    }
  }
  vector<VectorXd> x, u, lambda;
  RolloutHybridLQR(
      lqr_policy_, x0, k0, N_, u_lower, u_upper,
      [this](VectorXd* state) { NormalizeObjectQuaternions(state); }, &x, &u,
      &lambda);
  for (int i = 0; i < N_; ++i) {
    lqr_plan_z_[i].head(n_x_) = x[i];
    lqr_plan_z_[i].segment(n_x_, n_lambda_) = lambda[i];
    lqr_plan_z_[i].segment(n_x_ + n_lambda_, n_u_) = u[i];
  }
  for (int i = 0; i <= N_; ++i) dynamically_feasible_curr_plan_[i] = x[i];
  // Tuning diagnostic: reference vs measured state and the plan.
  if (std::getenv("LQR_DEBUG")) {
    const auto& ref = lqr_policy_.problem.x_ref[k0];
    std::cout << "LQRDBG tau=" << tau << " k0=" << k0
              << "\n  x_ref q " << ref.head(n_q_).transpose()
              << "\n  x_ref v " << ref.tail(n_v_).transpose()
              << "\n  x     q " << x0.head(n_q_).transpose()
              << "\n  x     v " << x0.tail(n_v_).transpose()
              << "\n  u_ref " << lqr_policy_.problem.u_ref[k0].transpose()
              << "\n  ff    " << lqr_policy_.feedforward[k0].transpose()
              << "\n  u0    " << u[0].transpose()
              << "\n  |K|   " << lqr_policy_.gain[k0].norm()
              << "\n  xN  q " << x[N_].head(n_q_).transpose()
              << "\n  x1  v " << x[1].tail(n_v_).transpose()
              << "\n  lam0  " << lambda[0].transpose()
              << "\n  Xi-I  " << (lqr_policy_.problem.saltation[k0] - MatrixXd::Identity(n_x_, n_x_)).norm()
              << std::endl;
  }
}

}  // namespace systems
}  // namespace dairlib
