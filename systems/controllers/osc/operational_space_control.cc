#include "systems/controllers/osc/operational_space_control.h"

#include <cmath>
#include <iostream>

#include <drake/multibody/plant/multibody_plant.h>

#include "common/eigen_utils.h"
#include "multibody/multibody_utils.h"

#include "drake/common/text_logging.h"

using std::cout;
using std::endl;

using std::numeric_limits;
using std::string;
using std::vector;

using Eigen::MatrixXd;
using Eigen::Vector2d;
using Eigen::VectorXd;

using dairlib::multibody::CreateContext;
using drake::multibody::JacobianWrtVariable;
using drake::multibody::JointActuatorIndex;
using drake::multibody::JointIndex;
using drake::multibody::MultibodyPlant;
using drake::solvers::MathematicalProgram;
using drake::solvers::MathematicalProgramResult;
using drake::solvers::SolutionResult;
using drake::systems::BasicVector;
using drake::systems::Context;
using drake::trajectories::ExponentialPlusPiecewisePolynomial;
using drake::trajectories::PiecewisePolynomial;

using drake::solvers::OsqpSolver;
using drake::solvers::OsqpSolverDetails;
using drake::solvers::Solve;

namespace dairlib::systems::controllers {

using multibody::CreateWithSpringsToWithoutSpringsMapPos;
using multibody::CreateWithSpringsToWithoutSpringsMapVel;
using multibody::MakeNameToActuatorsMap;
using multibody::MakeNameToVelocitiesMap;
using multibody::SetPositionsIfNew;
using multibody::SetVelocitiesIfNew;
using multibody::WorldPointEvaluator;

OperationalSpaceControl::OperationalSpaceControl(
    const MultibodyPlant<double>& plant,
    drake::systems::Context<double>* context,
    bool used_with_finite_state_machine)
    : plant_(plant),
      context_(context),
      used_with_finite_state_machine_(used_with_finite_state_machine),
      id_qp_(plant_, context_) {
  this->set_name("OSC");

  n_q_ = plant.num_positions();
  n_v_ = plant.num_velocities();
  n_u_ = plant.num_actuated_dofs();

  // Input/Output Setup
  state_port_ = this->DeclareVectorInputPort(
                        "x, u, t", OutputVector<double>(n_q_, n_v_, n_u_))
                    .get_index();

  if (used_with_finite_state_machine) {
    fsm_port_ =
        this->DeclareVectorInputPort("fsm", BasicVector<double>(1)).get_index();
    clock_port_ = this->DeclareVectorInputPort("clock", BasicVector<double>(1))
                      .get_index();
    impact_info_port_ =
        this->DeclareVectorInputPort("next_fsm, t_to_impact",
                                     ImpactInfoVector<double>(0, 0, kSpaceDim))
            .get_index();

    // Discrete update to record the last state event time
    DeclarePerStepDiscreteUpdateEvent(
        &OperationalSpaceControl::DiscreteVariableUpdate);
    prev_fsm_state_idx_ = this->DeclareDiscreteState(-0.1 * VectorXd::Ones(1));
    prev_event_time_idx_ = this->DeclareDiscreteState(VectorXd::Zero(1));
  }

  osc_output_port_ =
      this->DeclareVectorOutputPort("u, t", TimestampedVector<double>(n_u_),
                                    &OperationalSpaceControl::CalcOptimalInput)
          .get_index();
  osc_debug_port_ =
      this->DeclareAbstractOutputPort(
              "lcmt_osc_debug", &OperationalSpaceControl::AssignOscLcmOutput)
          .get_index();

  failure_port_ = this->DeclareVectorOutputPort(
                          "failure_signal", TimestampedVector<double>(1),
                          &OperationalSpaceControl::CheckTracking)
                      .get_index();

  const std::map<string, int>& vel_map =
      multibody::MakeNameToVelocitiesMap(plant);

  n_revolute_joints_ = 0;
  for (JointIndex i(0); i < plant_.num_joints(); ++i) {
    const drake::multibody::Joint<double>& joint = plant_.get_joint(i);
    if (joint.type_name() == "revolute") {
      n_revolute_joints_ += 1;
    }
  }
  VectorXd q_min(n_revolute_joints_);
  VectorXd q_max(n_revolute_joints_);
  int floating_base_offset = n_v_ - n_revolute_joints_;
  for (JointIndex i(0); i < plant_.num_joints(); ++i) {
    const drake::multibody::Joint<double>& joint = plant_.get_joint(i);
    if (joint.type_name() == "revolute") {
      q_min(vel_map.at(joint.name() + "dot") - floating_base_offset) =
          plant_.get_joint(i).position_lower_limits()[0];
      q_max(vel_map.at(joint.name() + "dot") - floating_base_offset) =
          plant_.get_joint(i).position_upper_limits()[0];
    }
    if (joint.type_name() == "prismatic" &&
        (joint.position_lower_limits()[0] !=
             -std::numeric_limits<double>::infinity() ||
         (joint.position_upper_limits()[0] !=
          std::numeric_limits<double>::infinity()))) {
      std::cerr << "Warning: joint limits have not been implemented for "
                   "prismatic joints: "
                << std::endl;
    }
  }
  q_min_ = q_min;
  q_max_ = q_max;
}

// Optional features
void OperationalSpaceControl::SetUpDoubleSupportPhaseBlending(
    double ds_duration, int left_support_state, int right_support_state,
    const std::vector<int>& ds_states) {
  DRAKE_DEMAND(ds_duration > 0);
  DRAKE_DEMAND(!ds_states.empty());
  ds_duration_ = ds_duration;
  left_support_state_ = left_support_state;
  right_support_state_ = right_support_state;
  ds_states_ = ds_states;
}

void OperationalSpaceControl::SetInputCostForJointAndFsmStateWeight(
    const std::string& joint_u_name, int fsm, double w) {
  if (W_input_.size() == 0) {
    W_input_ = Eigen::MatrixXd::Zero(n_u_, n_u_);
  }
  int idx = MakeNameToActuatorsMap(plant_).at(joint_u_name);
  fsm_to_w_input_map_[fsm] = std::pair<int, double>{idx, w};
}

// Constraint methods
void OperationalSpaceControl::AddContactPoint(
    const std::string& name,
    std::unique_ptr<const multibody::WorldPointEvaluator<double>> evaluator,
    std::vector<int> fsm_states) {
  if (fsm_states.empty()) {
    fsm_states.push_back(-1);
  }
  for (const auto& i : fsm_states) {
    if (contact_names_map_.count(i) > 0) {
      contact_names_map_.at(i).push_back(name);
    } else {
      contact_names_map_.insert({i, {name}});
    }
  }

  DRAKE_DEMAND(mu_ > 0);
  id_qp_.AddContactConstraint(name, std::move(evaluator), mu_);
}

void OperationalSpaceControl::AddKinematicConstraint(
    std::unique_ptr<const multibody::KinematicEvaluatorSet<double>> evaluator) {
  id_qp_.AddHolonomicConstraint(std::move(evaluator));
}

// Tracking data methods
void OperationalSpaceControl::AddTrackingData(
    std::unique_ptr<OscTrackingData> tracking_data, double t_lb, double t_ub) {
  tracking_data_vec_->push_back(std::move(tracking_data));
  fixed_position_vec_.emplace_back(VectorXd::Zero(0));

  // Construct input ports and add element to traj_name_to_port_index_map_ if
  // the port for the traj is not created yet
  string traj_name = tracking_data_vec_->back()->GetName();
  if (traj_name_to_port_index_map_.find(traj_name) ==
      traj_name_to_port_index_map_.end()) {
    PiecewisePolynomial<double> pp = PiecewisePolynomial<double>();
    int port_index =
        this->DeclareAbstractInputPort(
                traj_name,
                drake::Value<drake::trajectories::Trajectory<double>>(pp))
            .get_index();
    traj_name_to_port_index_map_[traj_name] = port_index;
  }
}

// Tracking data methods
void OperationalSpaceControl::AddForceTrackingData(
    std::unique_ptr<ExternalForceTrackingData> tracking_data) {
  force_tracking_data_vec_->push_back(std::move(tracking_data));

  // Declare point where external force is applied in the world frame to the OSC
  // backend
  auto evaluator = std::make_unique<WorldPointEvaluator<double>>(
      plant_, force_tracking_data_vec_->back()->GetPointOnBody(),
      force_tracking_data_vec_->back()->GetBodyFrame());
  id_qp_.AddExternalForce(force_tracking_data_vec_->back()->GetName(),
                          std::move(evaluator));

  // Construct input ports and add element to traj_name_to_port_index_map_ if
  // the port for the traj is not created yet
  string traj_name = force_tracking_data_vec_->back()->GetName();
  if (traj_name_to_port_index_map_.find(traj_name) ==
      traj_name_to_port_index_map_.end()) {
    PiecewisePolynomial<double> pp = PiecewisePolynomial<double>();
    int port_index =
        this->DeclareAbstractInputPort(
                traj_name,
                drake::Value<drake::trajectories::Trajectory<double>>(pp))
            .get_index();
    traj_name_to_port_index_map_[traj_name] = port_index;
  }
}

void OperationalSpaceControl::AddConstTrackingData(
    std::unique_ptr<OscTrackingData> tracking_data, const VectorXd& v,
    double t_lb, double t_ub) {
  tracking_data_vec_->push_back(std::move(tracking_data));
  fixed_position_vec_.push_back(v);
}

// Osc checkers and constructor
void OperationalSpaceControl::CheckCostSettings() {
  if (W_input_.size() != 0) {
    DRAKE_DEMAND((W_input_.rows() == n_u_) && (W_input_.cols() == n_u_));
  }
  if (W_input_smoothing_.size() != 0) {
    DRAKE_DEMAND((W_input_smoothing_.rows() == n_u_) &&
                 (W_input_smoothing_.cols() == n_u_));
  }
  if (W_joint_accel_.size() != 0) {
    DRAKE_DEMAND((W_joint_accel_.rows() == n_v_) &&
                 (W_joint_accel_.cols() == n_v_));
  }
}
void OperationalSpaceControl::CheckConstraintSettings() {
  if (!contact_names_map_.empty()) {
    DRAKE_DEMAND(mu_ != -1);
  }
}

void OperationalSpaceControl::Build() {
  // Checker
  CheckCostSettings();
  CheckConstraintSettings();
  for (auto& tracking_data : *tracking_data_vec_) {
    tracking_data->CheckOscTrackingData();
    DRAKE_DEMAND(&tracking_data->plant_w_spr() == &plant_);
  }

  // Construct QP
  id_qp_.Build();

  // Initialize solution
  dv_sol_ = std::make_unique<Eigen::VectorXd>(n_v_);
  u_sol_ = std::make_unique<Eigen::VectorXd>(n_u_);
  lambda_c_sol_ = std::make_unique<Eigen::VectorXd>(id_qp_.nc());
  lambda_h_sol_ = std::make_unique<Eigen::VectorXd>(id_qp_.nh());
  lambda_e_sol_ = std::make_unique<Eigen::VectorXd>(id_qp_.ne());
  epsilon_sol_ = std::make_unique<Eigen::VectorXd>(id_qp_.nc_active());
  u_prev_ = std::make_unique<Eigen::VectorXd>(n_u_);
  dv_sol_->setZero();
  u_sol_->setZero();
  lambda_c_sol_->setZero();
  lambda_h_sol_->setZero();
  lambda_e_sol_->setZero();
  u_prev_->setZero();

  // Add costs
  // 1. input cost
  if (W_input_.size() > 0) {
    id_qp_.AddQuadraticCost("input_cost", W_input_, VectorXd::Zero(n_u_),
                            id_qp_.u());
  }
  // 2. acceleration cost
  if (W_joint_accel_.size() > 0) {
    DRAKE_DEMAND(W_joint_accel_.rows() == n_v_);
    id_qp_.AddQuadraticCost("acceleration_cost", W_joint_accel_,
                            VectorXd::Zero(n_v_), id_qp_.dv());
  }
  if (W_input_smoothing_.size() > 0) {
    id_qp_.AddQuadraticCost("input_smoothing_cost", W_input_smoothing_,
                            VectorXd::Zero(n_u_), id_qp_.u());
  }
  // 3. contact force cost
  if (W_lambda_c_reg_.size() > 0) {
    int nc = id_qp_.lambda_c().rows();
    DRAKE_DEMAND(W_lambda_c_reg_.rows() == nc);
    id_qp_.AddQuadraticCost("lambda_c_cost", W_lambda_c_reg_,
                            VectorXd::Zero(nc), id_qp_.lambda_c());
  }
  // 3. constraint force cost
  if (W_lambda_h_reg_.size() > 0) {
    int nh = id_qp_.lambda_h().rows();
    DRAKE_DEMAND(W_lambda_h_reg_.rows() == nh);
    id_qp_.AddQuadraticCost("lambda_h_cost", W_lambda_h_reg_,
                            VectorXd::Zero(nh), id_qp_.lambda_h());
  }
  // 4. Soft constraint cost
  if (w_soft_constraint_ > 0) {
    int nca = id_qp_.nc_active();
    id_qp_.AddQuadraticCost("soft_constraint_cost",
                            w_soft_constraint_ * MatrixXd::Identity(nca, nca),
                            VectorXd::Zero(nca), id_qp_.epsilon());
  }

  // 4. Tracking cost
  for (const auto& data : *tracking_data_vec_) {
    id_qp_.AddQuadraticCost(data->GetName(), MatrixXd::Zero(n_v_, n_v_),
                            VectorXd::Zero(n_v_), id_qp_.dv());
  }

  // 5. Track external force cost
  int ne = id_qp_.lambda_e().rows();
  for (const auto& data : *force_tracking_data_vec_) {
    id_qp_.AddQuadraticCost(data->GetName(), MatrixXd::Zero(ne, ne),
                            VectorXd::Zero(ne), id_qp_.lambda_e());
  }

  // 6. Joint Limit cost
  // TODO(yangwill) discuss best way to implement joint limit cost
  if (w_joint_limit_ > 0) {
    K_joint_pos_ = w_joint_limit_ * W_joint_accel_.bottomRightCorner(
                                        n_revolute_joints_, n_revolute_joints_);
    id_qp_.AddQuadraticCost(
        "joint_limit_cost",
        MatrixXd::Zero(n_revolute_joints_, n_revolute_joints_),
        VectorXd::Zero(n_revolute_joints_),
        id_qp_.dv().tail(n_revolute_joints_));
  }

  // (Testing) 7. contact force blending
  if (ds_duration_ > 0) {
    int nc = id_qp_.nc();
    const auto& lambda = id_qp_.lambda_c();
    blend_constraint_ =
        id_qp_.get_mutable_prog()
            .AddLinearEqualityConstraint(MatrixXd::Zero(1, nc / kSpaceDim),
                                         VectorXd::Zero(1),
                                         {lambda.segment(kSpaceDim * 0 + 2, 1),
                                          lambda.segment(kSpaceDim * 1 + 2, 1),
                                          lambda.segment(kSpaceDim * 2 + 2, 1),
                                          lambda.segment(kSpaceDim * 3 + 2, 1)})
            .evaluator()
            .get();
  }

  solver_ = std::make_unique<dairlib::solvers::FastOsqpSolver>();
  id_qp_.get_mutable_prog().SetSolverOptions(solver_options_);
}

drake::systems::EventStatus OperationalSpaceControl::DiscreteVariableUpdate(
    const drake::systems::Context<double>& context,
    drake::systems::DiscreteValues<double>* discrete_state) const {
  const BasicVector<double>* fsm_output =
      (BasicVector<double>*)this->EvalVectorInput(context, fsm_port_);
  VectorXd fsm_state = fsm_output->get_value();
  const OutputVector<double>* robot_output =
      (OutputVector<double>*)this->EvalVectorInput(context, state_port_);
  double timestamp = robot_output->get_timestamp();

  auto prev_fsm_state = discrete_state->get_mutable_vector(prev_fsm_state_idx_)
                            .get_mutable_value();
  if (fsm_state(0) != prev_fsm_state(0)) {
    prev_distinct_fsm_state_ = prev_fsm_state(0);
    prev_fsm_state(0) = fsm_state(0);

    discrete_state->get_mutable_vector(prev_event_time_idx_).get_mutable_value()
        << timestamp;

    if (solver_->IsInitialized()) {
      solver_->DisableWarmStart();
    }
  }
  return drake::systems::EventStatus::Succeeded();
}

VectorXd OperationalSpaceControl::SolveQp(
    const VectorXd& x_w_spr, const VectorXd& x_wo_spr,
    const drake::systems::Context<double>& context, double t, int fsm_state,
    double t_since_last_state_switch, double alpha, int next_fsm_state) const {
  // Update context
  SetPositionsIfNew<double>(plant_, x_w_spr.head(plant_.num_positions()),
                            context_);
  SetVelocitiesIfNew<double>(plant_, x_w_spr.tail(plant_.num_velocities()),
                             context_);

  const auto active_contact_names = contact_names_map_.count(fsm_state) > 0
                                        ? contact_names_map_.at(fsm_state)
                                        : std::vector<std::string>();
  std::vector<std::string> active_external_forces;
  if (force_tracking_enabled_)
    for (const auto& force : *force_tracking_data_vec_)
      active_external_forces.push_back(force->GetName());
  id_qp_.UpdateDynamics(x_w_spr, active_contact_names, active_external_forces);

  //  Invariant Impacts
  //  Only update when near an impact
  bool near_impact = alpha != 0;
  VectorXd v_proj = VectorXd::Zero(n_v_);

  if (near_impact) {
    MatrixXd M(n_v_, n_v_);
    plant_.CalcMassMatrix(*context_, &M);

    UpdateImpactInvariantProjection(x_w_spr, x_wo_spr, context, t,
                                    t_since_last_state_switch, fsm_state,
                                    next_fsm_state, M);
    // Need to call Update before this to get the updated jacobian
    v_proj = alpha * M_Jt_ * ii_lambda_sol_ + 1e-13 * VectorXd::Ones(n_v_);
  }

  // Update costs
  // 4. Tracking cost
  for (unsigned int i = 0; i < tracking_data_vec_->size(); i++) {
    auto tracking_data = tracking_data_vec_->at(i).get();

    if (tracking_data->IsActive(fsm_state)) {
      // Check whether or not it is a constant trajectory, and update
      // TrackingData
      if (fixed_position_vec_.at(i).size() != 0) {
        // Create constant trajectory and update
        tracking_data->Update(
            x_w_spr, *context_, x_wo_spr, *context_,
            PiecewisePolynomial<double>(fixed_position_vec_.at(i)), t,
            t_since_last_state_switch, fsm_state, v_proj);
      } else {
        // Read in traj from input port
        const string& traj_name = tracking_data->GetName();
        int port_index = traj_name_to_port_index_map_.at(traj_name);
        const drake::AbstractValue* input_traj =
            this->EvalAbstractInput(context, port_index);
        DRAKE_DEMAND(input_traj != nullptr);
        const auto& traj =
            input_traj->get_value<drake::trajectories::Trajectory<double>>();
        // Update
        tracking_data->Update(x_w_spr, *context_, x_wo_spr, *context_, traj, t,
                              t_since_last_state_switch, fsm_state, v_proj);
      }

      const VectorXd& ddy_t = tracking_data->GetYddotCommand();
      const MatrixXd& W = tracking_data->GetWeight();
      const MatrixXd& J_t = tracking_data->GetJ();
      const VectorXd& JdotV_t = tracking_data->GetJdotTimesV();
      const VectorXd constant_term = (JdotV_t - ddy_t);

      // Regularize J^T W J, which is rank deficient for low-dimensional tasks,
      // as the iC3 tracking branch does to avoid OSQP instability.
      const MatrixXd cost_regularized =
          J_t.transpose() * W * J_t +
          1e-8 * MatrixXd::Identity(J_t.cols(), J_t.cols());
      id_qp_.UpdateCost(tracking_data->GetName(), 2 * cost_regularized,
                        2 * J_t.transpose() * W * (JdotV_t - ddy_t),
                        constant_term.transpose() * W * constant_term);
    } else {
      id_qp_.UpdateCost(tracking_data->GetName(), MatrixXd::Zero(n_v_, n_v_),
                        VectorXd::Zero(n_v_));
    }
  }

  // Update tracking cost for external forces
  int force_offset = 0;
  for (auto& force_tracking_data : *force_tracking_data_vec_) {
    int port_index =
        traj_name_to_port_index_map_.at(force_tracking_data->GetName());
    const drake::AbstractValue* input_traj =
        this->EvalAbstractInput(context, port_index);
    DRAKE_DEMAND(input_traj != nullptr);
    const auto& traj =
        input_traj->get_value<drake::trajectories::Trajectory<double>>();
    force_tracking_data->Update(x_w_spr, *context_, x_wo_spr, *context_, traj,
                                t);
    const MatrixXd W = force_tracking_data->GetWeight();
    const VectorXd lambda_des = force_tracking_enabled_
        ? force_tracking_data->GetLambdaDes()
        : VectorXd::Zero(force_tracking_data->GetLambdaDes().size());
    MatrixXd full_W = MatrixXd::Zero(id_qp_.ne(), id_qp_.ne());
    VectorXd full_b = VectorXd::Zero(id_qp_.ne());
    full_W.block(force_offset, force_offset, W.rows(), W.cols()) = 2 * W;
    full_b.segment(force_offset, W.rows()) = -2 * W * lambda_des;
    id_qp_.UpdateCost(force_tracking_data->GetName(), full_W, full_b,
                      lambda_des.transpose() * W * lambda_des);
    force_offset += W.rows();
  }

  // Add joint limit constraints
  if (w_joint_limit_ > 0) {
    VectorXd w_joint_limit =
        K_joint_pos_ *
            (x_wo_spr.head(plant_.num_positions()).tail(n_revolute_joints_) -
             q_max_)
                .cwiseMax(0) +
        K_joint_pos_ *
            (x_wo_spr.head(plant_.num_positions()).tail(n_revolute_joints_) -
             q_min_)
                .cwiseMin(0);
    id_qp_.UpdateCost("joint_limit_cost",
                      MatrixXd::Zero(n_revolute_joints_, n_revolute_joints_),
                      w_joint_limit);
  }

  // TODO  (@Brian-Acosta) test double support blending as a force cost
  // (Testing) 6. blend contact forces during double support phase
  if (ds_duration_ > 0) {
    int nc = id_qp_.nc();
    MatrixXd A = MatrixXd::Zero(1, nc / kSpaceDim);
    if (std::find(ds_states_.begin(), ds_states_.end(), fsm_state) !=
        ds_states_.end()) {
      double s = std::clamp(t_since_last_state_switch / ds_duration_, 0.0, 1.0);
      double alpha_left = 0;
      double alpha_right = 0;
      if (prev_distinct_fsm_state_ == right_support_state_) {
        // We want left foot force to gradually increase
        alpha_left = std::clamp(1.0 - s, 0.0, 1.0);
        alpha_right = -s;
      } else if (prev_distinct_fsm_state_ == left_support_state_) {
        alpha_left = -s;
        alpha_right = std::clamp(1.0 - s, 0.0, 1.0);
      }
      A(0, 0) = alpha_left / 2;
      A(0, 1) = alpha_left / 2;
      A(0, 2) = alpha_right / 2;
      A(0, 3) = alpha_right / 2;
    }
    blend_constraint_->UpdateCoefficients(A, VectorXd::Zero(1));
  }

  // test joint-level input cost by fsm state
  if (!fsm_to_w_input_map_.empty()) {
    MatrixXd W = W_input_;
    if (fsm_to_w_input_map_.count(fsm_state)) {
      int j = fsm_to_w_input_map_.at(fsm_state).first;
      double w = fsm_to_w_input_map_.at(fsm_state).second;
      W(j, j) += w;
    }
    id_qp_.UpdateCost("input_cost", W, VectorXd::Zero(n_u_));
  }

  // (Testing) 7. Cost for staying close to the previous input
  if (W_input_smoothing_.size() > 0 && u_prev_) {
    id_qp_.UpdateCost(
        "input_smoothing_cost", W_input_smoothing_,
        -W_input_smoothing_ * *u_prev_,
        0.5 * u_prev_->transpose() * W_input_smoothing_ * *u_prev_);
  }

  if (W_lambda_c_reg_.size() > 0) {
    id_qp_.UpdateCost("lambda_c_cost", (1 + alpha) * W_lambda_c_reg_,
                      VectorXd::Zero(id_qp_.nc()));
  }

  if (W_lambda_h_reg_.size() > 0) {
    id_qp_.UpdateCost("lambda_h_reg", (1 + alpha) * W_lambda_h_reg_,
                      VectorXd::Zero(id_qp_.nh()));
  }
  if (!solver_->IsInitialized()) {
    solver_->InitializeSolver(id_qp_.get_prog(), solver_options_);
  }

  // Solve the QP
  MathematicalProgramResult result;
  result = solver_->Solve(id_qp_.get_prog());
  solve_time_ = result.get_solver_details<OsqpSolver>().run_time;

  last_solution_success_ = result.is_success();
  if (result.is_success()) {
    // Extract solutions
    *dv_sol_ = result.GetSolution(id_qp_.dv());
    *u_sol_ = result.GetSolution(id_qp_.u());
    *lambda_c_sol_ = result.GetSolution(id_qp_.lambda_c());
    *lambda_h_sol_ = result.GetSolution(id_qp_.lambda_h());
    *lambda_e_sol_ = result.GetSolution(id_qp_.lambda_e());
    *epsilon_sol_ = result.GetSolution(id_qp_.epsilon());
  } else {
    const auto& details = result.get_solver_details<OsqpSolver>();
    std::cerr << "OSC QP failed at t = " << t << ": "
              << result.get_solution_result()
              << ", OSQP status_val = " << details.status_val
              << ", iterations = " << details.iter << std::endl;
    *u_prev_ = 0.99 * *u_sol_ + VectorXd::Random(n_u_);
    solver_->DisableWarmStart();
  }

  for (auto& tracking_data : *tracking_data_vec_) {
    if (tracking_data->IsActive(fsm_state)) {
      tracking_data->StoreYddotCommandSol(*dv_sol_);
    }
  }

  return *u_sol_;
}

// TODO (@Yangwill) test that this is equivalent to the previous impact
//  invariant implementation
void OperationalSpaceControl::UpdateImpactInvariantProjection(
    const VectorXd& x_w_spr, const VectorXd& x_wo_spr,
    const Context<double>& context, double t, double t_since_last_state_switch,
    int fsm_state, int next_fsm_state, const MatrixXd& M) const {
  auto map_iterator = contact_names_map_.find(next_fsm_state);

  if (map_iterator == contact_names_map_.end()) {
    ii_lambda_sol_ = VectorXd::Zero(id_qp_.nc() + id_qp_.nh());
    M_Jt_ = MatrixXd::Zero(n_v_, id_qp_.nc() + id_qp_.nh());
    return;
  }

  std::vector<std::string> next_contact_set = map_iterator->second;

  int active_constraint_dim = kSpaceDim * next_contact_set.size() + id_qp_.nh();

  MatrixXd J_next = MatrixXd::Zero(active_constraint_dim, n_v_);
  int row_start = 0;
  for (const auto& cname : next_contact_set) {
    J_next.block(row_start, 0, kSpaceDim, n_v_) =
        id_qp_.get_contact_evaluator(cname).EvalFullJacobian(*context_);
    row_start += kSpaceDim;
  }
  // Holonomic constraints
  if (id_qp_.nh() > 0) {
    J_next.block(row_start, 0, id_qp_.nh(), n_v_) =
        id_qp_.get_holonomic_evaluators().EvalFullJacobian(*context_);
  }
  M_Jt_ = M.llt().solve(J_next.transpose());

  int active_tracking_data_dim = 0;
  for (unsigned int i = 0; i < tracking_data_vec_->size(); i++) {
    auto tracking_data = tracking_data_vec_->at(i).get();

    if (tracking_data->IsActive(fsm_state) &&
        tracking_data->GetImpactInvariantProjection()) {
      VectorXd v_proj = VectorXd::Zero(n_v_);
      active_tracking_data_dim += tracking_data->GetYdotDim();
      if (fixed_position_vec_.at(i).size() != 0) {
        // Create constant trajectory and update
        tracking_data->Update(
            x_w_spr, *context_, x_wo_spr, *context_,
            PiecewisePolynomial<double>(fixed_position_vec_.at(i)), t,
            t_since_last_state_switch, fsm_state, v_proj);
      } else {
        // Read in traj from input port
        const string& traj_name = tracking_data->GetName();
        int port_index = traj_name_to_port_index_map_.at(traj_name);
        const drake::AbstractValue* input_traj =
            EvalAbstractInput(context, port_index);
        const auto& traj =
            input_traj->get_value<drake::trajectories::Trajectory<double>>();
        tracking_data->Update(x_w_spr, *context_, x_wo_spr, *context_, traj, t,
                              t_since_last_state_switch, fsm_state, v_proj);
      }
    }
  }

  MatrixXd A = MatrixXd::Zero(active_tracking_data_dim, active_constraint_dim);
  VectorXd ydot_err_vec = VectorXd::Zero(active_tracking_data_dim);
  int start_row = 0;
  for (auto& tracking_data : *tracking_data_vec_) {
    if (tracking_data->IsActive(fsm_state) &&
        tracking_data->GetImpactInvariantProjection()) {
      A.block(start_row, 0, tracking_data->GetYdotDim(),
              active_constraint_dim) = tracking_data->GetJ() * M_Jt_;
      ydot_err_vec.segment(start_row, tracking_data->GetYdotDim()) =
          tracking_data->GetErrorYdot();
      start_row += tracking_data->GetYdotDim();
    }
  }

  //  int n_holonomic_constraints = id_qp_.nh();
  MatrixXd A_constrained = MatrixXd::Zero(active_constraint_dim + id_qp_.nh(),
                                          active_constraint_dim + id_qp_.nh());
  A_constrained.block(0, 0, active_constraint_dim, active_constraint_dim) =
      A.transpose() * A;
  VectorXd b_constrained = VectorXd::Zero(active_constraint_dim + id_qp_.nh());
  VectorXd Ab = A.transpose() * ydot_err_vec;
  if (id_qp_.nh() > 0) {
    MatrixXd J_h =
        id_qp_.get_holonomic_evaluators().EvalFullJacobian(*context_);
    MatrixXd C = J_h * M_Jt_;
    VectorXd d = J_h * x_w_spr.tail(n_v_);
    A_constrained.block(active_constraint_dim, 0, id_qp_.nh(),
                        active_constraint_dim) = C;
    A_constrained.block(0, active_constraint_dim, active_constraint_dim,
                        id_qp_.nh()) = C.transpose();
    b_constrained << Ab, d;
  } else {
    b_constrained << Ab;
  }

  ii_lambda_sol_ = A_constrained.completeOrthogonalDecomposition()
                       .solve(b_constrained)
                       .head(active_constraint_dim);
}

void OperationalSpaceControl::AssignOscLcmOutput(
    const Context<double>& context, dairlib::lcmt_osc_output* output) const {
  auto state =
      (OutputVector<double>*)this->EvalVectorInput(context, state_port_);
  double total_cost = 0;
  int fsm_state = -1;
  if (used_with_finite_state_machine_) {
    auto fsm_output =
        (BasicVector<double>*)this->EvalVectorInput(context, fsm_port_);
    fsm_state = fsm_output->get_value()(0);
  }

  output->utime = state->get_timestamp() * 1e6;
  output->fsm_state = fsm_state;

  const std::vector<std::pair<std::string, const Eigen::VectorXd&>>
      potential_regularization_cost_names_and_vars{
          {"input_cost", *u_sol_},
          {"acceleration_cost", *dv_sol_},
          {"soft_constraint_cost", *epsilon_sol_},
          {"input_smoothing_cost", *u_sol_},
          {"lambda_c_cost", *lambda_c_sol_},
          {"lambda_h_cost", *lambda_h_sol_}};

  output->regularization_cost_names.clear();
  output->regularization_costs.clear();
  for (const auto& [name, sol] : potential_regularization_cost_names_and_vars) {
    VectorXd y = VectorXd::Zero(1);
    if (id_qp_.has_cost_named(name)) {
      id_qp_.get_cost_evaluator(name).Eval(sol, &y);
    }
    output->regularization_cost_names.emplace_back(name);
    output->regularization_costs.emplace_back(y(0));
    total_cost += y(0);
  }
  output->num_regularization_costs = output->regularization_costs.size();

  output->tracking_data_names.clear();
  output->tracking_data.clear();
  output->tracking_costs.clear();

  lcmt_osc_qp_output qp_output;
  qp_output.solve_time = solve_time_;
  qp_output.u_dim = n_u_;
  qp_output.lambda_c_dim = id_qp_.nc();
  qp_output.lambda_h_dim = id_qp_.nh();
  qp_output.lambda_e_dim = id_qp_.ne();
  qp_output.v_dim = n_v_;
  qp_output.epsilon_dim = id_qp_.nc_active();
  qp_output.u_sol = CopyVectorXdToStdVector(*u_sol_);
  qp_output.lambda_c_sol = CopyVectorXdToStdVector(*lambda_c_sol_);
  qp_output.lambda_h_sol = CopyVectorXdToStdVector(*lambda_h_sol_);
  qp_output.lambda_e_sol = CopyVectorXdToStdVector(*lambda_e_sol_);
  qp_output.dv_sol = CopyVectorXdToStdVector(*dv_sol_);
  qp_output.epsilon_sol = CopyVectorXdToStdVector(*epsilon_sol_);
  output->qp_output = qp_output;

  output->tracking_data = std::vector<lcmt_osc_tracking_data>();
  output->tracking_costs = std::vector<double>();
  output->tracking_data_names = std::vector<std::string>();

  for (unsigned int i = 0; i < tracking_data_vec_->size(); i++) {
    auto tracking_data = tracking_data_vec_->at(i).get();

    lcmt_osc_tracking_data osc_output;
    osc_output.y_dim = tracking_data->GetYDim();
    osc_output.ydot_dim = tracking_data->GetYdotDim();
    osc_output.name = tracking_data->GetName();
    osc_output.is_active = tracking_data->IsActive(fsm_state);
    osc_output.y = std::vector<double>(osc_output.y_dim);
    osc_output.y_des = std::vector<double>(osc_output.y_dim);
    osc_output.error_y = std::vector<double>(osc_output.ydot_dim);
    osc_output.ydot = std::vector<double>(osc_output.ydot_dim);
    osc_output.ydot_des = std::vector<double>(osc_output.ydot_dim);
    osc_output.error_ydot = std::vector<double>(osc_output.ydot_dim);
    osc_output.yddot_des = std::vector<double>(osc_output.ydot_dim);
    osc_output.yddot_command = std::vector<double>(osc_output.ydot_dim);
    osc_output.yddot_command_sol = std::vector<double>(osc_output.ydot_dim);

    if (tracking_data->IsActive(fsm_state)) {
      osc_output.y = CopyVectorXdToStdVector(tracking_data->GetY());
      osc_output.y_des = CopyVectorXdToStdVector(tracking_data->GetYDes());
      osc_output.error_y = CopyVectorXdToStdVector(tracking_data->GetErrorY());
      osc_output.ydot = CopyVectorXdToStdVector(tracking_data->GetYdot());
      osc_output.ydot_des =
          CopyVectorXdToStdVector(tracking_data->GetYdotDes());
      osc_output.error_ydot =
          CopyVectorXdToStdVector(tracking_data->GetErrorYdot());
      osc_output.yddot_des =
          CopyVectorXdToStdVector(tracking_data->GetYddotDes());
      osc_output.yddot_command =
          CopyVectorXdToStdVector(tracking_data->GetYddotCommand());
      osc_output.yddot_command_sol =
          CopyVectorXdToStdVector(tracking_data->GetYddotCommandSol());

      VectorXd y_tracking_cost = VectorXd::Zero(1);
      id_qp_.get_cost_evaluator(tracking_data->GetName())
          .Eval(*dv_sol_, &y_tracking_cost);
      total_cost += y_tracking_cost[0];
      output->tracking_costs.push_back(y_tracking_cost[0]);
      output->tracking_data.push_back(osc_output);
      output->tracking_data_names.push_back(tracking_data->GetName());
    }
  }

  // External force tracking tasks, after the motion tasks and in the same
  // format: y is the QP's force (lambda_e, in the OSC's convention: the force
  // the environment applies to the robot), y_des the target and error_y
  // y_des - y. A force task has no velocity or acceleration, so those fields
  // are zero. Disabled force tracking (SetForceTrackingEnabled) is inactive
  // and, like inactive motion tasks, not published.
  int force_offset = 0;
  for (const auto& force_tracking_data : *force_tracking_data_vec_) {
    const int dim = force_tracking_data->GetWeight().rows();
    if (force_tracking_enabled_) {
      const VectorXd lambda = lambda_e_sol_->segment(force_offset, dim);
      const VectorXd& lambda_des = force_tracking_data->GetLambdaDes();
      const std::vector<double> zeros(dim, 0.0);

      lcmt_osc_tracking_data osc_output;
      osc_output.y_dim = dim;
      osc_output.ydot_dim = dim;
      osc_output.name = force_tracking_data->GetName();
      osc_output.is_active = true;
      osc_output.y = CopyVectorXdToStdVector(lambda);
      osc_output.y_des = CopyVectorXdToStdVector(lambda_des);
      osc_output.error_y = CopyVectorXdToStdVector(lambda_des - lambda);
      osc_output.ydot = zeros;
      osc_output.ydot_des = zeros;
      osc_output.error_ydot = zeros;
      osc_output.yddot_des = zeros;
      osc_output.yddot_command = zeros;
      osc_output.yddot_command_sol = zeros;

      VectorXd force_tracking_cost = VectorXd::Zero(1);
      id_qp_.get_cost_evaluator(force_tracking_data->GetName())
          .Eval(*lambda_e_sol_, &force_tracking_cost);
      total_cost += force_tracking_cost[0];
      output->tracking_costs.push_back(force_tracking_cost[0]);
      output->tracking_data.push_back(osc_output);
      output->tracking_data_names.push_back(force_tracking_data->GetName());
    }
    force_offset += dim;
  }

  *u_prev_ = *u_sol_;
  output->num_tracking_data = output->tracking_data_names.size();
  output->num_regularization_costs = output->regularization_cost_names.size();
}

void OperationalSpaceControl::CalcOptimalInput(
    const drake::systems::Context<double>& context,
    systems::TimestampedVector<double>* control) const {
  // Read in current state and time
  auto robot_output = dynamic_cast<const OutputVector<double>*>(
      EvalVectorInput(context, state_port_));

  VectorXd x_w_spr = robot_output->GetState();
  VectorXd x_wo_spr = x_w_spr;

  double timestamp = robot_output->get_timestamp();

  double current_time = timestamp;

  VectorXd u_sol(n_u_);
  if (used_with_finite_state_machine_) {
    // Read in finite state machine
    auto fsm_output = this->EvalVectorInput(context, fsm_port_);
    double clock_time = current_time;
    if (this->get_input_port(clock_port_).HasValue(context)) {
      auto clock = this->EvalVectorInput(context, clock_port_);
      clock_time = clock->get_value()(0);
    }
    VectorXd fsm_state = fsm_output->get_value();

    double alpha = 0;
    int next_fsm_state = -1;
    if (this->get_input_port_impact_info().HasValue(context)) {
      auto impact_info = (ImpactInfoVector<double>*)this->EvalVectorInput(
          context, impact_info_port_);
      alpha = impact_info->GetAlpha();
      next_fsm_state = impact_info->GetCurrentContactMode();
    }
    // Get discrete states
    const auto prev_event_time =
        context.get_discrete_state(prev_event_time_idx_).get_value();
    u_sol = SolveQp(x_w_spr, x_wo_spr, context, clock_time, fsm_state(0),
                    current_time - prev_event_time(0), alpha, next_fsm_state);
  } else {
    u_sol = SolveQp(x_w_spr, x_wo_spr, context, current_time, -1, current_time,
                    0, -1);
  }

  // Assign the control input
  control->SetDataVector(u_sol);
  control->set_timestamp(robot_output->get_timestamp());
}

void OperationalSpaceControl::CheckTracking(
    const drake::systems::Context<double>& context,
    TimestampedVector<double>* output) const {
  auto robot_output =
      (OutputVector<double>*)this->EvalVectorInput(context, state_port_);
  output->set_timestamp(robot_output->get_timestamp());
  output->get_mutable_value()(0) = 0.0;
  VectorXd y_soft_constraint_cost = VectorXd::Zero(1);
  if (id_qp_.has_cost_named("soft_constraint_cost")) {
    id_qp_.get_cost_evaluator("soft_constraint_cost")
        .Eval(*epsilon_sol_, &y_soft_constraint_cost);
  }
  if (y_soft_constraint_cost[0] > 1e5 ||
      std::isnan(y_soft_constraint_cost[0])) {
    output->get_mutable_value()(0) = 1.0;
  }
}

}  // namespace dairlib::systems::controllers
