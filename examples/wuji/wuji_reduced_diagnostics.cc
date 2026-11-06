#include "examples/wuji/wuji_reduced_diagnostics.h"

#include <iomanip>
#include <iostream>
#include <limits>

#include "drake/solvers/moby_lcp_solver.h"
#include "drake/solvers/osqp_solver.h"
#include "drake/systems/analysis/simulator.h"

namespace dairlib::wuji {
namespace {
VectorXd Configuration(const VectorXd& nominal, const VectorXd& offset) {
  VectorXd result = offset;
  result.tail(3) /= 100.;
  return nominal + result;
}
double Yaw(const VectorXd& q) {
  const Eigen::Vector4d quat = q.segment<4>(20).normalized();
  return std::atan2(2 * (quat[0] * quat[3] + quat[1] * quat[2]),
                    1 - 2 * (quat[2] * quat[2] + quat[3] * quat[3]));
}
double Rotation(const VectorXd& a, const VectorXd& b) {
  return std::remainder(Yaw(a) - Yaw(b), 2 * M_PI) * 180 / M_PI;
}
void Normalize(VectorXd* q) { q->segment<4>(20).normalize(); }
VectorXd ExactStep(const c3::LCS& lcs, const VectorXd& x,
                   const VectorXd& command) {
  // LCS::Simulate currently discards the LCP solver's success flag. Check
  // feasibility explicitly so a failed independent solve cannot look like
  // evidence that the C3 plan agrees with its own dynamics.
  drake::solvers::MobyLcpSolver solver;
  const VectorXd b = lcs.E()[0] * x + lcs.H()[0] * command + lcs.c()[0];
  VectorXd force;
  bool ok = solver.SolveLcpLemke(lcs.F()[0], b, &force);
  if (!ok) ok = solver.SolveLcpLemkeRegularized(lcs.F()[0], b, &force);
  auto valid = [&]() {
    if (!ok || !force.allFinite()) return false;
    const VectorXd slack = lcs.F()[0] * force + b;
    return force.minCoeff() >= -1e-7 && slack.minCoeff() >= -1e-7 &&
           force.cwiseProduct(slack).cwiseAbs().maxCoeff() <= 1e-5;
  };
  if (!valid() && lcs.F()[0].isApprox(lcs.F()[0].transpose(), 1e-9)) {
    // F is PSD, so the LCP is also the KKT system of this convex QP.
    // Use a second solver to distinguish a Lemke failure from a valid step.
    drake::solvers::MathematicalProgram program;
    const auto lambda = program.NewContinuousVariables(b.size());
    program.AddBoundingBoxConstraint(0., std::numeric_limits<double>::infinity(), lambda);
    // F = W P W' is PSD analytically. Roundoff in its rank-deficient matrix
    // can fool Drake's convexity test; verify that bound before marking it.
    const MatrixXd symmetric = .5 * (lcs.F()[0] + lcs.F()[0].transpose());
    DRAKE_THROW_UNLESS(Eigen::SelfAdjointEigenSolver<MatrixXd>(symmetric)
                          .eigenvalues().minCoeff() >= -1e-8);
    program.AddQuadraticCost(symmetric, b, lambda, true);
    program.SetSolverOption(drake::solvers::OsqpSolver::id(), "eps_abs", 1e-9);
    program.SetSolverOption(drake::solvers::OsqpSolver::id(), "eps_rel", 1e-9);
    program.SetSolverOption(drake::solvers::OsqpSolver::id(), "max_iter", 100000);
    const auto result = drake::solvers::OsqpSolver().Solve(program);
    ok = result.is_success();
    if (ok) force = result.GetSolution(lambda);
  }
  if (!valid()) {
    std::cout << "LCP_AUDIT_FAILED: independent contact solve did not pass "
                 "nonnegativity/complementarity checks; recording NaN\n";
    return VectorXd::Constant(x.size(), std::numeric_limits<double>::quiet_NaN());
  }
  return lcs.A()[0] * x + lcs.B()[0] * command + lcs.D()[0] * force + lcs.d()[0];
}
}  // namespace

ReducedDiagnostics::ReducedDiagnostics(
    const std::string& prefix, const Settings& settings,
    const ReducedOptions& options, const Plant& plant, Index hand,
    const drake::systems::Diagram<double>& diagram)
    : plant_(plant), hand_(hand), diagram_(diagram),
      rollout_model_(settings, options),
      plans_(prefix + "_plans.csv"), contacts_(prefix + "_contacts.csv"),
      steps_(prefix + "_steps.csv"), rollouts_(prefix + "_rollouts.csv"),
      models_(prefix + "_models.csv"), admm_(prefix + "_admm.csv") {
  for (auto* stream : {&plans_, &contacts_, &steps_, &rollouts_, &models_, &admm_}) {
    DRAKE_THROW_UNLESS(stream->good());
    *stream << std::setprecision(12);
  }
  plans_ << "time,knot,yaw_step_deg,quaternion_norm,orientation_cost,position_cost,"
            "joint_cost,input_cost,lambda_consensus_cost,eta_consensus_cost,"
            "dynamics_residual,command_step_rad,polished,held\n";
  admm_ << "time,stage,yaw_step_deg,min_lambda,min_eta,max_complementarity_Nm,"
           "polished,held\n";
  contacts_ << "time,stage,contact,name,start_gap_m,linear_end_gap_m,"
               "nonlinear_end_gap_m,force_ray_sum_N,min_lambda_N,min_eta_m,"
               "max_complementarity_Nm,friction_slack_N,slip_dual_m,"
               "tauz_on_cube_Nm,fx_on_cube_N,fy_on_cube_N,fz_on_cube_N\n";
  steps_ << "time,next_time,c3_yaw_step_deg,lcp_yaw_step_deg,measured_yaw_step_deg,"
            "c3_position_error_m,lcp_position_error_m,c3_joint_rmse_rad,"
            "lcp_joint_rmse_rad\n";
  rollouts_ << "time,knot,model,yaw_step_deg,x,y,z,quaternion_norm,"
               "joint_motion_rad,min_selected_gap_m\n";
  models_ << "time,F_min_eigenvalue,F_symmetry_error,object_B_norm,"
             "normal_gap_jacobian_max_error,normal_gap_jacobian_rmse,"
             "num_contact_variables,joint_stop_candidates\n";
}

void ReducedDiagnostics::Observe(double time, const VectorXd& q) {
  if (pending_time_ < 0) return;
  steps_ << pending_time_ << ',' << time << ','
         << Rotation(pending_prediction_, pending_q_) << ','
         << Rotation(pending_lcp_, pending_q_) << ',' << Rotation(q, pending_q_)
         << ',' << (pending_prediction_.tail(3) - q.tail(3)).norm()
         << ',' << (pending_lcp_.tail(3) - q.tail(3)).norm()
         << ',' << (pending_prediction_.head(20) - q.head(20)).norm() / std::sqrt(20.)
         << ',' << (pending_lcp_.head(20) - q.head(20)).norm() / std::sqrt(20.)
         << '\n';
  pending_time_ = -1;
}

void ReducedDiagnostics::Record(double time, WujiReducedModel& planner,
                                const VectorXd& q, const VectorXd& v,
                                const Context& root_context) {
  Observe(time, q);
  const auto& a = planner.audit();
  const auto& options = planner.options();
  const auto& lcs = *a.lcs;
  const int n = 27, m = a.lambda.rows(), u = 20;
  const VectorXd initial_gaps = planner.gaps();
  for (int k = 0; k < options.horizon; ++k)
    admm_ << time << ',' << k << ','
          << Rotation(Configuration(a.nominal, a.admm_x.col(k)), a.nominal)
          << ',' << a.admm_lambda.col(k).minCoeff()
          << ',' << a.admm_eta.col(k).minCoeff()
          << ',' << .001 * a.admm_lambda.col(k).cwiseProduct(a.admm_eta.col(k))
                                   .cwiseAbs().maxCoeff()
          << ',' << planner.polished() << ',' << a.held << '\n';
  for (int k = 0; k <= options.horizon; ++k) {
    const VectorXd error = a.x.col(k) - a.desired;
    const auto predicted = Configuration(a.nominal, a.x.col(k));
    double lambda_cost = 0, eta_cost = 0, dynamics = 0, input_cost = 0,
           command_step = 0;
    if (k < options.horizon) {
      const VectorXd du = options.input_difference_cost
          ? (k > 0 ? VectorXd(a.u.col(k) - a.u.col(k - 1))
                   : VectorXd(a.u.col(k) - a.input_anchor))
          : VectorXd(a.u.col(k));
      input_cost = options.input_weight * du.squaredNorm();
      command_step = a.u.col(k).cwiseAbs().maxCoeff();
      dynamics = (a.x.col(k + 1) - lcs.A()[k] * a.x.col(k) -
                  lcs.B()[k] * a.u.col(k) - lcs.D()[k] * a.lambda.col(k) -
                  lcs.d()[k]).lpNorm<Eigen::Infinity>();
      // C3Plus's final QP targets delta (not delta-w). Report the equivalent
      // nonnegative squared costs, restoring constants omitted by the QP.
      const double rho = options.contact_weight *
                          std::pow(options.rho_scale, options.iterations) /
                          (a.contact_scale * a.contact_scale);
      for (int j = 0; !planner.polished() && !a.held && j < m; ++j) {
        const bool inactive = a.projection(n + j, k) == 0;
        const int stride = options.friction_directions + 2;
        const bool slip_dual = options.stewart_trinkle &&
            j < stride * initial_gaps.size() && j % stride == stride - 1;
        lambda_cost += rho * (slip_dual ? options.slip_dual_weight : 1) * (inactive ? 10 : 1) *
            std::pow(a.lambda(j, k) - a.projection(n + j, k), 2);
        eta_cost += rho * (slip_dual ? 1 : options.eta_weight) * (inactive ? 1 : 10) *
            std::pow(a.eta(j, k) - a.projection(n + m + u + j, k), 2);
      }
    }
    const double terminal = k == options.horizon ? options.terminal_weight : 1.;
    plans_ << time << ',' << k << ',' << Rotation(predicted, a.nominal)
           << ',' << predicted.segment<4>(20).norm()
           << ',' << terminal * options.orientation_weight * error.segment<4>(20).squaredNorm()
           << ',' << terminal * options.position_weight * error.tail(3).squaredNorm()
           << ',' << terminal * .01 * error.head(20).squaredNorm() << ',' << input_cost
           << ',' << lambda_cost << ',' << eta_cost << ',' << dynamics
           << ',' << command_step << ',' << planner.polished() << ',' << a.held << '\n';
    if (k == options.horizon) continue;
    const VectorXd end = Configuration(a.nominal, a.x.col(k + 1));
    const VectorXd nonlinear_gaps = end.allFinite() ? planner.SelectedContactGaps(end)
        : VectorXd::Constant(initial_gaps.size(), std::numeric_limits<double>::quiet_NaN());
    const VectorXd linear_gaps = initial_gaps +
                                 a.normal_gap_jacobian * a.x.col(k + 1);
    for (int i = 0; i < initial_gaps.size(); ++i) {
      const int stride = options.stewart_trinkle ? options.friction_directions + 2 : 4;
      const VectorXd lambda = a.lambda.col(k).segment(stride * i, stride);
      const VectorXd eta = a.eta.col(k).segment(stride * i, stride);
      const double force_N = .1 * (options.stewart_trinkle ? lambda[0] : lambda.sum());
      const VectorXd wrench = a.generalized_forces.block(20, stride * i, 6, stride) * lambda;
      contacts_ << time << ',' << k << ',' << i << ',' << a.contact_names[i]
                << ',' << initial_gaps[i] << ',' << linear_gaps[i]
                << ',' << nonlinear_gaps[i] << ',' << force_N
                << ',' << .1 * lambda.head(options.stewart_trinkle ? stride - 1 : 4).minCoeff()
                << ',' << .01 * eta.head(options.stewart_trinkle ? stride - 1 : 4).minCoeff()
                << ',' << .001 * lambda.cwiseProduct(eta).cwiseAbs().maxCoeff()
                << ',' << (options.stewart_trinkle ? .1 * eta[stride - 1] : 0)
                << ',' << (options.stewart_trinkle ? .01 * lambda[stride - 1] : 0)
                << ',' << wrench[2] << ',' << wrench[3] << ',' << wrench[4]
                << ',' << wrench[5] << '\n';
    }
  }
  pending_q_ = q;
  pending_time_ = time;
  pending_prediction_ = Configuration(a.nominal, a.x.col(1));
  pending_lcp_ = Configuration(a.nominal,
                              ExactStep(lcs, VectorXd::Zero(27), a.u.col(0)));

  // Four open-loop comparisons per 8 s run. Every rollout receives the same
  // entire optimized joint-command sequence; none receives future feedback.
  if (count_++ % 40 != 0) return;
  MatrixXd analytical = a.normal_gap_jacobian;
  analytical.rightCols(3) *= 100.;  // Convert cm-coordinate derivatives to SI.
  MatrixXd numerical(analytical.rows(), analytical.cols());
  const double epsilon = 1e-6;
  for (int j = 0; j < n; ++j) {
    VectorXd plus = a.nominal, minus = a.nominal;
    plus[j] += epsilon;
    minus[j] -= epsilon;
    numerical.col(j) = (planner.SelectedContactGaps(plus) -
                         planner.SelectedContactGaps(minus)) / (2 * epsilon);
  }
  const MatrixXd jacobian_error = analytical - numerical;
  models_ << time << ','
          << (lcs.F()[0].isApprox(lcs.F()[0].transpose(), 1e-9)
                  ? Eigen::SelfAdjointEigenSolver<MatrixXd>(lcs.F()[0]).eigenvalues().minCoeff()
                  : std::numeric_limits<double>::quiet_NaN())
          << ',' << (lcs.F()[0] - lcs.F()[0].transpose()).cwiseAbs().maxCoeff()
          << ',' << lcs.B()[0].bottomRows(7).norm()
          << ',' << jacobian_error.cwiseAbs().maxCoeff()
          << ',' << jacobian_error.norm() / std::sqrt(jacobian_error.size())
          << ',' << m << ',' << a.joint_stops << '\n';
  auto root = root_context.Clone();
  drake::systems::Simulator<double> branch(diagram_, std::move(root));
  branch.Initialize();
  auto& pc = plant_.GetMyMutableContextFromRoot(&branch.get_mutable_context());
  VectorXd frozen = VectorXd::Zero(27), nonlinear = a.nominal;
  auto write = [&](int knot, const std::string& model, const VectorXd& state) {
    rollouts_ << time << ',' << knot << ',' << model << ','
              << Rotation(state, a.nominal) << ',' << state[24] << ','
              << state[25] << ',' << state[26] << ','
              << state.segment<4>(20).norm() << ','
              << (state.head(20) - a.nominal.head(20)).norm() << ','
              << (state.allFinite() ? planner.SelectedContactGaps(state).minCoeff()
                                    : std::numeric_limits<double>::quiet_NaN()) << '\n';
  };
  for (int k = 0; k <= options.horizon; ++k) {
    write(k, "c3", Configuration(a.nominal, a.x.col(k)));
    write(k, "frozen_lcp", Configuration(a.nominal, frozen));
    write(k, "relinearized_lcp", nonlinear);
    write(k, "drake", plant_.GetPositions(pc));
    if (k == options.horizon) break;
    const VectorXd command = planner.commands().col(k);
    if (frozen.allFinite()) frozen = ExactStep(lcs, frozen, a.u.col(k));
    if (nonlinear.allFinite()) {
      const auto local_lcs = rollout_model_.Linearize(nonlinear);
      nonlinear = Configuration(nonlinear, ExactStep(local_lcs,
          VectorXd::Zero(27), command - nonlinear.head(20)));
      if (nonlinear.allFinite()) Normalize(&nonlinear);
    }
    const int steps = std::llround(options.dt / .001);
    for (int j = 0; j < steps; ++j) {
      const VectorXd bq = plant_.GetPositions(pc), bv = plant_.GetVelocities(pc);
      const VectorXd torque = planner.Servo(bq, bv, command);
      plant_.get_actuation_input_port(hand_).FixValue(&pc, torque);
      branch.AdvanceTo(time + k * options.dt + (j + 1) * .001);
    }
  }
}
}  // namespace dairlib::wuji
