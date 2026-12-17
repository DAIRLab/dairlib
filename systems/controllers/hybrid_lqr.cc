#include "systems/controllers/hybrid_lqr.h"

#include <cmath>

#include "drake/common/drake_assert.h"
#include "drake/common/drake_throw.h"

namespace dairlib {
namespace systems {

using Eigen::MatrixXd;
using Eigen::RowVectorXd;
using Eigen::VectorXd;

namespace {
MatrixXd PseudoInverse(const MatrixXd& matrix, double threshold) {
  if (matrix.size() == 0) return MatrixXd::Zero(matrix.cols(), matrix.rows());
  Eigen::BDCSVD<MatrixXd> svd(matrix, Eigen::ComputeThinU | Eigen::ComputeThinV);
  svd.setThreshold(threshold);
  return svd.solve(MatrixXd::Identity(matrix.rows(), matrix.rows()));
}
}  // namespace

ModeFixedStep FixContactMode(const LCSStep& lcs, const std::vector<int>& active,
                             double pinv_threshold) {
  const int n_x = lcs.A.rows(), n_u = lcs.B.cols(), n_lambda = lcs.D.cols();
  const int n_a = active.size();
  MatrixXd S = MatrixXd::Zero(n_a, n_lambda);
  for (int i = 0; i < n_a; ++i) {
    DRAKE_THROW_UNLESS(active[i] >= 0 && active[i] < n_lambda);
    S(i, active[i]) = 1;
  }
  // lambda_a = -F_aa^+ (E_a x + H_a u + c_a), lambda = S^T lambda_a.
  const MatrixXd F_inv = PseudoInverse(S * lcs.F * S.transpose(), pinv_threshold);
  ModeFixedStep step;
  step.Lx = -S.transpose() * F_inv * S * lcs.E;
  step.Lu = -S.transpose() * F_inv * S * lcs.H;
  step.lc = -S.transpose() * F_inv * S * lcs.c;
  step.A = lcs.A + lcs.D * step.Lx;
  step.B = lcs.B + lcs.D * step.Lu;
  step.d = lcs.d + lcs.D * step.lc;
  DRAKE_THROW_UNLESS(step.A.rows() == n_x && step.B.cols() == n_u);
  return step;
}

VectorXd NonnegativeLeastSquares(const MatrixXd& A, const VectorXd& b,
                                 int max_iterations) {
  const int n = A.cols();
  VectorXd x = VectorXd::Zero(n);
  std::vector<bool> passive(n, false);
  const double tolerance = 1e-10 * std::max(1., A.cwiseAbs().maxCoeff()) *
                           std::max(1., b.cwiseAbs().maxCoeff());
  for (int iteration = 0; iteration < max_iterations; ++iteration) {
    const VectorXd w = A.transpose() * (b - A * x);
    int best = -1;
    double largest = tolerance;
    for (int i = 0; i < n; ++i)
      if (!passive[i] && w[i] > largest) {
        largest = w[i];
        best = i;
      }
    if (best < 0) break;
    passive[best] = true;
    while (true) {
      std::vector<int> set;
      for (int i = 0; i < n; ++i)
        if (passive[i]) set.push_back(i);
      MatrixXd A_p(A.rows(), set.size());
      for (size_t j = 0; j < set.size(); ++j) A_p.col(j) = A.col(set[j]);
      const VectorXd z_p = A_p.colPivHouseholderQr().solve(b);
      VectorXd z = VectorXd::Zero(n);
      for (size_t j = 0; j < set.size(); ++j) z[set[j]] = z_p[j];
      bool feasible = true;
      for (int i : set) feasible = feasible && z[i] > 0;
      if (feasible) {
        x = z;
        break;
      }
      // Step toward z until a passive variable reaches zero.
      double alpha = 1;
      for (int i : set)
        if (z[i] <= 0) alpha = std::min(alpha, x[i] / (x[i] - z[i]));
      x += alpha * (z - x);
      for (int i : set)
        if (x[i] <= tolerance) {
          x[i] = 0;
          passive[i] = false;
        }
    }
  }
  return x;
}

VectorXd FitContactImpulses(const LCSStep& lcs, const VectorXd& x,
                            const VectorXd& x_next,
                            const std::vector<int>& candidates,
                            double regularization) {
  const int n_lambda = lcs.D.cols();
  VectorXd lambda = VectorXd::Zero(n_lambda);
  if (candidates.empty()) return lambda;
  const VectorXd residual = x_next - lcs.A * x - lcs.d;
  // Projector onto the complement of range(B): the input explains what it can.
  const Eigen::JacobiSVD<MatrixXd> svd(lcs.B, Eigen::ComputeThinU);
  const int rank = svd.rank();
  const MatrixXd U = svd.matrixU().leftCols(rank);
  const MatrixXd P = MatrixXd::Identity(residual.size(), residual.size()) - U * U.transpose();
  MatrixXd D_c(residual.size(), candidates.size());
  for (size_t j = 0; j < candidates.size(); ++j) D_c.col(j) = lcs.D.col(candidates[j]);
  MatrixXd A(residual.size() + candidates.size(), candidates.size());
  A << P * D_c, std::sqrt(regularization) * MatrixXd::Identity(candidates.size(), candidates.size());
  VectorXd b(residual.size() + candidates.size());
  b << P * residual, VectorXd::Zero(candidates.size());
  const VectorXd fit = NonnegativeLeastSquares(A, b);
  for (size_t j = 0; j < candidates.size(); ++j) lambda[candidates[j]] = fit[j];
  return lambda;
}

MatrixXd Saltation(const MatrixXd& R, const VectorXd& f_minus,
                   const VectorXd& f_plus, const RowVectorXd& g_x,
                   double min_crossing_rate, double max_entry) {
  const double rate = g_x.dot(f_minus);
  if (!std::isfinite(rate) || std::abs(rate) <= min_crossing_rate) return R;
  const MatrixXd xi = R + (f_plus - R * f_minus) * g_x / rate;
  if (!xi.allFinite() || xi.cwiseAbs().maxCoeff() > max_entry) return R;
  return xi;
}

MatrixXd ImpactVelocityReset(const MatrixXd& M, const MatrixXd& J) {
  const int n_v = M.rows();
  if (J.rows() == 0) return MatrixXd::Identity(n_v, n_v);
  const MatrixXd M_inv_Jt = M.ldlt().solve(J.transpose());
  const MatrixXd inverse = PseudoInverse(J * M_inv_Jt, 1e-8);
  return MatrixXd::Identity(n_v, n_v) - M_inv_Jt * inverse * J;
}

HybridLQRPolicy SolveHybridLQR(const HybridLQRProblem& problem) {
  const int K = problem.steps.size();
  DRAKE_THROW_UNLESS(K > 0);
  DRAKE_THROW_UNLESS(static_cast<int>(problem.x_ref.size()) == K + 1 &&
                     static_cast<int>(problem.u_ref.size()) == K &&
                     static_cast<int>(problem.saltation.size()) == K &&
                     static_cast<int>(problem.Q.size()) == K + 1 &&
                     static_cast<int>(problem.Q_ref.size()) == K + 1 &&
                     static_cast<int>(problem.R.size()) == K);
  DRAKE_THROW_UNLESS(problem.stage_gradient.empty() ||
                     static_cast<int>(problem.stage_gradient.size()) == K + 1);
  // The state cost's gradient at x_ref_k (with respect to dx).
  const auto gradient = [&](int k) -> VectorXd {
    if (!problem.stage_gradient.empty()) return problem.stage_gradient[k];
    return problem.Q[k] * (problem.x_ref[k] - problem.x_goal);
  };
  HybridLQRPolicy policy;
  policy.problem = problem;
  policy.gain.resize(K);
  policy.feedforward.resize(K);
  MatrixXd P = problem.Q[K] + problem.Q_ref[K];
  VectorXd p = gradient(K);
  for (int k = K - 1; k >= 0; --k) {
    const auto& step = problem.steps[k];
    const MatrixXd& xi = problem.saltation[k];
    const MatrixXd A = xi * step.A, B = xi * step.B;
    const VectorXd defect = step.A * problem.x_ref[k] +
                            step.B * problem.u_ref[k] + step.d -
                            problem.x_ref[k + 1];
    const VectorXd Pc = P * defect + p;
    const MatrixXd Qxx = problem.Q[k] + problem.Q_ref[k] + A.transpose() * P * A;
    MatrixXd Quu = problem.R[k] + B.transpose() * P * B;
    Quu = .5 * (Quu + Quu.transpose()).eval();
    const MatrixXd Qux = B.transpose() * P * A;
    const VectorXd qx = gradient(k) + A.transpose() * Pc;
    // R penalizes the deviation from the reference input.
    const VectorXd qu = B.transpose() * Pc;
    const Eigen::LDLT<MatrixXd> ldlt(Quu);
    DRAKE_THROW_UNLESS(ldlt.info() == Eigen::Success);
    const MatrixXd gain = -ldlt.solve(Qux);
    const VectorXd feedforward = -ldlt.solve(qu);
    DRAKE_THROW_UNLESS(gain.allFinite() && feedforward.allFinite());
    policy.gain[k] = gain;
    policy.feedforward[k] = feedforward;
    P = Qxx + gain.transpose() * Quu * gain + gain.transpose() * Qux +
        Qux.transpose() * gain;
    P = .5 * (P + P.transpose()).eval();
    p = qx + gain.transpose() * Quu * feedforward + gain.transpose() * qu +
        Qux.transpose() * feedforward;
  }
  return policy;
}

void RolloutHybridLQR(const HybridLQRPolicy& policy, const VectorXd& x0, int k0,
                      int steps, const VectorXd& u_lower, const VectorXd& u_upper,
                      const std::function<void(VectorXd*)>& normalize,
                      std::vector<VectorXd>* x, std::vector<VectorXd>* u,
                      std::vector<VectorXd>* lambda) {
  const auto& problem = policy.problem;
  const int K = policy.num_steps();
  DRAKE_THROW_UNLESS(K > 0 && steps >= 0 && k0 >= 0);
  x->assign(1, x0);
  u->clear();
  lambda->clear();
  for (int j = 0; j < steps; ++j) {
    const VectorXd& state = x->back();
    const int k = std::min(k0 + j, K - 1);
    const bool past_end = k0 + j >= K;
    const auto& step = problem.steps[k];
    // Past the end: regulate about the final reference state.
    const VectorXd& reference = past_end ? problem.x_ref[K] : problem.x_ref[k];
    VectorXd input = problem.u_ref[k] + policy.feedforward[k] +
                     policy.gain[k] * (state - reference);
    if (u_lower.size()) input = input.cwiseMax(u_lower);
    if (u_upper.size()) input = input.cwiseMin(u_upper);
    VectorXd next;
    if (past_end) {
      next = step.A * state + step.B * input + step.d;
    } else {
      // The LQR's own model: the step's affine dynamics in deviation
      // coordinates, mapped across a mode transition by the saltation matrix.
      const VectorXd dx = state - problem.x_ref[k];
      const VectorXd du = input - problem.u_ref[k];
      const VectorXd defect = step.A * problem.x_ref[k] +
                              step.B * problem.u_ref[k] + step.d -
                              problem.x_ref[k + 1];
      next = problem.x_ref[k + 1] + problem.saltation[k] * (step.A * dx + step.B * du) +
             defect;
    }
    if (normalize) normalize(&next);
    DRAKE_THROW_UNLESS(next.allFinite() && input.allFinite());
    u->push_back(input);
    lambda->push_back(step.Lx * state + step.Lu * input + step.lc);
    x->push_back(next);
  }
}

}  // namespace systems
}  // namespace dairlib
