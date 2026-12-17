#pragma once

#include <functional>
#include <vector>

#include <Eigen/Dense>

namespace dairlib {
namespace systems {

// Hybrid (mode-scheduled) time-varying LQR about a reference trajectory of a
// discrete-time linear complementarity system (LCS)
//   x+ = A x + B u + D lambda + d,
//   0 <= lambda  _|_  E x + F lambda + H u + c >= 0.
// A contact mode fixes, at each step, which lambda are active (their
// complementarity rows hold with equality) and sets the others to zero, which
// makes the step affine in (x, u). Between steps whose modes differ, a
// saltation matrix maps state variations across the mode transition.

// One LCS step (the matrices of LCS index 0).
struct LCSStep {
  Eigen::MatrixXd A, B, D, E, F, H;
  Eigen::VectorXd d, c;
};

// The affine dynamics of one step in a fixed mode, and the active contact
// forces as an affine function of (x, u):
//   x+ = A x + B u + d,  lambda = Lx x + Lu u + lc (zero rows: inactive).
struct ModeFixedStep {
  Eigen::MatrixXd A, B, Lx, Lu;
  Eigen::VectorXd d, lc;
};

// Eliminates the active lambda (their rows of E x + F lambda + H u + c = 0)
// with an SVD pseudo-inverse of their F block, as LCSFactory::FixSomeModes.
ModeFixedStep FixContactMode(const LCSStep& lcs, const std::vector<int>& active,
                             double pinv_threshold = 1e-5);

// Nonnegative least squares min |A x - b| s.t. x >= 0 (Lawson and Hanson's
// active-set method).
Eigen::VectorXd NonnegativeLeastSquares(const Eigen::MatrixXd& A,
                                        const Eigen::VectorXd& b,
                                        int max_iterations = 500);

// The contact impulses that best explain a reference step: lambda >= 0 on the
// candidate indices (zero elsewhere) and u free, minimizing
//   |x_next - (A x + B u + D lambda + d)|^2 + regularization |lambda|^2.
// The free input is eliminated by projecting onto the complement of range(B).
// Returns lambda (size of D's columns).
Eigen::VectorXd FitContactImpulses(const LCSStep& lcs, const Eigen::VectorXd& x,
                                   const Eigen::VectorXd& x_next,
                                   const std::vector<int>& candidates,
                                   double regularization = 1e-8);

// Saltation matrix of a guard g(x) = 0 crossed with flow f_minus before and
// f_plus after a reset with Jacobian R (Kong, Council and Johnson 2021):
//   Xi = R + (f_plus - R f_minus) g_x / (g_x f_minus).
// Returns R when |g_x f_minus| <= min_crossing_rate (a grazing crossing), or
// when the result is not finite or its entries exceed max_entry.
Eigen::MatrixXd Saltation(const Eigen::MatrixXd& R,
                          const Eigen::VectorXd& f_minus,
                          const Eigen::VectorXd& f_plus,
                          const Eigen::RowVectorXd& g_x,
                          double min_crossing_rate = 1e-6,
                          double max_entry = 1e3);

// Plastic-impact velocity reset for contacts with velocity Jacobian J (rows:
// constrained contact directions) and mass matrix M:
//   v+ = (I - M^-1 J^T (J M^-1 J^T)^+ J) v-.
Eigen::MatrixXd ImpactVelocityReset(const Eigen::MatrixXd& M,
                                    const Eigen::MatrixXd& J);

// The problem: K steps about a reference (x_ref has K + 1 states, u_ref K
// inputs). Step k maps x_k to x_{k+1} with steps[k] (in the mode of step k)
// followed by saltation[k] (identity when the mode does not change). Cost
//   sum_k 1/2 |x_k - x_goal|^2_Q[k] + 1/2 |x_k - x_ref_k|^2_Q_ref[k]
//         + 1/2 |u_k - u_ref_k|^2_R[k],  k < K,  plus the terminal state terms with
//   Q[K], Q_ref[K].
// Optional stage_gradient[k] (K + 1 entries) replaces the goal-centered
// state term: the stage cost is then a second-order expansion about x_ref_k,
//   stage_gradient_k . dx + 1/2 |dx|^2_Q[k] + 1/2 |dx|^2_Q_ref[k], dx = x - x_ref_k,
// e.g. for a nonquadratic orientation cost expanded along the reference.
struct HybridLQRProblem {
  std::vector<Eigen::VectorXd> x_ref, u_ref;
  std::vector<Eigen::VectorXd> stage_gradient;
  std::vector<ModeFixedStep> steps;
  std::vector<Eigen::MatrixXd> saltation;
  std::vector<Eigen::MatrixXd> Q, Q_ref, R;
  Eigen::VectorXd x_goal;
};

// u_k = u_ref_k + feedforward_k + gain_k (x - x_ref_k).
struct HybridLQRPolicy {
  std::vector<Eigen::MatrixXd> gain;
  std::vector<Eigen::VectorXd> feedforward;
  // The problem it solves (for rollouts).
  HybridLQRProblem problem;
  int num_steps() const { return static_cast<int>(gain.size()); }
};

// Backward Riccati recursion of the affine LQR problem in deviation
// coordinates dx = x - x_ref, du = u - u_ref:
//   dx_{k+1} = Xi_k (A_k dx_k + B_k du_k) + defect_k,
//   defect_k = A_k x_ref_k + B_k u_ref_k + d_k - x_ref_{k+1}.
HybridLQRPolicy SolveHybridLQR(const HybridLQRProblem& problem);

// Closed-loop rollout of `steps` steps from x0 starting at step k0 of the
// policy (steps past the end repeat the last step). u is clamped to
// [u_lower, u_upper] (empty: unbounded); `normalize` is applied to every
// state (e.g. object quaternion normalization). Outputs x (steps + 1 states),
// u and lambda (steps each).
void RolloutHybridLQR(const HybridLQRPolicy& policy, const Eigen::VectorXd& x0,
                      int k0, int steps, const Eigen::VectorXd& u_lower,
                      const Eigen::VectorXd& u_upper,
                      const std::function<void(Eigen::VectorXd*)>& normalize,
                      std::vector<Eigen::VectorXd>* x,
                      std::vector<Eigen::VectorXd>* u,
                      std::vector<Eigen::VectorXd>* lambda);

}  // namespace systems
}  // namespace dairlib
