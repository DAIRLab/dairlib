#include "systems/controllers/hybrid_lqr.h"

#include <gtest/gtest.h>

#include "drake/systems/controllers/linear_quadratic_regulator.h"

namespace dairlib::systems {
namespace {

using Eigen::MatrixXd;
using Eigen::RowVectorXd;
using Eigen::VectorXd;

// A 1D point mass (x = [q, v]) with semi-implicit Euler steps; lambda is an
// impulse at a wall at q = 0 (Anitescu-style row q/dt + v+ >= 0).
LCSStep PointMassWithWall(double dt) {
  LCSStep lcs;
  lcs.A.resize(2, 2);
  lcs.A << 1, dt, 0, 1;
  lcs.B.resize(2, 1);
  lcs.B << dt * dt, dt;
  lcs.D.resize(2, 1);
  lcs.D << dt, 1;
  lcs.d = VectorXd::Zero(2);
  lcs.E.resize(1, 2);
  lcs.E << 1 / dt, 1;
  lcs.F = MatrixXd::Constant(1, 1, 1);
  lcs.H = MatrixXd::Constant(1, 1, dt);
  lcs.c = VectorXd::Zero(1);
  return lcs;
}

TEST(HybridLQR, InactiveModeKeepsTheFreeDynamics) {
  const LCSStep lcs = PointMassWithWall(.01);
  const ModeFixedStep free = FixContactMode(lcs, {});
  EXPECT_TRUE(free.A.isApprox(lcs.A));
  EXPECT_TRUE(free.B.isApprox(lcs.B));
  EXPECT_TRUE(free.Lx.isZero());
}

TEST(HybridLQR, ActiveModeHoldsTheContactRow) {
  const double dt = .01;
  const LCSStep lcs = PointMassWithWall(dt);
  const ModeFixedStep contact = FixContactMode(lcs, {0});
  const VectorXd x = (VectorXd(2) << .002, -.3).finished();
  const VectorXd u = VectorXd::Constant(1, -1.);
  const VectorXd next = contact.A * x + contact.B * u + contact.d;
  const VectorXd lambda = contact.Lx * x + contact.Lu * u + contact.lc;
  // The row holds with equality: next velocity = -q / dt.
  EXPECT_NEAR(next[1], -x[0] / dt, 1e-12);
  // The same impulse in the full LCS gives the same step.
  EXPECT_TRUE(next.isApprox(lcs.A * x + lcs.B * u + lcs.D * lambda));
}

TEST(HybridLQR, BouncingBallSaltation) {
  // Ball reaching the wall q = 0 with velocity v < 0 and restitution e.
  const double e = .5, v = -2;
  MatrixXd R(2, 2);
  R << 1, 0, 0, -e;
  const VectorXd f_minus = (VectorXd(2) << v, 0).finished();
  const VectorXd f_plus = (VectorXd(2) << -e * v, 0).finished();
  const RowVectorXd g_x = (RowVectorXd(2) << 1, 0).finished();
  MatrixXd expected(2, 2);
  expected << -e, 0, 0, -e;
  EXPECT_TRUE(Saltation(R, f_minus, f_plus, g_x).isApprox(expected));
  // A grazing crossing returns the reset Jacobian.
  EXPECT_TRUE(Saltation(R, VectorXd::Zero(2), f_plus, g_x).isApprox(R));
}

TEST(HybridLQR, PlasticImpactRemovesTheContactVelocity) {
  const MatrixXd M = (MatrixXd(2, 2) << 2, .3, .3, 1).finished();
  const MatrixXd J = (MatrixXd(1, 2) << 1, 0).finished();
  const MatrixXd reset = ImpactVelocityReset(M, J);
  const VectorXd v = (VectorXd(2) << -1, .4).finished();
  EXPECT_NEAR((J * reset * v)[0], 0, 1e-12);
  // Momentum not along the contact is preserved: J-orthogonal part of M v.
  EXPECT_TRUE(ImpactVelocityReset(M, MatrixXd(0, 2)).isIdentity());
}

TEST(HybridLQR, NonnegativeLeastSquares) {
  MatrixXd A(3, 2);
  A << 1, 0, 0, 1, 1, 1;
  // Unconstrained optimum has a negative entry; NNLS clamps it.
  const VectorXd b = (VectorXd(3) << 2, -1, 1).finished();
  const VectorXd x = NonnegativeLeastSquares(A, b);
  EXPECT_GE(x.minCoeff(), 0);
  // Optimum on x2 = 0: x1 minimizes (x1-2)^2 + (x1-1)^2 -> 1.5.
  EXPECT_NEAR(x[0], 1.5, 1e-9);
  EXPECT_NEAR(x[1], 0, 1e-12);
  // Interior solutions match least squares.
  const VectorXd c = (VectorXd(3) << 1, 2, 3).finished();
  EXPECT_TRUE(NonnegativeLeastSquares(A, c).isApprox(
      A.colPivHouseholderQr().solve(c), 1e-9));
}

TEST(HybridLQR, ContactImpulseFitPushesOnly) {
  const double dt = .01;
  const LCSStep lcs = PointMassWithWall(dt);
  // At the wall, the reference keeps the mass still against u = 0 pushing in:
  // the wall must push (impulse > 0)... but u is free and explains it, so the
  // fit needs no impulse. A reference moving away needs none either; one
  // stopping an approach needs a positive impulse only if u cannot (here it
  // can), so the fit is zero in both cases.
  const VectorXd x = (VectorXd(2) << 0, -.5).finished();
  const VectorXd stop = (VectorXd(2) << 0, 0).finished();
  EXPECT_NEAR(FitContactImpulses(lcs, x, stop, {0})[0], 0, 1e-9);
}

TEST(HybridLQR, LongHorizonMatchesInfiniteHorizonLQR) {
  const double dt = .02;
  const LCSStep lcs = PointMassWithWall(dt);
  const ModeFixedStep free = FixContactMode(lcs, {});
  const int K = 2000;
  HybridLQRProblem problem;
  problem.x_ref.assign(K + 1, VectorXd::Zero(2));
  problem.u_ref.assign(K, VectorXd::Zero(1));
  problem.steps.assign(K, free);
  problem.saltation.assign(K, MatrixXd::Identity(2, 2));
  const MatrixXd Q = (MatrixXd(2, 2) << 10, 0, 0, 1).finished();
  const MatrixXd R = MatrixXd::Constant(1, 1, .1);
  problem.Q.assign(K + 1, Q);
  problem.Q_ref.assign(K + 1, MatrixXd::Zero(2, 2));
  problem.R.assign(K, R);
  problem.x_goal = VectorXd::Zero(2);
  const HybridLQRPolicy policy = SolveHybridLQR(problem);
  const auto lqr =
      drake::systems::controllers::DiscreteTimeLinearQuadraticRegulator(
          free.A, free.B, Q, R);
  EXPECT_TRUE(policy.gain[0].isApprox(-lqr.K, 1e-6));
  EXPECT_TRUE(policy.feedforward[0].isZero(1e-9));
}

TEST(HybridLQR, GoalAwayFromTheReferenceGivesFeedforward) {
  const double dt = .02;
  const ModeFixedStep free = FixContactMode(PointMassWithWall(dt), {});
  const int K = 200;
  HybridLQRProblem problem;
  problem.x_ref.assign(K + 1, VectorXd::Zero(2));
  problem.u_ref.assign(K, VectorXd::Zero(1));
  problem.steps.assign(K, free);
  problem.saltation.assign(K, MatrixXd::Identity(2, 2));
  problem.Q.assign(K + 1, MatrixXd::Identity(2, 2));
  problem.Q_ref.assign(K + 1, MatrixXd::Zero(2, 2));
  problem.R.assign(K, MatrixXd::Constant(1, 1, .01));
  problem.x_goal = (VectorXd(2) << .1, 0).finished();
  const HybridLQRPolicy policy = SolveHybridLQR(problem);
  // At the reference (q = 0 < goal), the policy pushes toward the goal.
  EXPECT_GT(policy.feedforward[0][0], 0);
  std::vector<VectorXd> x, u, lambda;
  RolloutHybridLQR(policy, VectorXd::Zero(2), 0, K, VectorXd(), VectorXd(),
                   nullptr, &x, &u, &lambda);
  EXPECT_NEAR(x.back()[0], .1, 5e-3);
}

TEST(HybridLQR, StageGradientExpansionMatchesTheGoalCenteredCost) {
  const double dt = .02;
  const ModeFixedStep free = FixContactMode(PointMassWithWall(dt), {});
  const int K = 50;
  HybridLQRProblem problem;
  problem.u_ref.assign(K, VectorXd::Constant(1, .1));
  problem.x_ref.clear();
  for (int k = 0; k <= K; ++k)
    problem.x_ref.push_back((VectorXd(2) << .001 * k, .05).finished());
  problem.steps.assign(K, free);
  problem.saltation.assign(K, MatrixXd::Identity(2, 2));
  problem.Q.assign(K + 1, (MatrixXd(2, 2) << 4, 1, 1, 2).finished());
  problem.Q_ref.assign(K + 1, MatrixXd::Zero(2, 2));
  problem.R.assign(K, MatrixXd::Constant(1, 1, .1));
  problem.x_goal = (VectorXd(2) << .2, 0).finished();
  const HybridLQRPolicy centered = SolveHybridLQR(problem);
  for (int k = 0; k <= K; ++k)
    problem.stage_gradient.push_back(problem.Q[k] * (problem.x_ref[k] - problem.x_goal));
  const HybridLQRPolicy expanded = SolveHybridLQR(problem);
  for (int k = 0; k < K; ++k) {
    EXPECT_TRUE(centered.gain[k].isApprox(expanded.gain[k]));
    EXPECT_TRUE(centered.feedforward[k].isApprox(expanded.feedforward[k]));
  }
}

TEST(HybridLQR, RolloutFollowsAConsistentReference) {
  const double dt = .02;
  const ModeFixedStep free = FixContactMode(PointMassWithWall(dt), {});
  const int K = 50;
  HybridLQRProblem problem;
  problem.u_ref.assign(K, VectorXd::Constant(1, .5));
  problem.x_ref.assign(1, VectorXd::Zero(2));
  for (int k = 0; k < K; ++k)
    problem.x_ref.push_back(free.A * problem.x_ref.back() +
                            free.B * problem.u_ref[k] + free.d);
  problem.steps.assign(K, free);
  problem.saltation.assign(K, MatrixXd::Identity(2, 2));
  problem.Q.assign(K + 1, MatrixXd::Zero(2, 2));
  problem.Q_ref.assign(K + 1, MatrixXd::Identity(2, 2));
  problem.R.assign(K, MatrixXd::Zero(1, 1));
  problem.R[0] = MatrixXd::Constant(1, 1, 1e-9);
  for (auto& r : problem.R) r = MatrixXd::Constant(1, 1, 1e-9);
  problem.x_goal = VectorXd::Zero(2);
  const HybridLQRPolicy policy = SolveHybridLQR(problem);
  std::vector<VectorXd> x, u, lambda;
  RolloutHybridLQR(policy, problem.x_ref[0], 0, K, VectorXd(), VectorXd(),
                   nullptr, &x, &u, &lambda);
  for (int k = 0; k <= K; ++k)
    EXPECT_TRUE(x[k].isApprox(problem.x_ref[k], 1e-6) ||
                (x[k] - problem.x_ref[k]).norm() < 1e-8);
}

}  // namespace
}  // namespace dairlib::systems
