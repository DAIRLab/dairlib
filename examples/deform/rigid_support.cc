#include "examples/deform/rigid_support.h"

#include "drake/common/drake_throw.h"
#include "drake/math/cross_product.h"

namespace dairlib {
namespace systems {

using Eigen::MatrixXd;
using Eigen::Vector3d;
using Eigen::VectorXd;

namespace {

MatrixXd TwoBlocks(const MatrixXd& X) {
  MatrixXd out = MatrixXd::Zero(2 * X.rows(), 2 * X.cols());
  out.topLeftCorner(X.rows(), X.cols()) = X;
  out.bottomRightCorner(X.rows(), X.cols()) = X;
  return out;
}

// (S' M S)^-1 S' M, the left inverse of S in the norm of M.
MatrixXd MassWeightedInverse(const MatrixXd& M, const MatrixXd& S) {
  const MatrixXd StM = S.transpose() * M;
  return (StM * S).ldlt().solve(StM);
}

c3::LCS ReduceLCS(const c3::LCS& lcs, const VectorXd& x_bar, const MatrixXd& T,
                  const MatrixXd& T_inverse) {
  std::vector<MatrixXd> A, B, D, E;
  std::vector<VectorXd> d, c;
  for (int t = 0; t < lcs.N(); t++) {
    A.push_back(T_inverse * lcs.A()[t] * T);
    B.push_back(T_inverse * lcs.B()[t]);
    D.push_back(T_inverse * lcs.D()[t]);
    d.push_back(T_inverse * (lcs.A()[t] * x_bar + lcs.d()[t] - x_bar));
    E.push_back(lcs.E()[t] * T);
    c.push_back(lcs.c()[t] + lcs.E()[t] * x_bar);
  }
  return c3::LCS(A, B, D, d, E, lcs.F(), lcs.H(), c, lcs.dt());
}

}  // namespace

MatrixXd RigidSupportBasis(const VectorXd& q, int first, int count) {
  const int n_v = q.size();
  const int after = n_v - 3 * (first + count);
  DRAKE_THROW_UNLESS(n_v % 3 == 0 && first >= 0 && count >= 2 && after >= 0);
  Vector3d center = Vector3d::Zero();
  for (int i = 0; i < count; i++) center += q.segment<3>(3 * (first + i)) / count;
  MatrixXd rotation(3 * count, 3);
  for (int i = 0; i < count; i++) {
    rotation.middleRows(3 * i, 3) = -drake::math::VectorToSkewSymmetric(
        Vector3d(q.segment<3>(3 * (first + i)) - center));
  }
  const Eigen::JacobiSVD<MatrixXd> svd(rotation, Eigen::ComputeThinU);
  const VectorXd sigma = svd.singularValues();
  DRAKE_THROW_UNLESS(sigma(0) > 0);
  const int n_rot = (sigma.array() > 1e-3 * sigma(0)).count();

  const int n_before = 3 * first;
  MatrixXd S = MatrixXd::Zero(n_v, n_before + 3 + n_rot + after);
  S.topLeftCorner(n_before, n_before).setIdentity();
  for (int i = 0; i < count; i++) {
    S.block<3, 3>(n_before + 3 * i, n_before).setIdentity();
  }
  S.block(n_before, n_before + 3, 3 * count, n_rot) =
      svd.matrixU().leftCols(n_rot);
  S.bottomRightCorner(after, after).setIdentity();
  return S;
}

c3::LCS WithRigidSupport(const c3::LCS& lcs, const MatrixXd& M,
                         const MatrixXd& S) {
  const int n_v = M.rows();
  DRAKE_THROW_UNLESS(lcs.num_states() == 2 * n_v && S.rows() == n_v);
  const double dt = lcs.dt();
  // v+ = P (free v+): the projection onto the span of S in the norm of M.
  const MatrixXd P_minus_I =
      S * MassWeightedInverse(M, S) - MatrixXd::Identity(n_v, n_v);
  std::vector<MatrixXd> A = lcs.A(), B = lcs.B(), D = lcs.D(), E = lcs.E(),
                        F = lcs.F(), H = lcs.H();
  std::vector<VectorXd> d = lcs.d(), c = lcs.c();
  for (int t = 0; t < lcs.N(); t++) {
    // Every force enters as D_v = dt M^-1 J_r', so this recovers J_r (0 for the
    // slack rows, which have no v+).
    const MatrixXd J_r = (M * D[t].bottomRows(n_v)).transpose() / dt;
    const MatrixXd dA = P_minus_I * A[t].bottomRows(n_v);
    const MatrixXd dB = P_minus_I * B[t].bottomRows(n_v);
    const MatrixXd dD = P_minus_I * D[t].bottomRows(n_v);
    const VectorXd dd = P_minus_I * d[t].tail(n_v);
    A[t].bottomRows(n_v) += dA;
    B[t].bottomRows(n_v) += dB;
    D[t].bottomRows(n_v) += dD;
    d[t].tail(n_v) += dd;
    A[t].topRows(n_v) += dt * dA;  // q+ = q + dt v+
    B[t].topRows(n_v) += dt * dB;
    D[t].topRows(n_v) += dt * dD;
    d[t].head(n_v) += dt * dd;
    E[t] += J_r * dA;
    H[t] += J_r * dB;
    F[t] += J_r * dD;
    c[t] += J_r * dd;
  }
  return c3::LCS(A, B, D, d, E, F, H, c, dt);
}

ReducedStateLCS::ReducedStateLCS(const c3::LCS& rigid_lcs, const MatrixXd& M,
                                 const MatrixXd& S, const VectorXd& q0)
    : x_bar((VectorXd(2 * q0.size()) << q0, VectorXd::Zero(q0.size()))
                .finished()),
      T(TwoBlocks(S)),
      T_inverse(TwoBlocks(MassWeightedInverse(M, S))),
      lcs(ReduceLCS(rigid_lcs, x_bar, T, T_inverse)) {}

VectorXd ReducedStateLCS::ReduceTarget(const MatrixXd& Q,
                                       const VectorXd& x_des) const {
  return ReduceCost(Q).completeOrthogonalDecomposition().solve(
      T.transpose() * Q * (x_des - x_bar));
}

}  // namespace systems
}  // namespace dairlib
