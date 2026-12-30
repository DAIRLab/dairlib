#include "examples/deform/elastic_joints.h"

#include "drake/common/drake_throw.h"

namespace dairlib {
namespace systems {

using Eigen::MatrixXd;
using Eigen::VectorXd;

c3::LCS WithElasticJoints(const c3::LCS& lcs, const MatrixXd& M,
                          const VectorXd& q0,
                          const std::vector<double>& stiffness) {
  const int n_v = M.rows();
  const int n = stiffness.size();
  const int first = lcs.num_lambdas() - 3 * n;  // the joints' slack rows
  const double dt = lcs.dt();
  DRAKE_THROW_UNLESS(lcs.num_states() == 2 * n_v && q0.size() == n_v);
  DRAKE_THROW_UNLESS(first >= 0);

  std::vector<MatrixXd> A = lcs.A(), B = lcs.B(), D = lcs.D(), E = lcs.E(),
                        F = lcs.F(), H = lcs.H();
  std::vector<VectorXd> d = lcs.d(), c = lcs.c();
  const Eigen::LDLT<MatrixXd> M_ldlt(M);
  for (int t = 0; t < lcs.N(); t++) {
    MatrixXd JtKJ = MatrixXd::Zero(n_v, n_v);
    for (int j = 0; j < n; j++) {
      if (stiffness[j] <= 0) continue;
      const VectorXd J = E[t].row(first + n + 2 * j).tail(n_v);
      JtKJ += stiffness[j] * J * J.transpose();
      c[t](first + j) = 0;  // no yield force
    }
    const MatrixXd W = dt * M_ldlt.solve(JtKJ);
    const Eigen::PartialPivLU<MatrixXd> S(MatrixXd::Identity(n_v, n_v) +
                                          dt * W);
    // Every force enters as D_v = dt M^-1 J_r', so this recovers J_r (0 for the
    // slack rows, which have no v+).
    const MatrixXd J_r = (M * D[t].bottomRows(n_v)).transpose() / dt;

    // Changes of the velocity rows.
    MatrixXd A_v = A[t].bottomRows(n_v);
    A_v.leftCols(n_v) -= W;
    const MatrixXd dA = S.solve(A_v) - A[t].bottomRows(n_v);
    const MatrixXd dB = S.solve(B[t].bottomRows(n_v)) - B[t].bottomRows(n_v);
    const MatrixXd dD = S.solve(D[t].bottomRows(n_v)) - D[t].bottomRows(n_v);
    const VectorXd dd = S.solve(d[t].tail(n_v) + W * q0) - d[t].tail(n_v);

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

}  // namespace systems
}  // namespace dairlib
