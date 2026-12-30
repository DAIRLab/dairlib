#include "examples/deform/elastic_joints.h"

#include <gtest/gtest.h>

namespace dairlib {
namespace systems {
namespace {

using Eigen::MatrixXd;
using Eigen::VectorXd;

// Three nodes in 3D (9 velocities), two external contact rows and two joints.
// The plastic LCS is assembled as in ElastoPlasticLCSFactory.
struct Case {
  Case() {
    std::srand(1);
    M = VectorXd::LinSpaced(9, 0.02, 0.05).asDiagonal();
    J_ext = MatrixXd::Random(2, 9);
    J.resize(2, 9);
    J << 1, 0, 0, -1, 0, 0, 0, 0, 0,  //
        0, 0, 0, 0, 0.6, 0.8, 0, -0.6, -0.8;
    J_r = MatrixXd::Zero(8, 9);
    J_r.topRows(2) = J_ext;
    for (int j = 0; j < 2; j++) {
      J_r.row(4 + 2 * j) = J.row(j);
      J_r.row(5 + 2 * j) = -J.row(j);
    }
    B_v = MatrixXd::Random(9, 3);
    g = VectorXd::Random(9);
    c_r = VectorXd::Random(8);
    c_r.segment(2, 2) << 0.3, 0.4;  // yield forces
    const MatrixXd I = MatrixXd::Identity(9, 9);
    const MatrixXd Dv = dt * M.inverse() * J_r.transpose();
    MatrixXd A = MatrixXd::Identity(18, 18), B(18, 3), D(18, 8), E(8, 18);
    A.topRightCorner(9, 9) = dt * I;
    B << dt * dt * B_v, dt * B_v;
    D << dt * Dv, Dv;
    VectorXd d(18);
    d << dt * dt * g, dt * g;
    E << MatrixXd::Zero(8, 9), J_r;
    F_slack = MatrixXd::Zero(8, 8);
    for (int j = 0; j < 2; j++) {
      F_slack(2 + j, 2 + j) = 0.7;
      for (int s : {0, 1}) {
        F_slack(2 + j, 4 + 2 * j + s) = -1;
        F_slack(4 + 2 * j + s, 2 + j) = 1;
      }
    }
    lcs = std::make_unique<c3::LCS>(A, B, D, d, E, J_r * Dv + F_slack,
                                    J_r * dt * B_v, c_r + J_r * dt * g, 3, dt);
  }
  const double dt = 0.05;
  MatrixXd M, J_ext, J, J_r, B_v, F_slack;
  VectorXd g, c_r;
  std::unique_ptr<c3::LCS> lcs;
};

GTEST_TEST(ElasticJointsTest, ZeroStiffnessChangesNothing) {
  Case s;
  const c3::LCS out =
      WithElasticJoints(*s.lcs, s.M, VectorXd::Random(9), {0, 0});
  EXPECT_TRUE(out.A()[1].isApprox(s.lcs->A()[1], 1e-12));
  EXPECT_TRUE(out.F()[1].isApprox(s.lcs->F()[1], 1e-12));
  EXPECT_TRUE(out.c()[1].isApprox(s.lcs->c()[1], 1e-12));
}

// One step equals the implicit step solved directly, also in the force rows.
GTEST_TEST(ElasticJointsTest, MatchesDirectSolve) {
  Case s;
  const VectorXd q0 = VectorXd::Random(9), k = Eigen::Vector2d(900, 0);
  const c3::LCS out = WithElasticJoints(*s.lcs, s.M, q0, {k(0), k(1)});
  for (int trial = 0; trial < 5; trial++) {
    const VectorXd x = VectorXd::Random(18), u = VectorXd::Random(3),
                   lam = VectorXd::Random(8);
    const VectorXd q = x.head(9), v = x.tail(9);
    // M (v+ - v) = dt (M (B u + g) - J' K (J (q + dt v+ - q0)) + J_r' lam)
    const MatrixXd JKJ = s.J.transpose() * k.asDiagonal() * s.J;
    const VectorXd v_next =
        (s.M + s.dt * s.dt * JKJ)
            .lu()
            .solve(s.M * (v + s.dt * (s.B_v * u + s.g)) -
                   s.dt * JKJ * (q - q0) + s.dt * s.J_r.transpose() * lam);
    const VectorXd x_next =
        out.A()[0] * x + out.B()[0] * u + out.D()[0] * lam + out.d()[0];
    EXPECT_TRUE(x_next.tail(9).isApprox(v_next, 1e-9));
    EXPECT_TRUE(x_next.head(9).isApprox(q + s.dt * v_next, 1e-9));
    VectorXd c_r = s.c_r;
    c_r(2) = 0;  // the elastic joint has no yield force, the other keeps its own
    const VectorXd y =
        out.E()[0] * x + out.F()[0] * lam + out.H()[0] * u + out.c()[0];
    EXPECT_TRUE(
        y.isApprox(s.J_r * v_next + s.F_slack * lam + c_r, 1e-9));
  }
}

}  // namespace
}  // namespace systems
}  // namespace dairlib

int main(int argc, char** argv) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
