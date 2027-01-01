#include "examples/deform/rigid_support.h"

#include <gtest/gtest.h>

namespace dairlib {
namespace systems {
namespace {

using Eigen::MatrixXd;
using Eigen::Vector3d;
using Eigen::VectorXd;

constexpr int kNodes = 10, kV = 30;  // EE, 8 support nodes, ninth vertex

// Force rows J_r v+ + F_slack lam + c_r, as in ElastoPlasticLCSFactory: three
// contacts of two rows, then one joint's slack row and its two slide rows.
struct Case {
  Case() {
    std::srand(2);
    q = 0.05 * VectorXd::Random(kV);
    VectorXd m(kV);
    for (int i = 0; i < kNodes; i++) m.segment<3>(3 * i).setConstant(0.01 + 0.003 * i);
    M = m.asDiagonal();
    J_r = MatrixXd::Random(9, kV);
    J_r.row(6).setZero();
    J_r.row(8) = -J_r.row(7);
    F_slack = MatrixXd::Zero(9, 9);
    F_slack(6, 6) = 0.7;
    F_slack(6, 7) = F_slack(6, 8) = -1;
    F_slack(7, 6) = F_slack(8, 6) = 1;
    B_v = MatrixXd::Random(kV, 3);
    g = VectorXd::Random(kV);
    c_r = VectorXd::Random(9);
    const MatrixXd Dv = dt * M.inverse() * J_r.transpose();
    MatrixXd A = MatrixXd::Identity(2 * kV, 2 * kV), B(2 * kV, 3), D(2 * kV, 9),
             E(9, 2 * kV);
    A.topRightCorner(kV, kV) = dt * MatrixXd::Identity(kV, kV);
    B << dt * dt * B_v, dt * B_v;
    D << dt * Dv, Dv;
    VectorXd d(2 * kV);
    d << dt * dt * g, dt * g;
    E_q = MatrixXd::Random(9, kV);
    E << E_q, J_r;
    lcs = std::make_unique<c3::LCS>(A, B, D, d, E, J_r * Dv + F_slack,
                                    J_r * dt * B_v, c_r + J_r * dt * g, 4, dt);
  }
  const double dt = 0.05;
  VectorXd q, g, c_r;
  MatrixXd M, J_r, B_v, F_slack, E_q;
  std::unique_ptr<c3::LCS> lcs;
};

GTEST_TEST(RigidSupportTest, BasisHoldsRigidMotions) {
  Case s;
  const MatrixXd S = RigidSupportBasis(s.q, 1, 8);
  ASSERT_EQ(S.cols(), 12);
  const Vector3d omega(0.3, -1, 2), v0(0.1, 0.2, -0.4);
  VectorXd v = VectorXd::Random(kV);
  for (int i = 1; i <= 8; i++) {
    v.segment<3>(3 * i) = v0 + omega.cross(Vector3d(s.q.segment<3>(3 * i)));
  }
  const VectorXd w = S.colPivHouseholderQr().solve(v);
  EXPECT_LT((S * w - v).norm(), 1e-12);
  // Lengths between rigid nodes do not change to first order.
  const VectorXd any = S * VectorXd::Random(12);
  for (int i = 1; i <= 8; i++) {
    for (int j = 1; j < i; j++) {
      EXPECT_NEAR((s.q.segment<3>(3 * i) - s.q.segment<3>(3 * j))
                      .dot(any.segment<3>(3 * i) - any.segment<3>(3 * j)),
                  0, 1e-14);
    }
  }
}

GTEST_TEST(RigidSupportTest, NodesOnALine) {
  VectorXd q = VectorXd::Zero(kV);
  for (int i = 1; i <= 8; i++) q(3 * i) = 0.01 * i;
  EXPECT_EQ(RigidSupportBasis(q, 1, 8).cols(), 11);
}

// One step equals the constrained step: M (v+ - v_free) = G' mu, G v+ = 0, with
// one row of G per pair of rigid nodes.
GTEST_TEST(RigidSupportTest, MatchesConstrainedStep) {
  Case s;
  const MatrixXd S = RigidSupportBasis(s.q, 1, 8);
  const c3::LCS out = WithRigidSupport(*s.lcs, s.M, S);
  MatrixXd G = MatrixXd::Zero(28, kV);
  int row = 0;
  for (int i = 1; i <= 8; i++) {
    for (int j = 1; j < i; j++, row++) {
      const Vector3d e = (s.q.segment<3>(3 * i) - s.q.segment<3>(3 * j)).normalized();
      G.block<1, 3>(row, 3 * i) = e.transpose();
      G.block<1, 3>(row, 3 * j) = -e.transpose();
    }
  }
  MatrixXd kkt = MatrixXd::Zero(kV + 28, kV + 28);
  kkt.topLeftCorner(kV, kV) = s.M;
  kkt.topRightCorner(kV, 28) = -G.transpose();
  kkt.bottomLeftCorner(28, kV) = G;
  const auto solver = kkt.completeOrthogonalDecomposition();
  for (int trial = 0; trial < 5; trial++) {
    const VectorXd x = VectorXd::Random(2 * kV), u = VectorXd::Random(3),
                   lam = VectorXd::Random(9);
    VectorXd rhs = VectorXd::Zero(kV + 28);
    rhs.head(kV) = s.M * (x.tail(kV) + s.dt * (s.B_v * u + s.g)) +
                   s.dt * s.J_r.transpose() * lam;
    const VectorXd v_next = solver.solve(rhs).head(kV);
    const VectorXd x_next =
        out.A()[0] * x + out.B()[0] * u + out.D()[0] * lam + out.d()[0];
    EXPECT_TRUE(x_next.tail(kV).isApprox(v_next, 1e-8));
    EXPECT_TRUE(x_next.head(kV).isApprox(x.head(kV) + s.dt * v_next, 1e-8));
    const VectorXd y =
        out.E()[0] * x + out.F()[0] * lam + out.H()[0] * u + out.c()[0];
    EXPECT_TRUE(y.isApprox(
        s.E_q * x.head(kV) + s.J_r * v_next + s.F_slack * lam + s.c_r, 1e-8));
  }
}

// The reduced states reproduce the trajectory, the force rows and the cost.
GTEST_TEST(RigidSupportTest, ReducedStatesAreExact) {
  Case s;
  const MatrixXd S = RigidSupportBasis(s.q, 1, 8);
  const c3::LCS rigid = WithRigidSupport(*s.lcs, s.M, S);
  const ReducedStateLCS reduced(rigid, s.M, S, s.q);
  ASSERT_EQ(reduced.lcs.num_states(), 24);
  VectorXd x(2 * kV);
  x << s.q, S * VectorXd::Random(12);
  VectorXd y = reduced.Reduce(x);
  MatrixXd Q = VectorXd(VectorXd::Random(2 * kV).cwiseAbs()).asDiagonal();
  const VectorXd x_des = VectorXd::Random(2 * kV);
  const MatrixXd Q_y = reduced.ReduceCost(Q);
  const VectorXd y_des = reduced.ReduceTarget(Q, x_des);
  double difference = 0;
  for (int k = 0; k < 4; k++) {
    EXPECT_TRUE(reduced.Lift(y).isApprox(x, 1e-9));
    const double cost = (x - x_des).dot(Q * (x - x_des)) -
                        (y - y_des).dot(Q_y * (y - y_des));
    if (k > 0) {
      EXPECT_NEAR(cost, difference, 1e-9);
    }
    difference = cost;
    const VectorXd u = VectorXd::Random(3), lam = VectorXd::Random(9);
    const c3::LCS& r = reduced.lcs;
    EXPECT_TRUE((r.E()[k] * y + r.F()[k] * lam + r.H()[k] * u + r.c()[k])
                    .isApprox(rigid.E()[k] * x + rigid.F()[k] * lam +
                                  rigid.H()[k] * u + rigid.c()[k],
                              1e-9));
    x = (rigid.A()[k] * x + rigid.B()[k] * u + rigid.D()[k] * lam + rigid.d()[k]).eval();
    y = (r.A()[k] * y + r.B()[k] * u + r.D()[k] * lam + r.d()[k]).eval();
  }
}

}  // namespace
}  // namespace systems
}  // namespace dairlib

int main(int argc, char** argv) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
