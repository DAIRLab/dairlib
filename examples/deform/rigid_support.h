#pragma once

#include <vector>

#include <Eigen/Dense>

#include "c3/core/lcs.h"

namespace dairlib {
namespace systems {

/// T-109: the support nodes of the reduced model as one rigid body.
///
/// The system is a set of point masses, v = [v_0; v_1; ...] with 3 entries each and
/// q' = v.  Nodes [first, first + count) move as one rigid body; all others (the
/// EE and the ninth vertex) move freely.  Their velocities are v = S w, where w
/// holds the free velocities, the body's translation and its rotation.  No
/// complementarity variables are needed between the rigid nodes, and a contact
/// force on one of them acts on all of them through
///   M^-1  ->  S (S' M S)^-1 S'.
/// S is evaluated at q and kept over the horizon, as the LCS is linearized there.

/// The basis S (n_v x n_r).  The columns of the rotation are orthonormal; rotations
/// that move no node (all of them on one line) are left out.  Order: the free
/// nodes before the body, translation, rotation, the free nodes after it.
Eigen::MatrixXd RigidSupportBasis(const Eigen::VectorXd& q, int first,
                                  int count);

/// The LCS with v+ = S w.  `lcs` comes from ElastoPlasticLCSFactory with Anitescu
/// contacts, without joints between the rigid nodes: x = [q; v], and each row with
/// a force has the form J_r v+ + (terms without v+).
///
/// @param M mass matrix (n_v x n_v)
c3::LCS WithRigidSupport(const c3::LCS& lcs, const Eigen::MatrixXd& M,
                         const Eigen::MatrixXd& S);

/// The same dynamics in the states y = [xi; w] of size 2 n_r, where
/// x = x_bar + T y with x_bar = [q0; 0] and T = diag(S, S).
struct ReducedStateLCS {
  ReducedStateLCS(const c3::LCS& rigid_lcs, const Eigen::MatrixXd& M,
                  const Eigen::MatrixXd& S, const Eigen::VectorXd& q0);
  /// The y whose x is closest to x in the norm of the mass matrix.  Exact for the
  /// states that the rigid LCS reaches from q0.
  Eigen::VectorXd Reduce(const Eigen::VectorXd& x) const {
    return T_inverse * (x - x_bar);
  }
  Eigen::VectorXd Lift(const Eigen::VectorXd& y) const {
    return x_bar + T * y;
  }
  /// T' Q T, and the target y_des for which the costs (x - x_des)' Q (x - x_des)
  /// and (y - y_des)' T'QT (y - y_des) differ by a constant.
  Eigen::MatrixXd ReduceCost(const Eigen::MatrixXd& Q) const {
    return T.transpose() * Q * T;
  }
  Eigen::VectorXd ReduceTarget(const Eigen::MatrixXd& Q,
                               const Eigen::VectorXd& x_des) const;

  Eigen::VectorXd x_bar;
  Eigen::MatrixXd T, T_inverse;  // T_inverse * T = I
  c3::LCS lcs;
};

}  // namespace systems
}  // namespace dairlib
