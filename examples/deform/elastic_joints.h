#pragma once

#include <vector>

#include <Eigen/Dense>

#include "c3/core/lcs.h"

namespace dairlib {
namespace systems {

/// T-100: turns plastic joints of a reduced model into elastic ones.
///
/// Joint j pulls its two nodes with the force -k_j (J_j (q - q0)), where J_j maps
/// velocities to the joint's elongation speed, and q0 is the configuration in which
/// the springs are at rest.  The springs are integrated implicitly (evaluated at
/// the end of the step), because k dt^2 / mass is far above the explicit limit:
///   v+ = v_plastic+ - dt M^-1 J' K (J (q - q0) + dt J v+).
/// The joint's yield force becomes 0, so its complementarity rows stay in the
/// system but carry nothing except the viscous flow force, which is the damper.
///
/// `lcs` comes from ElastoPlasticLCSFactory with Anitescu contacts and q' = v:
/// x = [q; v], lambda = [external; slack (n); slide +/- (2 n)], and each row with
/// a force has the form J_r v+ + (terms without v+).
///
/// @param M mass matrix (n_v x n_v)
/// @param q0 rest configuration
/// @param stiffness one spring constant [N/m] per joint; 0 keeps the joint plastic
c3::LCS WithElasticJoints(const c3::LCS& lcs, const Eigen::MatrixXd& M,
                          const Eigen::VectorXd& q0,
                          const std::vector<double>& stiffness);

}  // namespace systems
}  // namespace dairlib
