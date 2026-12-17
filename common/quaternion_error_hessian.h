#include <Eigen/Core>
#include <Eigen/Dense>

#include "drake/common/drake_assert.h"

using Eigen::MatrixXd;
using Eigen::VectorXd;

namespace dairlib {
namespace systems {

// f(q) = angle(q, q_desired)^2, the squared angle (rad) of the shortest
// rotation between the (not necessarily unit) quaternions q and q_desired:
// angle = 2 atan2(|vec(conj(r) q)|, r . q), with r the representative of
// q_desired closest to q.
double squared_quaternion_angle_difference(const Eigen::VectorXd& quat,
                                           const Eigen::VectorXd& quat_desired);

// Its gradient with respect to quat.
Eigen::VectorXd gradient_of_squared_quaternion_angle_difference(
    const Eigen::VectorXd& quat, const Eigen::VectorXd& quat_desired);

// Its Hessian with respect to quat.
Eigen::MatrixXd hessian_of_squared_quaternion_angle_difference(
    const Eigen::VectorXd& quat, const Eigen::VectorXd& quat_desired);

}  // namespace systems
}  // namespace dairlib
