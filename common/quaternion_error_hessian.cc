#include "quaternion_error_hessian.h"

#include <iostream>

#include "drake/common/autodiff.h"

using Eigen::MatrixXd;
using Eigen::VectorXd;

namespace dairlib {
namespace systems {

namespace {
template <typename T>
T SquaredAngle(const Eigen::Matrix<T, 4, 1>& q, const Eigen::Vector4d& r) {
  using std::atan2;
  using std::sqrt;
  // vec(conj(r) q) and the scalar part r . q.
  const T v_x = q(0) * r(1) - q(1) * r(0) + q(2) * r(3) - q(3) * r(2);
  const T v_y = q(0) * r(2) - q(1) * r(3) - q(2) * r(0) + q(3) * r(1);
  const T v_z = q(0) * r(3) + q(1) * r(2) - q(2) * r(1) - q(3) * r(0);
  const T s = q(0) * r(0) + q(1) * r(1) + q(2) * r(2) + q(3) * r(3);
  const T angle = 2. * atan2(sqrt(v_x * v_x + v_y * v_y + v_z * v_z), s);
  return angle * angle;
}
Eigen::Vector4d ClosestRepresentative(const Eigen::VectorXd& quat,
                                      const Eigen::VectorXd& quat_desired) {
  DRAKE_DEMAND(quat.size() == 4 && quat_desired.size() == 4);
  DRAKE_DEMAND(quat.allFinite() && quat.squaredNorm() > 0);
  DRAKE_DEMAND(quat_desired.allFinite() && quat_desired.squaredNorm() > 0);
  return quat.dot(quat_desired) < 0 ? Eigen::Vector4d(-quat_desired)
                                    : Eigen::Vector4d(quat_desired);
}
}  // namespace

double squared_quaternion_angle_difference(const Eigen::VectorXd& quat,
                                           const Eigen::VectorXd& quat_desired) {
  const Eigen::Vector4d r = ClosestRepresentative(quat, quat_desired);
  return SquaredAngle<double>(Eigen::Vector4d(quat), r);
}

Eigen::VectorXd gradient_of_squared_quaternion_angle_difference(
    const Eigen::VectorXd& quat, const Eigen::VectorXd& quat_desired) {
  const Eigen::Vector4d r = ClosestRepresentative(quat, quat_desired);
  const Eigen::Vector4d q_unit = quat.normalized(), r_unit = r.normalized();
  // At zero error the angle's sqrt is not differentiable; f has a minimum
  // there, so its gradient is zero.
  if ((q_unit - r_unit).squaredNorm() < 1e-12) return Eigen::VectorXd::Zero(4);
  Eigen::Matrix<drake::AutoDiffXd, 4, 1> q;
  for (int i = 0; i < 4; ++i) q(i) = drake::AutoDiffXd(quat(i), Eigen::VectorXd::Unit(4, i));
  return SquaredAngle<drake::AutoDiffXd>(q, r).derivatives();
}

Eigen::MatrixXd hessian_of_squared_quaternion_angle_difference(
    const Eigen::VectorXd& quat, const Eigen::VectorXd& quat_desired) {
  // Check the inputs are of expected shape.
  DRAKE_DEMAND(quat.size() == 4);
  DRAKE_DEMAND(quat_desired.size() == 4);
  DRAKE_DEMAND(quat.allFinite() && quat.squaredNorm() > 0);
  DRAKE_DEMAND(quat_desired.allFinite() && quat_desired.squaredNorm() > 0);

  // q and -q describe the same rotation. Use the closest representative so
  // the cost measures the shortest rotation, including at antipodal inputs.
  const Eigen::VectorXd desired = quat.dot(quat_desired) < 0
      ? (-quat_desired).eval() : quat_desired;
  const Eigen::VectorXd q_unit = quat.normalized();
  const Eigen::VectorXd r_unit = desired.normalized();
  if ((q_unit - r_unit).squaredNorm() < 1e-8) {
    // The symbolic expression below divides by powers of sin(angle/2).
    // Its finite limit at zero error is 8 times the tangent-space projector.
    return 8.0 / quat.squaredNorm() *
        (Eigen::Matrix4d::Identity() - r_unit * r_unit.transpose());
  }

  // Extract the quaternion components.
  double q_w = quat(0);
  double q_x = quat(1);
  double q_y = quat(2);
  double q_z = quat(3);

  double r_w = desired(0);
  double r_x = desired(1);
  double r_y = desired(2);
  double r_z = desired(3);

  // Define reusable expressions.
  double exp_1 = std::atan2(
      std::sqrt(std::pow(q_w * r_x - q_x * r_w + q_y * r_z - q_z * r_y, 2) +
                std::pow(q_w * r_y - q_x * r_z - q_y * r_w + q_z * r_x, 2) +
                std::pow(q_w * r_z + q_x * r_y - q_y * r_x - q_z * r_w, 2)),
      q_w * r_w + q_x * r_x + q_y * r_y + q_z * r_z);
  double exp_2 = std::pow(q_w, 2) * std::pow(r_x, 2) +
                 std::pow(q_w, 2) * std::pow(r_y, 2) +
                 std::pow(q_w, 2) * std::pow(r_z, 2) -
                 2 * q_w * q_x * r_w * r_x - 2 * q_w * q_y * r_w * r_y -
                 2 * q_w * q_z * r_w * r_z +
                 std::pow(q_x, 2) * std::pow(r_w, 2) +
                 std::pow(q_x, 2) * std::pow(r_y, 2) +
                 std::pow(q_x, 2) * std::pow(r_z, 2) -
                 2 * q_x * q_y * r_x * r_y - 2 * q_x * q_z * r_x * r_z;
  double exp_3 =
      std::pow(q_y, 2) * std::pow(r_w, 2) +
      std::pow(q_y, 2) * std::pow(r_x, 2) +
      std::pow(q_y, 2) * std::pow(r_z, 2) - 2 * q_y * q_z * r_y * r_z +
      std::pow(q_z, 2) * std::pow(r_w, 2) +
      std::pow(q_z, 2) * std::pow(r_x, 2) + std::pow(q_z, 2) * std::pow(r_y, 2);
  double exp_4 =
      std::pow(q_w, 2) + std::pow(q_x, 2) + std::pow(q_y, 2) + std::pow(q_z, 2);
  double exp_5 = std::pow(exp_4, 2) * std::pow(exp_2 + exp_3, 2.5);
  double exp_6 = std::pow(exp_2 + exp_3, 1.5);
  double exp_7 = q_w * q_x * r_x + q_w * q_y * r_y + q_w * q_z * r_z -
                 std::pow(q_x, 2) * r_w - std::pow(q_y, 2) * r_w -
                 std::pow(q_z, 2) * r_w;
  double exp_8 = std::pow(q_w, 2) * r_y - q_w * q_y * r_w +
                 std::pow(q_x, 2) * r_y - q_x * q_y * r_x - q_y * q_z * r_z +
                 std::pow(q_z, 2) * r_y;
  double exp_9 = std::pow(q_w, 2) * r_x - q_w * q_x * r_w - q_x * q_y * r_y -
                 q_x * q_z * r_z + std::pow(q_y, 2) * r_x +
                 std::pow(q_z, 2) * r_x;
  double exp_10 = q_w * r_w * r_z + q_x * r_x * r_z + q_y * r_y * r_z -
                  q_z * std::pow(r_w, 2) - q_z * std::pow(r_x, 2) -
                  q_z * std::pow(r_y, 2);
  double exp_11 = std::pow(q_w, 2) * r_z - q_w * q_z * r_w +
                  std::pow(q_x, 2) * r_z - q_x * q_z * r_x +
                  std::pow(q_y, 2) * r_z - q_y * q_z * r_y;
  double exp_12 = q_w * r_w * r_y + q_x * r_x * r_y - q_y * std::pow(r_w, 2) -
                  q_y * std::pow(r_x, 2) - q_y * std::pow(r_z, 2) +
                  q_z * r_y * r_z;
  double exp_13 = q_w * r_w * r_x - q_x * std::pow(r_w, 2) -
                  q_x * std::pow(r_y, 2) - q_x * std::pow(r_z, 2) +
                  q_y * r_x * r_y + q_z * r_x * r_z;

  // Define the Hessian elements.
  double H_ww =
      8 *
      (-(2 * q_w * (exp_7) * (exp_2 + exp_3) -
         (q_x * r_x + q_y * r_y + q_z * r_z) * (exp_4) * (exp_2 + exp_3) +
         (exp_4) *
             (q_w * std::pow(r_x, 2) + q_w * std::pow(r_y, 2) +
              q_w * std::pow(r_z, 2) - q_x * r_w * r_x - q_y * r_w * r_y -
              q_z * r_w * r_z) *
             (exp_7)) *
           (exp_2 + exp_3) * exp_1 +
       std::pow(exp_7, 2) * (exp_6)) /
      (exp_5);
  double H_xx =
      8 *
      ((2 * q_x * (exp_9) * (exp_2 + exp_3) +
        (q_w * r_w + q_y * r_y + q_z * r_z) * (exp_4) * (exp_2 + exp_3) -
        (exp_4) * (exp_9) * (exp_13)) *
           (exp_2 + exp_3) * exp_1 +
       std::pow(exp_9, 2) * (exp_6)) /
      (exp_5);
  double H_yy =
      8 *
      ((2 * q_y * (exp_8) * (exp_2 + exp_3) +
        (q_w * r_w + q_x * r_x + q_z * r_z) * (exp_4) * (exp_2 + exp_3) -
        (exp_4) * (exp_8) * (exp_12)) *
           (exp_2 + exp_3) * exp_1 +
       std::pow(exp_8, 2) * (exp_6)) /
      (exp_5);
  double H_zz =
      8 *
      ((2 * q_z * (exp_11) * (exp_2 + exp_3) +
        (q_w * r_w + q_x * r_x + q_y * r_y) * (exp_4) * (exp_2 + exp_3) -
        (exp_4) * (exp_11) * ((exp_10))) *
           (exp_2 + exp_3) * exp_1 +
       std::pow(exp_11, 2) * (exp_6)) /
      (exp_5);
  double H_wx = 8 *
                ((-2 * q_x * (exp_7) * (exp_2 + exp_3) +
                  (q_w * r_x - 2 * q_x * r_w) * (exp_4) * (exp_2 + exp_3) +
                  (exp_4) * (exp_7) * (exp_13)) *
                     (exp_2 + exp_3) * exp_1 -
                 (exp_9) * (exp_7) * (exp_6)) /
                (exp_5);
  double H_wy = 8 *
                ((-2 * q_y * (exp_7) * (exp_2 + exp_3) +
                  (q_w * r_y - 2 * q_y * r_w) * (exp_4) * (exp_2 + exp_3) +
                  (exp_4) * (exp_7) * (exp_12)) *
                     (exp_2 + exp_3) * exp_1 -
                 (exp_8) * (exp_7) * (exp_6)) /
                (exp_5);
  double H_wz = 8 *
                ((-2 * q_z * (exp_7) * (exp_2 + exp_3) +
                  (q_w * r_z - 2 * q_z * r_w) * (exp_4) * (exp_2 + exp_3) +
                  (exp_4) * (exp_7) * ((exp_10))) *
                     (exp_2 + exp_3) * exp_1 -
                 (exp_11) * (exp_7) * (exp_6)) /
                (exp_5);
  double H_xy = 8 *
                ((2 * q_y * (exp_9) * (exp_2 + exp_3) +
                  (q_x * r_y - 2 * q_y * r_x) * (exp_4) * (exp_2 + exp_3) -
                  (exp_4) * (exp_9) * (exp_12)) *
                     (exp_2 + exp_3) * exp_1 +
                 (exp_9) * (exp_8) * (exp_6)) /
                (exp_5);
  double H_xz = 8 *
                ((2 * q_z * (exp_9) * (exp_2 + exp_3) +
                  (q_x * r_z - 2 * q_z * r_x) * (exp_4) * (exp_2 + exp_3) -
                  (exp_4) * (exp_9) * ((exp_10))) *
                     (exp_2 + exp_3) * exp_1 +
                 (exp_9) * (exp_11) * (exp_6)) /
                (exp_5);
  double H_yz = 8 *
                ((2 * q_z * (exp_8) * (exp_2 + exp_3) +
                  (q_y * r_z - 2 * q_z * r_y) * (exp_4) * (exp_2 + exp_3) -
                  (exp_4) * (exp_8) * ((exp_10))) *
                     (exp_2 + exp_3) * exp_1 +
                 (exp_8) * (exp_11) * (exp_6)) /
                (exp_5);

  // Define the Hessian.
  Eigen::MatrixXd hessian = Eigen::MatrixXd::Zero(4, 4);
  hessian.col(0) << H_ww, H_wx, H_wy, H_wz;
  hessian.col(1) << H_wx, H_xx, H_xy, H_xz;
  hessian.col(2) << H_wy, H_xy, H_yy, H_yz;
  hessian.col(3) << H_wz, H_xz, H_yz, H_zz;

  return hessian;
}

}  // namespace systems
}  // namespace dairlib
