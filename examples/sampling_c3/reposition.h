#pragma once

#include <optional>
#include <Eigen/Core>

#include "examples/sampling_c3/parameter_headers/reposition_params.h"
#include "examples/sampling_c3/parameter_headers/sampling_c3_options.h"

namespace dairlib {
namespace systems {

// Measured simulation time; retransmitted targets do not restart a deadline.
class RepositionTimer {
 public:
  void Reset() { started_.reset(); }
  bool Expired(bool active, const Eigen::VectorXd& target, double time,
               double limit) {
    if (!active) {
      Reset();
      return false;
    }
    if (!started_ || time < *started_ || target_.size() != target.size() ||
        (target_ - target).norm() > 1e-4) {
      started_ = time;
      target_ = target;
    }
    return time - *started_ > limit;
  }
 private:
  std::optional<double> started_;
  Eigen::VectorXd target_;
};

// Deadline for reaching one repositioning target, started the first time the
// end effector begins descending toward it. Unlike RepositionTimer it keeps
// running when the end effector lifts back up (e.g. after a failed descent)
// and descends again; it resets only when the target moves by more than
// target_tolerance or repositioning ends (pursuing false).
class FirstDescentTimer {
 public:
  void Reset() {
    started_.reset();
    target_.resize(0);
  }
  bool Expired(bool pursuing, bool descending, const Eigen::VectorXd& target,
               double time, double limit, double target_tolerance = .005) {
    if (!pursuing) {
      Reset();
      return false;
    }
    if (target_.size() != target.size() ||
        (target_ - target).norm() > target_tolerance ||
        (started_ && time < *started_)) {
      started_.reset();
      target_ = target;
    }
    if (!started_ && descending) started_ = time;
    return started_ && time - *started_ > limit;
  }
 private:
  std::optional<double> started_;
  Eigen::VectorXd target_;
};

// Matches the PWL repositioner's final straight-line descent condition.
inline bool IsRepositionDescent(const Eigen::Vector3d& current,
                                const Eigen::Vector3d& target,
                                const SamplingC3RepositionParams& params) {
  return params.traj_type == RepositioningTrajectoryType::kPiecewiseLinear &&
         (current - target).head<2>().norm() <
             params.use_straight_line_traj_under_piecewise_linear &&
         current.z() > target.z() + 1e-6;
}

/// Public function for generating a set of repositioning knot points.  If the
/// repositioning trajectory gets to the target within a single timestep,
/// finished_reposition_flag is set to true.
Eigen::MatrixXd Reposition(const int& n_q, const int& n_x, const int& N,
                           const Eigen::VectorXd& x_lcs,
                           const Eigen::Vector3d& repos_target,
                           const double& dt, const bool& is_doing_c3,
                           bool& finished_reposition_flag,
                           const SamplingC3RepositionParams& reposition_params,
                           const SamplingC3Options& sampling_c3_options);

/// Individual repositioning functions for each type of trajectory.  Each sets
/// the knot points and finished_reposition_flag appropriately.
void RepositionStraightLine(
    Eigen::MatrixXd& knots, const int& n_q, const int& n_x, const int& N,
    const Eigen::VectorXd& x_lcs, const Eigen::Vector3d& repos_target,
    const double& dt, const bool& is_doing_c3, bool& finished_reposition_flag,
    const SamplingC3RepositionParams& reposition_params);
void RepositionSpline(Eigen::MatrixXd& knots, const int& n_q, const int& N,
                      const Eigen::VectorXd& x_lcs,
                      const Eigen::Vector3d& repos_target, const double& dt,
                      const bool& is_doing_c3, bool& finished_reposition_flag,
                      const SamplingC3RepositionParams& reposition_params,
                      const SamplingC3Options& sampling_c3_options);
void RepositionSpherical(Eigen::MatrixXd& knots, const int& n_q, const int& N,
                         const Eigen::VectorXd& x_lcs,
                         const Eigen::Vector3d& repos_target, const double& dt,
                         const bool& is_doing_c3,
                         bool& finished_reposition_flag,
                         const SamplingC3RepositionParams& reposition_params,
                         const SamplingC3Options& sampling_c3_options);
void RepositionCircular(Eigen::MatrixXd& knots, const int& n_q, const int& N,
                        const Eigen::VectorXd& x_lcs,
                        const Eigen::Vector3d& repos_target, const double& dt,
                        const bool& is_doing_c3, bool& finished_reposition_flag,
                        const SamplingC3RepositionParams& reposition_params);
void RepositionPiecewiseLinear(
    Eigen::MatrixXd& knots, const int& N, const Eigen::VectorXd& x_lcs,
    const Eigen::Vector3d& repos_target, const double& dt,
    const bool& is_doing_c3, bool& finished_reposition_flag,
    const SamplingC3RepositionParams& reposition_params);

void EnforceNoGroundPenetration(Eigen::MatrixXd& knots, double min_z);

}  // namespace systems
}  // namespace dairlib
