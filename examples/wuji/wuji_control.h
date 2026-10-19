#pragma once
#include "dairlib/lcmt_osc_output.hpp"
#include "dairlib/lcmt_timestamped_saved_traj.hpp"
#include "examples/wuji/wuji_common.h"
#include "systems/controllers/osc/joint_space_tracking_data.h"
#include "systems/controllers/osc/operational_space_control.h"

namespace dairlib::wuji {
class WujiControl {
 public:
  explicit WujiControl(const Settings& settings, bool force_tracking = false);
  void SetMode(bool c3);
  bool SetSample(const VectorXd& sample);
  bool SetTrajectory(const lcmt_timestamped_saved_traj& message);
  void SetMeasuredForces(const VectorXd& force, double time);
  VectorXd Compute(const VectorXd& q, const VectorXd& v, const VectorXd& cube,
                   double t);
  bool ready() const { return ready_; }
  bool mode_c3() const { return mode_c3_; }
  int failures() const { return failures_; }
  int rejected_plans() const { return rejected_plans_; }
  const lcmt_osc_output& debug() const { return debug_; }
  const VectorXd& reference_q() const { return q_ref_; }
  HandModel model;

 private:
  void AdvanceReference(const VectorXd& target, double dt, double joint_speed,
                        double tip_speed);
  VectorXd Interpolate(const MatrixXd& data, double t) const;
  Settings settings_;
  Plant osc_plant_{0.0};
  std::unique_ptr<Context> plant_context_, osc_context_;
  std::unique_ptr<systems::controllers::OperationalSpaceControl> osc_;
  systems::controllers::JointSpaceTrackingData* posture_{};
  std::shared_ptr<drake::solvers::BoundingBoxConstraint> accel_bounds_,
      force_bounds_;
  std::shared_ptr<drake::solvers::LinearConstraint> collision_bounds_;
  bool force_tracking_, mode_c3_{false}, mode_changed_{false},
      initialized_{false}, ready_{false}, have_sample_{false},
      awaiting_clear_{false};
  enum class Phase { kFlatten, kPlanApproach, kApproach, kTrack };
  Phase phase_{Phase::kFlatten};
  double last_time_{-1}, last_ik_time_{-1}, transition_time_{0};
  VectorXd q_ref_, v_ref_, q_goal_, last_torque_, plan_times_;
  VectorXd measured_forces_{VectorXd::Zero(15)},
      force_offset_{VectorXd::Zero(15)};
  double measured_force_time_{-1e6};
  MatrixXd sample_, plan_positions_, plan_forces_;
  std::vector<VectorXd> path_;
  int path_index_{0}, failures_{0}, rejected_plans_{0};
  lcmt_osc_output debug_{};
};
}  // namespace dairlib::wuji
