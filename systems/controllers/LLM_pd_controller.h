#pragma once

#include <cmath>
#include <cstdint>
#include <string>
#include <vector>

#include "systems/controllers/end_effector_tilt.h"
#include "dairlib/lcmt_sampling_c3_debug.hpp"
#include "dairlib/lcmt_saved_traj.hpp"
#include "dairlib/lcmt_timestamped_saved_traj.hpp"
#include "examples/sampling_c3/parameter_headers/sampling_c3_controller_params.h"
#include "examples/sampling_c3/reposition.h"
#include "lcm/lcm_trajectory.h"
#include "systems/framework/timestamped_vector.h"

#include "drake/multibody/plant/multibody_plant.h"
#include "drake/systems/framework/leaf_system.h"

namespace dairlib {
namespace systems {

// Uses the LLM C3 controller's repositioning behavior, then plays an LLM's
// position and velocity trajectories. "C3 mode" denotes trajectory playback.
class LLMPDController : public drake::systems::LeafSystem<double> {
 public:
  explicit LLMPDController(
      drake::multibody::MultibodyPlant<double>& plant,
      drake::systems::Context<double>* context,
      drake::multibody::MultibodyPlant<drake::AutoDiffXd>& plant_ad,
      drake::systems::Context<drake::AutoDiffXd>* context_ad,
      const std::vector<
          std::vector<drake::SortedPair<drake::geometry::GeometryId>>>&
          contact_geoms,
      SamplingC3ControllerParams controller_params, bool verbose = false);

  // As LLMC3Controller::set_reposition_ready_decides: with a connected
  // reposition_ready input, it alone decides that repositioning is complete.
  // Flange also leans away from this environment footprint (e.g. the
  // block_ramp ramp) when near it; with tilt_ee_away_from_object only.
  void set_tilt_footprint(const TiltFootprint& footprint) {
    tilt_footprint_ = footprint;
  }
  void set_reposition_ready_decides(bool enabled) {
    reposition_ready_decides_ = enabled;
  }
  void AbortReposition() const {
    llm_sample_is_valid_ = false;
    timeout_hold_ = ee_position_curr_;
    reposition_timed_out_ = true;
    descent_timer_.Reset();
  }

  // Playback needs state dimensions, not a contact/dynamics model. XYZ blocks
  // are ordered by end-effector, followed by object poses and velocities.
  LLMPDController(int num_positions, int num_velocities,
                  SamplingC3ControllerParams controller_params,
                  int num_end_effectors = 1, bool verbose = false);

  // Optional measured readiness gate for articulated-hand repositioning.
  struct JointSpaceActor {
    int num_joints;
    int num_end_effectors{1};
  };
  LLMPDController(int num_positions, int num_velocities,
                  SamplingC3ControllerParams controller_params,
                  JointSpaceActor actor, bool verbose = false);

  const drake::systems::InputPort<double>& get_input_port_reposition_ready()
      const {
    return get_input_port(reposition_ready_input_port_);
  }

  const drake::systems::InputPort<double>& get_input_port_target() const {
    return get_input_port(target_input_port_);
  }
  const drake::systems::InputPort<double>& get_input_port_final_target() const {
    return get_input_port(final_target_input_port_);
  }
  const drake::systems::InputPort<double>& get_input_port_radio() const {
    return get_input_port(radio_port_);
  }
  const drake::systems::InputPort<double>& get_input_port_lcs_state() const {
    return get_input_port(lcs_state_input_port_);
  }
  const drake::systems::InputPort<double>& get_input_port_sample() const {
    return get_input_port(sample_input_port_);
  }
  const drake::systems::InputPort<double>& get_input_port_ee_trajectory()
      const {
    return get_input_port(ee_trajectory_input_port_);
  }
  // Interpret each accepted trajectory's knots as a cubic Hermite spline (the
  // position block holds knot positions, the velocity block their slopes, as
  // in MuJoCo MPC's cubic TimeSpline) instead of first-order holds. The spline
  // is resampled every sample_dt seconds (position and its exact derivative),
  // so the OSC's linear interpolation of the published knots tracks it.
  void UseCubicSpline(double sample_dt = 0.02) {
    DRAKE_THROW_UNLESS(sample_dt > 0 && std::isfinite(sample_dt));
    spline_sample_dt_ = sample_dt;
  }
  bool uses_cubic_spline() const { return spline_sample_dt_ > 0; }
  bool llm_sample_is_valid() const { return llm_sample_is_valid_; }
  // True during trajectory playback ("C3 mode").
  bool is_doing_c3() const { return is_doing_c3_; }

  const drake::systems::OutputPort<double>&
  get_output_port_c3_traj_execute_actor() const {
    return get_output_port(c3_traj_execute_actor_port_);
  }
  const drake::systems::OutputPort<double>&
  get_output_port_repos_traj_execute_actor() const {
    return get_output_port(repos_traj_execute_actor_port_);
  }
  const drake::systems::OutputPort<double>& get_output_port_traj_execute_actor()
      const {
    return get_output_port(traj_execute_actor_port_);
  }
  const drake::systems::OutputPort<double>& get_output_port_is_c3_mode() const {
    return get_output_port(is_c3_mode_port_);
  }
  const drake::systems::OutputPort<double>& get_output_port_debug() const {
    return get_output_port(debug_lcmt_port_);
  }

 private:
  LLMPDController(int num_positions, int num_velocities,
                  SamplingC3ControllerParams controller_params,
                  int num_end_effectors, int actor_coordinates,
                  bool joint_space, bool verbose);
  const char* PositionName() const {
    return joint_space_ ? "joint_position" : "end_effector_position";
  }
  const char* VelocityName() const {
    return joint_space_ ? "joint_velocity" : "end_effector_velocity";
  }
  std::string PositionTargetName() const {
    return std::string(PositionName()) + "_target";
  }
  std::string VelocityTargetName() const {
    return std::string(VelocityName()) + "_target";
  }
  const char* InputTargetName() const {
    return joint_space_ ? "joint_torque_target" : "end_effector_force_target";
  }
  drake::systems::EventStatus ComputePlan(
      const drake::systems::Context<double>& context,
      drake::systems::DiscreteValues<double>* discrete_state) const;
  bool AcceptTrajectory(const lcmt_saved_traj& message) const;
  LcmTrajectory ResampleCubicSpline(const LcmTrajectory& knots) const;
  void UpdateRepositioningExecutionTrajectory(const Eigen::VectorXd& x,
                                              double time) const;
  void StartPlayback(double time) const;
  void IncludeEEOrientationTargetIfEnabled(LcmTrajectory* trajectory,
                                           const Eigen::Vector3d& position,
                                           const Eigen::VectorXd& times) const;
  void OutputC3TrajExecuteActor(const drake::systems::Context<double>& context,
                                lcmt_timestamped_saved_traj* output) const;
  void OutputReposTrajExecuteActor(
      const drake::systems::Context<double>& context,
      lcmt_timestamped_saved_traj* output) const;
  void OutputTrajExecuteActor(const drake::systems::Context<double>& context,
                              lcmt_timestamped_saved_traj* output) const;
  void OutputIsC3Mode(const drake::systems::Context<double>& context,
                      lcmt_timestamped_saved_traj* output) const;
  void OutputDebug(const drake::systems::Context<double>& context,
                   lcmt_sampling_c3_debug* output) const;

  drake::systems::InputPortIndex target_input_port_;
  drake::systems::InputPortIndex final_target_input_port_;
  drake::systems::InputPortIndex radio_port_;
  drake::systems::InputPortIndex lcs_state_input_port_;
  drake::systems::InputPortIndex sample_input_port_;
  drake::systems::InputPortIndex ee_trajectory_input_port_;
  drake::systems::InputPortIndex reposition_ready_input_port_;
  drake::systems::OutputPortIndex c3_traj_execute_actor_port_;
  drake::systems::OutputPortIndex repos_traj_execute_actor_port_;
  drake::systems::OutputPortIndex traj_execute_actor_port_;
  drake::systems::OutputPortIndex is_c3_mode_port_;
  drake::systems::OutputPortIndex debug_lcmt_port_;
  drake::systems::DiscreteStateIndex plan_time_index_;
  const SamplingC3ControllerParams controller_params_;
  const int n_q_;
  const int n_x_;
  const int num_end_effectors_, n_ee_;
  const bool joint_space_;
  const int N_;
  const double dt_;
  const bool verbose_;
  // Zero: first-order holds of the received knots. Positive: cubic spline
  // resampling period (seconds).
  double spline_sample_dt_ = 0.0;

  // Retransmissions carry the same metadata and do not rearm a consumed plan.
  // Give each new plan a unique metadata.datetime, even when knots are
  // identical.
  mutable std::vector<uint8_t> last_message_;
  mutable LcmTrajectory input_trajectory_;
  mutable LcmTrajectory c3_execution_lcm_traj_{{}, {}, "", "", false};
  mutable LcmTrajectory repos_execution_lcm_traj_{{}, {}, "", "", false};
  mutable Eigen::VectorXd reposition_target_;
  mutable Eigen::VectorXd ee_position_curr_;
  mutable Eigen::Vector3d object_position_curr_ = Eigen::Vector3d::Zero();
  std::optional<TiltFootprint> tilt_footprint_;
  mutable bool llm_sample_is_valid_ = false;
  mutable RepositionTimer descent_timer_;
  mutable bool reposition_timed_out_ = false;
  mutable Eigen::VectorXd timeout_hold_;
  mutable bool is_doing_c3_ = false;
  mutable double playback_end_time_ = 0.0;
  bool reposition_ready_decides_{false};
};

}  // namespace systems
}  // namespace dairlib
