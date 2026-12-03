#pragma once

#include <optional>

#include <drake/common/yaml/yaml_io.h>

#include "examples/sampling_c3/parameter_headers/goal_params.h"
#include "examples/sampling_c3/parameter_headers/progress_params.h"
#include "examples/sampling_c3/parameter_headers/reposition_params.h"
#include "examples/sampling_c3/parameter_headers/sampling_c3_options.h"
#include "examples/sampling_c3/parameter_headers/sampling_params.h"

#include "drake/common/yaml/yaml_read_archive.h"

struct SamplingC3ControllerParams {
  std::string sampling_c3_options_file;  // C3 mode params
  std::string reposition_params_file;    // repositioning mode params
  std::string progress_params_file;      // mode switching params
  std::string sampling_params_file;      // sampling params
  std::string goal_params_file;          // goal checking/setting params

  std::string sim_params_file;  // simulation params
  std::string vis_params_file;  // visualization params
  std::string osc_params_file;  // OSC params
  std::string osqp_settings_file;
  std::string osc_qp_settings_file;
  std::string franka_driver_channels_file;
  std::string lcm_channels_hardware_file;
  std::string lcm_channels_simulation_file;

  std::vector<std::string> object_models;
  std::vector<std::string> base_names;

  double workspace_margin;
  bool include_end_effector_orientation;
  // Publish an end-effector orientation target that tilts the end effector by
  // reposition_params.max_tilt_angle so its flange points away from the
  // object (only the ball touches it). Unlike
  // include_end_effector_orientation (default tilt away from the workspace
  // walls), the LCS state keeps no end-effector orientation. The OSC must
  // have track_end_effector_orientation: true.
  std::optional<bool> tilt_ee_away_from_object;
  // [r_min, r_max]: apply that tilt only while the commanded end-effector
  // position's horizontal distance from the robot base is inside this range
  // (a rough guard against self-collision and joint limits near the arm's
  // inner and outer reach). Unset: always tilt.
  std::optional<std::vector<double>> tilt_ee_radius_limits;
  // Missing in older YAML files means disabled.
  std::optional<bool> enable_object_pose_noise;
  // Optional isotropic noise standard deviations (position in m on each of
  // x/y/z; orientation in degrees on each of roll/pitch/yaw). Unset: the
  // ObjectPoseNoise defaults (5/5/2 mm, 3 deg).
  std::optional<double> object_pose_noise_position_std;
  std::optional<double> object_pose_noise_orientation_std_deg;
  int control_loop_delay_ms;

  int num_objects;

  /// Store sub-parameter classes internally.
  SamplingC3Options sampling_c3_options;
  SamplingC3RepositionParams reposition_params;
  SamplingC3ProgressParams progress_params;
  SamplingParams sampling_params;
  SamplingC3GoalParams goal_params;

  template <typename Archive>
  void Serialize(Archive* a) {
    a->Visit(DRAKE_NVP(sampling_c3_options_file));
    a->Visit(DRAKE_NVP(reposition_params_file));
    a->Visit(DRAKE_NVP(progress_params_file));
    a->Visit(DRAKE_NVP(sampling_params_file));
    a->Visit(DRAKE_NVP(goal_params_file));
    a->Visit(DRAKE_NVP(sim_params_file));
    a->Visit(DRAKE_NVP(vis_params_file));
    a->Visit(DRAKE_NVP(osc_params_file));
    a->Visit(DRAKE_NVP(osqp_settings_file));
    a->Visit(DRAKE_NVP(osc_qp_settings_file));
    a->Visit(DRAKE_NVP(franka_driver_channels_file));
    a->Visit(DRAKE_NVP(lcm_channels_hardware_file));
    a->Visit(DRAKE_NVP(lcm_channels_simulation_file));
    a->Visit(DRAKE_NVP(include_end_effector_orientation));
    a->Visit(DRAKE_NVP(tilt_ee_away_from_object));
    a->Visit(DRAKE_NVP(tilt_ee_radius_limits));
    a->Visit(DRAKE_NVP(enable_object_pose_noise));
    a->Visit(DRAKE_NVP(object_pose_noise_position_std));
    a->Visit(DRAKE_NVP(object_pose_noise_orientation_std_deg));
    a->Visit(DRAKE_NVP(control_loop_delay_ms));

    a->Visit(DRAKE_NVP(base_names));
    a->Visit(DRAKE_NVP(object_models));

    /// Store individual parameter classes internally.
    sampling_c3_options =
        drake::yaml::LoadYamlFile<SamplingC3Options>(sampling_c3_options_file);
    reposition_params = drake::yaml::LoadYamlFile<SamplingC3RepositionParams>(
        reposition_params_file);
    progress_params = drake::yaml::LoadYamlFile<SamplingC3ProgressParams>(
        progress_params_file);
    sampling_params =
        drake::yaml::LoadYamlFile<SamplingParams>(sampling_params_file);
    goal_params =
        drake::yaml::LoadYamlFile<SamplingC3GoalParams>(goal_params_file);

    num_objects = base_names.size();
  }
};
