#pragma once

#include <array>
#include <memory>

#include "examples/sampling_c3/parameter_headers/lcm_channels.h"
#include "examples/sampling_c3/parameter_headers/osc_params.h"
#include "examples/sampling_c3/parameter_headers/sampling_c3_controller_params.h"

#include "drake/common/yaml/yaml_io.h"
#include "drake/geometry/scene_graph.h"
#include "drake/multibody/plant/multibody_plant.h"
#include "drake/systems/framework/diagram.h"

namespace dairlib::wuji {
inline constexpr int kFingers = 5, kJoints = 20;
inline constexpr double kCubeSize = 0.05, kTipRadius = 0.008;
inline const std::array<std::string, 5> kFingerNames{
    "thumb", "index_finger", "middle_finger", "ring_finger", "pinky"};
using Eigen::MatrixXd;
using Eigen::Vector3d;
using Eigen::VectorXd;
using Plant = drake::multibody::MultibodyPlant<double>;
using SceneGraph = drake::geometry::SceneGraph<double>;
using Index = drake::multibody::ModelInstanceIndex;
using Context = drake::systems::Context<double>;

template <class T>
T Load(const std::string& path) {
  drake::yaml::LoadYamlOptions options;
  options.allow_yaml_with_no_cpp = true;
  return drake::yaml::LoadYamlFile<T>(path, {}, {}, options);
}
struct Kinematics {
  Vector3d palm_center, palm_size, cube_position, mount_rpy;
  double palm_top;
  VectorXd flat_q;
  std::vector<Vector3d> workspace_lower, workspace_upper, initial_positions;
  template <class A>
  void Serialize(A* a) {
#define WUJI_VISIT(x) a->Visit(DRAKE_NVP(x))
    WUJI_VISIT(mount_rpy);
    WUJI_VISIT(palm_center);
    WUJI_VISIT(palm_size);
    WUJI_VISIT(cube_position);
    WUJI_VISIT(palm_top);
    WUJI_VISIT(flat_q);
    WUJI_VISIT(workspace_lower);
    WUJI_VISIT(workspace_upper);
    WUJI_VISIT(initial_positions);
  }
};
struct Channels : SamplingC3LcmChannels {
  std::string wuji_state_channel, wuji_input_channel, lcs_state_channel,
      reposition_ready_channel, fingertip_contact_forces_channel;
  template <class A>
  void Serialize(A* a) {
    SamplingC3LcmChannels::Serialize(a);
    WUJI_VISIT(wuji_state_channel);
    WUJI_VISIT(wuji_input_channel);
    WUJI_VISIT(lcs_state_channel);
    WUJI_VISIT(reposition_ready_channel);
    WUJI_VISIT(fingertip_contact_forces_channel);
  }
};
struct SimParams {
  std::vector<std::string> object_models;
  std::vector<VectorXd> q_init_objects;
  VectorXd q_init_wuji, q_init_wuji_left;
  double wuji_publish_rate, object_publish_rate, actuator_delay, dt,
      realtime_rate, command_timeout, standby_joint_kp, standby_joint_kd,
      standby_joint_acceleration;
  bool visualize_drake_sim, publish_efforts;
  template <class A>
  void Serialize(A* a) {
    WUJI_VISIT(object_models);
    WUJI_VISIT(q_init_objects);
    WUJI_VISIT(q_init_wuji);
    WUJI_VISIT(q_init_wuji_left);
    WUJI_VISIT(wuji_publish_rate);
    WUJI_VISIT(object_publish_rate);
    WUJI_VISIT(actuator_delay);
    WUJI_VISIT(dt);
    WUJI_VISIT(realtime_rate);
    WUJI_VISIT(command_timeout);
    WUJI_VISIT(standby_joint_kp);
    WUJI_VISIT(standby_joint_kd);
    WUJI_VISIT(standby_joint_acceleration);
    WUJI_VISIT(visualize_drake_sim);
    WUJI_VISIT(publish_efforts);
  }
};
struct OscParams : SamplingC3OSCParams {
  VectorXd JointSpaceKp, JointSpaceKd, W_posture, W_reposition;
  double joint_acceleration, joint_velocity, joint_limit_horizon,
      reference_update_period, reposition_joint_speed, reposition_tip_speed,
      flatten_tolerance, approach_joint_tolerance, settled_joint_velocity,
      target_tolerance, non_tip_clearance, collision_influence_distance,
      collision_kp, collision_kd, collision_slack_weight, force_contact_distance, force_limit,
      max_plan_age, transition_duration, force_admittance, max_force_offset,
      contact_approach_speed;
  bool force_tracking;
  template <class A>
  void Serialize(A* a) {
    SamplingC3OSCParams::Serialize(a);
    WUJI_VISIT(JointSpaceKp);
    WUJI_VISIT(JointSpaceKd);
    WUJI_VISIT(W_posture);
    WUJI_VISIT(W_reposition);
    WUJI_VISIT(joint_acceleration);
    WUJI_VISIT(joint_velocity);
    WUJI_VISIT(joint_limit_horizon);
    WUJI_VISIT(reference_update_period);
    WUJI_VISIT(reposition_joint_speed);
    WUJI_VISIT(reposition_tip_speed);
    WUJI_VISIT(flatten_tolerance);
    WUJI_VISIT(approach_joint_tolerance);
    WUJI_VISIT(settled_joint_velocity);
    WUJI_VISIT(target_tolerance);
    WUJI_VISIT(non_tip_clearance);
    WUJI_VISIT(collision_influence_distance);
    WUJI_VISIT(collision_kp);
    WUJI_VISIT(collision_kd);
    WUJI_VISIT(collision_slack_weight);
    WUJI_VISIT(force_contact_distance);
    WUJI_VISIT(force_limit);
    WUJI_VISIT(force_tracking);
    WUJI_VISIT(max_plan_age);
    WUJI_VISIT(transition_duration);
    WUJI_VISIT(force_admittance);
    WUJI_VISIT(max_force_offset);
    WUJI_VISIT(contact_approach_speed);
  }
};
#undef WUJI_VISIT
struct Settings {
  explicit Settings(const std::string& side);
  std::string hand;
  SamplingC3ControllerParams controller;
  Kinematics geometry;
  Channels channels;
  SimParams sim;
  OscParams osc;
  VectorXd initial_q, initial_cube;
};
struct MeshcatSettings {
  int meshcat_port;
  template <class A>
  void Serialize(A* a) {
    a->Visit(DRAKE_NVP(meshcat_port));
  }
};
Index AddHand(Plant* plant, SceneGraph* scene_graph, const std::string& hand,
              const std::string& model_path = "");
std::vector<drake::geometry::GeometryId> AddFixedUrdfPalm(
    Plant* plant, const Settings& settings);
VectorXd FingertipContactForces(const Plant& plant, const Context& context,
                                Index hand, const std::string& side);
class HandModel {
 public:
  explicit HandModel(const Settings& settings, bool cube = true,
                     const std::string& hand_path = "",
                     const std::string& cube_path = "");
  void SetState(const VectorXd& q, const VectorXd& v = VectorXd::Zero(20));
  void SetCube(const VectorXd& cube);
  MatrixXd Positions(const VectorXd& q);
  MatrixXd Jacobian(const VectorXd& q);
  bool Safe(const VectorXd& q, double clearance = -1);
  double TipCubeClearance(const VectorXd& q);
  std::pair<MatrixXd, VectorXd> CollisionBarriers(const VectorXd& q,
                                                  const VectorXd& v);
  bool SolveIk(const MatrixXd& target, const VectorXd& seed, VectorXd* result,
               double clearance = -1, double tolerance = .00001);
  VectorXd ReducedState(const VectorXd& q, const VectorXd& v,
                        const VectorXd& cube);
  Plant* plant{};
  SceneGraph* scene_graph{};
  Index hand_index, cube_index;
  std::unique_ptr<drake::systems::Diagram<double>> diagram;
  std::unique_ptr<Context> context;
  Context* pc{};
  std::array<const drake::multibody::Frame<double>*, 5> tips;
  VectorXd lower, upper, effort_limits, velocity_limits;

 private:
  Settings settings_;
  std::vector<std::pair<drake::geometry::GeometryId,
                        const drake::multibody::RigidBody<double>*>>
      non_tip_;
  std::vector<drake::geometry::GeometryId> palm_geometries_;
  std::array<drake::geometry::GeometryId, 5> tip_geometries_;
  drake::geometry::GeometryId cube_geometry_;
  bool with_cube_;
};
}  // namespace dairlib::wuji
