#pragma once

#include "c3/core/c3_plus.h"
#include "examples/wuji/wuji_utils.h"

namespace dairlib::wuji {
// Controller model only. Never register these collision geometries in physics.
ContactGroups RegisterReducedFingerContacts(Plant*, SceneGraph*, Index hand,
                                            Index cube,
                                            const std::string& side);
void AddPlanningContactIllustrations(Plant*, Index hand,
                                     const std::string& side);
// Shared calibrated starting grasp; loads no reduced planner options.
Settings YawGraspSettings(const std::string& side);
Settings RollGraspSettings(const std::string& side);
Settings ReducedSettings(const std::string& side);
// The "shelf" yaw grasp (calibration/<side>_shelf_grasp.json, from
// calibration/fit_shelf_grasp.py): the cube carried on the middle and ring
// fingers' first links (variant "fingers": wholly on them, the thumb on its
// back face; "edge": half on the palm), the other fingertips just off its
// faces. Replaces the starting hand posture and cube position (keeping the
// cube's orientation). "designed" (the default grasp) leaves them.
void UseGrasp(const std::string& grasp, Settings* settings);
struct ShelfGrasp {
  VectorXd joint_positions;
  Eigen::Vector3d cube_center;
  template <class A>
  void Serialize(A* a) {
    a->Visit(DRAKE_NVP(joint_positions));
    a->Visit(DRAKE_NVP(cube_center));
  }
};
// calibration/<hand>_table_grasp<suffix>.json (fit_table_grasp.py): the
// palm-down table scene's posture, cube center and hand world pose.
struct TableGrasp {
  VectorXd joint_positions;
  Eigen::Vector3d cube_center, hand_xyz, hand_rpy;
  template <class A>
  void Serialize(A* a) {
    a->Visit(DRAKE_NVP(joint_positions));
    a->Visit(DRAKE_NVP(cube_center));
    a->Visit(DRAKE_NVP(hand_xyz));
    a->Visit(DRAKE_NVP(hand_rpy));
  }
};
struct ReducedGrasp {
  VectorXd joint_positions;
  template <class A>
  void Serialize(A* a) {
    a->Visit(DRAKE_NVP(joint_positions));
  }
};
struct ReducedLlmParams {
  double goal_yaw_degrees, max_subgoal_yaw_degrees, stage_duration,
      orientation_success_threshold, realtime_rate;
  template <class A>
  void Serialize(A* a) {
    a->Visit(DRAKE_NVP(goal_yaw_degrees));
    a->Visit(DRAKE_NVP(max_subgoal_yaw_degrees));
    a->Visit(DRAKE_NVP(stage_duration));
    a->Visit(DRAKE_NVP(orientation_success_threshold));
    a->Visit(DRAKE_NVP(realtime_rate));
  }
};
lcmt_timestamped_saved_traj PositionCommandTrajectory(const VectorXd& command,
                                                      double stiffness,
                                                      double time,
                                                      double duration);
// The fast position actuator belongs next to the physics/hardware. Shipping
// its stiff feedback torques through a slower LCM loop adds destabilizing
// delay.
class JointPositionActuation final : public drake::systems::LeafSystem<double> {
 public:
  explicit JointPositionActuation(const Settings&);

 private:
  drake::systems::EventStatus Update(
      const Context&, drake::systems::DiscreteValues<double>*) const;
  void Torque(const Context&, drake::systems::BasicVector<double>*) const;
  Plant plant_{0};
  mutable std::unique_ptr<Context> pc_;
  double period_, timeout_, speed_fraction_, damping_ratio_;
};
// Quasidynamic, position-actuated articulated hand. Only contact geometry and
// fast joint dynamics are reduced; the twenty hardware coordinates are kept.
struct ReducedOptions {
  double dt{.05}, stiffness{4.}, mass_scale{1.}, friction{.7};
  double palm_friction{.7};
  double command_step{.03}, orientation_weight{100000.}, position_weight{100.};
  double input_weight{1.}, contact_weight{1.}, rho_scale{1.2};
  double servo_speed_fraction{.25};
  double servo_damping_ratio{2.};
  double orientation_step{.4363323129985824};
  double contact_tolerance{.00005};
  double eta_weight{1.}, terminal_weight{1.};
  double palm_slip_projection_weight{1.};
  double slip_dual_weight{100.};
  bool input_difference_cost{false};
  bool stewart_trinkle{false};
  int contacts_per_finger{2};
  int friction_directions{4};
  bool polish{false};
  bool urdf_surface_linearization{true};
  int horizon{5}, iterations{3};
  template <class A>
  void Serialize(A* a) {
#define WUJI_REDUCED_VISIT(x) a->Visit(DRAKE_NVP(x))
    WUJI_REDUCED_VISIT(dt);
    WUJI_REDUCED_VISIT(stiffness);
    WUJI_REDUCED_VISIT(mass_scale);
    WUJI_REDUCED_VISIT(friction);
    WUJI_REDUCED_VISIT(palm_friction);
    WUJI_REDUCED_VISIT(command_step);
    WUJI_REDUCED_VISIT(orientation_weight);
    WUJI_REDUCED_VISIT(position_weight);
    WUJI_REDUCED_VISIT(input_weight);
    WUJI_REDUCED_VISIT(contact_weight);
    WUJI_REDUCED_VISIT(rho_scale);
    WUJI_REDUCED_VISIT(servo_speed_fraction);
    WUJI_REDUCED_VISIT(servo_damping_ratio);
    WUJI_REDUCED_VISIT(orientation_step);
    WUJI_REDUCED_VISIT(contact_tolerance);
    WUJI_REDUCED_VISIT(eta_weight);
    WUJI_REDUCED_VISIT(terminal_weight);
    WUJI_REDUCED_VISIT(palm_slip_projection_weight);
    WUJI_REDUCED_VISIT(slip_dual_weight);
    WUJI_REDUCED_VISIT(input_difference_cost);
    WUJI_REDUCED_VISIT(stewart_trinkle);
    WUJI_REDUCED_VISIT(contacts_per_finger);
    WUJI_REDUCED_VISIT(friction_directions);
    WUJI_REDUCED_VISIT(polish);
    WUJI_REDUCED_VISIT(urdf_surface_linearization);
    WUJI_REDUCED_VISIT(horizon);
    WUJI_REDUCED_VISIT(iterations);
#undef WUJI_REDUCED_VISIT
  }
};
// Optional snapshot of the actual C3 solve, before internal C3 scaling. x includes x0
// and the terminal state (reconstructed from the final dynamics equality).
// Position offsets use cm, lambda uses 0.1 N, and eta uses cm.
struct ReducedPlanAudit {
  VectorXd nominal, desired, input_anchor;
  MatrixXd x, u, lambda, eta, projection, dual, normal_gap_jacobian;
  MatrixXd admm_x, admm_lambda, admm_eta;
  MatrixXd generalized_forces;
  std::unique_ptr<c3::LCS> lcs;
  std::vector<std::string> contact_names;
  int joint_stops{};
  double contact_scale{1.};
  bool held{};
};
class WujiReducedModel {
 public:
  WujiReducedModel(const Settings&, ReducedOptions options = {});
  // Measured q is [hand20, cube quaternion4, cube XYZ3]. Returned commands
  // are desired hardware joint angles, never Cartesian forces or torques.
  VectorXd Plan(const VectorXd& q, const VectorXd& goal);
  VectorXd Servo(const VectorXd& q, const VectorXd& v, const VectorXd& command,
                 double servo_dt = .001);
  c3::LCS Linearize(const VectorXd& q);
  const MatrixXd& predictions() const { return predictions_; }
  const MatrixXd& commands() const { return commands_; }
  double residual() const { return residual_; }
  const VectorXd& gaps() const { return gaps_; }
  const VectorXd& forces() const { return forces_; }
  const VectorXd& lower() const { return lower_; }
  const VectorXd& upper() const { return upper_; }
  const ReducedOptions& options() const { return options_; }
  bool polished() const { return polished_; }
  bool held() const { return held_; }
  void EnableAudit() { audit_enabled_ = true; }
  const ReducedPlanAudit& audit() const { return audit_; }
  // Signed distances for the exact selected pairs used in the last solve.
  // CAD-calibrated finger pairs and controller palm-support pairs, in meters.
  VectorXd SelectedContactGaps(const VectorXd& q);

 private:
  Settings settings_;
  ReducedOptions options_;
  Plant* plant_{};
  SceneGraph* scene_graph_{};
  Index hand_, cube_;
  std::unique_ptr<drake::systems::Diagram<double>> diagram_;
  std::unique_ptr<Context> context_;
  Context* pc_{};
  std::vector<drake::SortedPair<drake::geometry::GeometryId>> pairs_;
  ContactGroups finger_pairs_;
  VectorXd lower_, upper_, efforts_, gaps_, scale_, forces_;
  MatrixXd predictions_, commands_, normal_gap_jacobian_;
  VectorXd previous_command_;
  double residual_{};
  bool polished_{};
  bool held_{};
  bool audit_enabled_{};
  ReducedPlanAudit audit_;
  std::vector<drake::SortedPair<drake::geometry::GeometryId>> audit_pairs_;
};
}  // namespace dairlib::wuji
