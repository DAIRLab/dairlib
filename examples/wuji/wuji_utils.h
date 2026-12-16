#pragma once

#include <limits>
#include <array>
#include <chrono>
#include <deque>
#include <memory>

#include <optional>

#include "dairlib/lcmt_c3_inspection.hpp"
#include "dairlib/lcmt_c3_state.hpp"
#include "dairlib/lcmt_osc_output.hpp"
#include "dairlib/lcmt_robot_input.hpp"
#include "dairlib/lcmt_sampling_c3_debug.hpp"
#include "dairlib/lcmt_timestamped_saved_traj.hpp"
#include "examples/sampling_c3/parameter_headers/lcm_channels.h"
#include "examples/sampling_c3/parameter_headers/osc_params.h"
#include "examples/sampling_c3/parameter_headers/sampling_c3_controller_params.h"
#include "systems/controllers/LLM_c3_controller.h"
#include "systems/controllers/LLM_pd_controller.h"
#include "systems/controllers/osc/joint_space_tracking_data.h"
#include "systems/controllers/osc/operational_space_control.h"
#include "systems/framework/output_vector.h"
#include "systems/framework/state_vector.h"
#include "systems/framework/timestamped_vector.h"

#include "drake/common/trajectories/trajectory.h"
#include "drake/common/yaml/yaml_io.h"
#include "drake/geometry/scene_graph.h"
#include "drake/multibody/plant/contact_results.h"
#include "drake/multibody/plant/multibody_plant.h"
#include "drake/systems/framework/diagram.h"
#include "drake/systems/framework/leaf_system.h"

namespace dairlib::wuji {
inline constexpr int kFingers = 5, kJoints = 20;
inline constexpr double kCubeSize = 0.04, kTipRadius = 0.008;
inline const std::array<std::string, 5> kFingerNames{
    "thumb", "index_finger", "middle_finger", "ring_finger", "pinky"};
// The finger (0..4, kFingerNames order) a hand link belongs to, or -1 for
// the palm (mount, wrist and the glove's palm pads). Links are named
// <s>_<finger>_*; the glove URDF's knuckle covers on the index/middle/ring
// proximal links are <s>_<index|middle|ring>_palm_cover.
inline int FingerOfLink(const std::string& name, const std::string& side) {
  const std::string s = side.substr(0, 1) + "_";
  for (int f = 0; f < 5; ++f) {
    const std::string finger = s + kFingerNames[f] + "_";
    const std::string knuckle =
        s + kFingerNames[f].substr(0, kFingerNames[f].find('_')) + "_palm_cover";
    if (name.rfind(finger, 0) == 0 || (f > 0 && f < 4 && name == knuckle)) return f;
  }
  return -1;
}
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
  std::vector<Eigen::Vector2d> palm_support_polygon;
  template <class A>
  void Serialize(A* a) {
#define WUJI_VISIT(x) a->Visit(DRAKE_NVP(x))
    WUJI_VISIT(mount_rpy);
    WUJI_VISIT(palm_center);
    WUJI_VISIT(palm_size);
    WUJI_VISIT(cube_position);
    WUJI_VISIT(palm_top);
    WUJI_VISIT(palm_support_polygon);
    WUJI_VISIT(flat_q);
    WUJI_VISIT(workspace_lower);
    WUJI_VISIT(workspace_upper);
    WUJI_VISIT(initial_positions);
  }
};
struct Channels : SamplingC3LcmChannels {
  std::string wuji_state_channel, wuji_input_channel, lcs_state_channel,
      reposition_ready_channel, finger_contact_forces_channel,
      osc_status_channel, joint_contact_torques_channel;
  template <class A>
  void Serialize(A* a) {
    SamplingC3LcmChannels::Serialize(a);
    WUJI_VISIT(wuji_state_channel);
    WUJI_VISIT(wuji_input_channel);
    WUJI_VISIT(lcs_state_channel);
    WUJI_VISIT(reposition_ready_channel);
    WUJI_VISIT(finger_contact_forces_channel);
    WUJI_VISIT(osc_status_channel);
    WUJI_VISIT(joint_contact_torques_channel);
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
// parameters/osc_params.yaml: the fields the Wuji controllers read (the
// YAML's Python-only keys are skipped).
struct OscParams {
  double controller_frequency;
  bool publish_debug_info;
  // wuji_osc_controller (joint OSC QP; --joint_pd: joint PD executor).
  VectorXd JointSpaceKp, JointSpaceKd, W_posture, W_reposition;
  VectorXd joint_pd_kp, joint_pd_kd;
  double joint_pd_damping_limit, joint_pd_reference_speed;
  // Optional (in-hand tasks): while no C3 plan is tracked (start, hold,
  // reposition), servo the reference with this implicit joint stiffness
  // (N m/rad, ImplicitJointServo) so a posture can squeeze a held object.
  std::optional<VectorXd> hold_joint_stiffness;
  // Optional, with hold_joint_stiffness: that servo's damping ratio on each
  // joint's own inertia (default 1). A finger carrying the object moves much
  // more inertia than its own, so critical damping of the bare joint rings.
  std::optional<double> hold_damping_ratio;
  // Optional, with hold_joint_stiffness: while holding, each fingertip
  // (distal link) within hold_grasp_distance (m) of the object pushes into it
  // along its surface normal (feedforward J^T f): about hold_grasp_force (N;
  // 0 allowed; scaled per finger so the squeezes cancel), plus, for the
  // fingertips under the object (normal more than 0.5 down), an equal share of
  // its weight carried by normal force. The force, not a deflection of the
  // soft simulated contact, holds the object.
  std::optional<double> hold_grasp_force, hold_grasp_distance;
  double joint_acceleration, joint_velocity, joint_limit_horizon,
      reposition_joint_speed, flatten_tolerance, settled_joint_velocity,
      non_tip_clearance, max_plan_age, contact_torque_compensation;
  bool force_tracking;
  // wuji_fingertip_osc_controller: tip acceleration bound and the last-joint
  // (curl) task.
  double end_effector_acceleration, w_elbow, elbow_kp, elbow_kd;
  // OSC QP costs (both OSCs), as OSCGains: acceleration w_accel W_accel,
  // input w_input W_input_reg, input smoothing w_input_reg W_input_reg.
  double w_input, w_input_reg, w_accel;
  std::vector<double> W_accel, W_input_reg;
  // Fingertip OSC tip task (EndEffectorW/Kp/Kd) and the force tracking weight
  // (LambdaEndEffectorW, both OSCs): row-major 3x3.
  std::vector<double> EndEffectorW, EndEffectorKp, EndEffectorKd,
      LambdaEndEffectorW;
  // Derived in Serialize, as in OSCGains / SamplingC3OSCParams.
  MatrixXd W_acceleration, W_input_regularization,
      W_input_smoothing_regularization, W_end_effector, K_p_end_effector,
      K_d_end_effector, W_ee_lambda;
  template <class A>
  void Serialize(A* a) {
    WUJI_VISIT(controller_frequency);
    WUJI_VISIT(publish_debug_info);
    WUJI_VISIT(JointSpaceKp);
    WUJI_VISIT(JointSpaceKd);
    WUJI_VISIT(W_posture);
    WUJI_VISIT(W_reposition);
    WUJI_VISIT(joint_pd_kp);
    WUJI_VISIT(joint_pd_kd);
    WUJI_VISIT(joint_pd_damping_limit);
    WUJI_VISIT(joint_pd_reference_speed);
    WUJI_VISIT(hold_joint_stiffness);
    WUJI_VISIT(hold_damping_ratio);
    WUJI_VISIT(hold_grasp_force);
    WUJI_VISIT(hold_grasp_distance);
    WUJI_VISIT(joint_acceleration);
    WUJI_VISIT(joint_velocity);
    WUJI_VISIT(joint_limit_horizon);
    WUJI_VISIT(reposition_joint_speed);
    WUJI_VISIT(flatten_tolerance);
    WUJI_VISIT(settled_joint_velocity);
    WUJI_VISIT(non_tip_clearance);
    WUJI_VISIT(force_tracking);
    WUJI_VISIT(max_plan_age);
    WUJI_VISIT(contact_torque_compensation);
    WUJI_VISIT(end_effector_acceleration);
    WUJI_VISIT(w_elbow);
    WUJI_VISIT(elbow_kp);
    WUJI_VISIT(elbow_kd);
    WUJI_VISIT(w_input);
    WUJI_VISIT(w_input_reg);
    WUJI_VISIT(w_accel);
    WUJI_VISIT(W_accel);
    WUJI_VISIT(W_input_reg);
    WUJI_VISIT(EndEffectorW);
    WUJI_VISIT(EndEffectorKp);
    WUJI_VISIT(EndEffectorKd);
    WUJI_VISIT(LambdaEndEffectorW);
    const auto diagonal = [](const std::vector<double>& values) {
      return Eigen::Map<const VectorXd>(values.data(), values.size()).asDiagonal();
    };
    const auto matrix3 = [](const std::vector<double>& values) {
      DRAKE_THROW_UNLESS(values.size() == 9);
      return MatrixXd(Eigen::Map<const Eigen::Matrix<double, 3, 3, Eigen::RowMajor>>(
          values.data()));
    };
    W_acceleration = w_accel * MatrixXd(diagonal(W_accel));
    W_input_regularization = w_input * MatrixXd(diagonal(W_input_reg));
    W_input_smoothing_regularization = w_input_reg * MatrixXd(diagonal(W_input_reg));
    W_end_effector = matrix3(EndEffectorW);
    K_p_end_effector = matrix3(EndEffectorKp);
    K_d_end_effector = matrix3(EndEffectorKd);
    W_ee_lambda = matrix3(LambdaEndEffectorW);
  }
};
#undef WUJI_VISIT
struct Settings {
  // parameter_root: the folder holding sampling_c3_controller_params.yaml
  // (a task's parameters/, wuji_task.h).
  explicit Settings(const std::string& side,
                    const std::string& parameter_root = "examples/wuji/parameters/");
  std::string hand;
  SamplingC3ControllerParams controller;
  Kinematics geometry;
  Channels channels;
  SimParams sim;
  OscParams osc;
  VectorXd initial_q, initial_cube;
  std::string reduced_c3_options_file, reduced_llm_params_file;
  // LCS palm: "box" (one enclosing box), "boxes" (<hand>_palm_boxes.json,
  // tiles of the true wrist mesh top surface), or "urdf" (that surface as a
  // non-convex mesh, <hand>_palm_surface.obj). Both from fit_palm.py.
  std::string lcs_palm = "box";
  // Vertical shift (m, + up) of the LCS palm geometry: the simulator's
  // compliant cube rests a few mm into the rigid palm.
  double lcs_palm_offset = 0;
  // LCS cube contact spheres: the eight corners, plus (true) the twelve
  // edge midpoints, which touch a cupped palm where corners cannot.
  bool lcs_cube_edge_spheres = false;
  // LCS cube/palm pairs: "spheres" (the cube's corner, and with
  // lcs_cube_edge_spheres edge, spheres against each palm geometry) or "mesh"
  // (the cube's own collision mesh against each palm geometry).
  std::string lcs_cube_palm = "spheres";
  // C3 keeps the cube center within this (m) of the palm centerline, world
  // x = 0 (CubeCenterlineConstraint); negative: no constraint.
  double cube_max_dx = -1;
  // C3 keeps the object from going into the palm (PalmDepthConstraint): its
  // center at least the object's smallest resting depth from the palm
  // surface, less this (m) of allowed sink; negative: no constraint.
  double palm_max_penetration = -1;
  // The table scene (UseGrasp("table...")): the hand palm down above a table
  // whose top is world z = 0 (SetHandWorldPose); C3's environment contacts
  // are the cube's corners against the table (lcs_palm "table").
  bool table = false;
  // The manipulated object's kind: "cube", "jack" or "rod" (UseTask in
  // wuji_task.h; its model's body is always named "cube"). Jack and rod use
  // their own LCS environment spheres (ObjectContactSpheres).
  std::string object = "cube";
  // The task folder (e.g. "jack/palm_up"; UseTask), empty for the legacy
  // examples/wuji/parameters/ setups.
  std::string task;
  // >= 0: the palm group resolves its contacts spread out (LLMC3Controller::
  // set_spread_contact_groups): when more environment spheres than its count
  // lie within this signed distance (m) of the palm, the chosen ones are as
  // far apart as possible. < 0: the closest ones (one per sphere).
  double palm_contact_spread_distance = -1;
  // LCS only, lcs_palm "tiles": >= 0, the palm tiles whose centroid lies
  // within this inset (m) of the palm's +-x edges are dropped and replaced by
  // two slabs whose top faces start at the inset line at the local palm
  // height and slope down and outward at palm_skirt_angle_deg. Near the edge
  // C3's linearized support then tilts outward, so its model sees the object
  // slide off before it reaches the real edge (a skirt can only push the
  // object off the palm, never hold it on). < 0: off.
  double palm_skirt_inset = -1;
  double palm_skirt_angle_deg = 45;
  double palm_skirt_length = .03;
};
// Jack (urdf/jack/make_jack.py): capsule radius and the distance from the
// center to each capsule end's sphere center (body x, y and z arms).
inline constexpr double kJackRadius = .0071428571428571, kJackHalfLength = .0178571428571429;
// Rod (urdf/rod/make_rod.py): half extents (long axis = body x), fillet
// radius, and the palm-up LCS section length (ObjectContactSpheres).
inline const Vector3d kRodHalf(.105, .01, .01);
inline constexpr double kRodFilletRadius = .003, kRodSectionLength = .03;
// The object's model path per kind (sim and LCS use the same model).
std::string ObjectModelPath(const std::string& object);
// Signed distance (m) from a point in the object's body frame to the
// object's surface (negative inside): the filleted cube, the jack's capsule
// union, or the filleted rod.
double ObjectSignedDistance(const std::string& object, const Vector3d& p_object);
// The LCS environment (palm / table) contact spheres in the object's body
// frame, (center, radius): jack, its six capsule-end spheres; rod palm down
// (palm_up false), its eight corner (fillet) spheres; rod palm up, the
// corners of its 3 cm sections (10 cross sections x 4 = 40 spheres). Empty for
// the cube (AddLcsPalmContacts' own corner/edge spheres).
std::vector<std::pair<Vector3d, double>> ObjectContactSpheres(
    const std::string& object, bool palm_up);
// The table scene's table top: a box whose top face is world z = 0.
inline const Vector3d kTableSize(.4, .4, .05);
// The hand's world pose, applied before its calibrated mount in AddHand:
// identity for the palm-up scenes; the table scene sets it (UseGrasp) before
// any plant is built. Process-wide.
void SetHandWorldPose(const drake::math::RigidTransformd& X_WH);
const drake::math::RigidTransformd& HandWorldPose();
struct MeshcatSettings {
  int meshcat_port;
  template <class A>
  void Serialize(A* a) {
    a->Visit(DRAKE_NVP(meshcat_port));
  }
};
struct FingerContactSphere {
  int finger;
  std::string body;
  Vector3d center;
  double radius;
  bool fingertip;
  template <class A>
  void Serialize(A* a) {
    a->Visit(DRAKE_NVP(finger));
    a->Visit(DRAKE_NVP(body));
    a->Visit(DRAKE_NVP(center));
    a->Visit(DRAKE_NVP(radius));
    a->Visit(DRAKE_NVP(fingertip));
  }
};
struct FingerContactFits {
  std::vector<FingerContactSphere> spheres;
  template <class A>
  void Serialize(A* a) { a->Visit(DRAKE_NVP(spheres)); }
};
std::vector<FingerContactSphere> FittedFingerContacts(const std::string& side);
// With model_contact_patches, replace finger collision meshes by the shared
// CAD-inscribed spheres. Visuals, inertia, joints, and the palm are retained.
Index AddHand(Plant* plant, SceneGraph* scene_graph, const std::string& hand,
              const std::string& model_path = "", bool model_contact_patches = false);
// The gloved hand (urdf/<hand>_glove.urdf, helpers/make_glove_urdf.py:
// Wuji's Hand 2.1 glove cover pieces welded to their links). Set once per
// process (each binary's --glove_covers); HandModelPath(hand) is then the
// glove URDF for the models that must match the simulated hand (the sim, the
// OSC's dynamics, the joint repositioner's geometry, the visualizer), else ""
// (AddHand's bare default). The C3 planning model keeps its own contacts.
void SetGloveCovers(bool glove);
// The glove's compliant contact pieces per body (make_glove_urdf.py,
// meshes/<hand>/cover/compliant/compliant.json): mesh paths in the body frame
// and each piece's depth.
struct GloveContactPiece {
  std::string mesh;
  double depth{};
  template <class A>
  void Serialize(A* a) {
    a->Visit(DRAKE_NVP(mesh));
    a->Visit(DRAKE_NVP(depth));
  }
};
struct GloveContactPieces {
  int palm_hulls{};
  int cover_hulls{};
  std::vector<std::string> covers;
  std::map<std::string, std::vector<GloveContactPiece>> bodies;
  template <class A>
  void Serialize(A* a) {
    a->Visit(DRAKE_NVP(palm_hulls));
    a->Visit(DRAKE_NVP(cover_hulls));
    a->Visit(DRAKE_NVP(covers));
    a->Visit(DRAKE_NVP(bodies));
  }
};
bool GloveCovers();
std::string HandModelPath(const std::string& hand);
// A glove cover link (<link>_cover): it has no finger of its own when it is a
// palm pad (FingerOfLink < 0).
inline bool IsCoverLink(const std::string& name) {
  return name.size() > 6 && name.compare(name.size() - 6, 6, "_cover") == 0;
}
std::vector<drake::geometry::GeometryId> AddFixedUrdfPalm(
    Plant* plant, const Settings& settings);
using ContactPairs =
    std::vector<drake::SortedPair<drake::geometry::GeometryId>>;
using ContactGroups = std::vector<ContactPairs>;
inline constexpr int kPalmContacts = 8;
// The cube's edge and corner fillet radius (urdf/cube/make_filleted_cube.py's
// FILLET_RADIUS; keep them equal). The LCS palm-contact spheres are the
// fillet spheres: centered kCubeFilletRadius inside each face.
inline constexpr double kCubeFilletRadius = .005;
inline constexpr double kCubeCornerRadius = kCubeFilletRadius;
// The filleted cube's convex mesh (cube.sdf's collision geometry).
inline constexpr char kCubeMeshPath[] = "examples/wuji/urdf/cube/cube_filleted_convex.obj";
struct PalmBox {
  Vector3d center, size, rpy;
  template <class A>
  void Serialize(A* a) {
    a->Visit(DRAKE_NVP(center));
    a->Visit(DRAKE_NVP(size));
    a->Visit(DRAKE_NVP(rpy));
  }
};
struct PalmBoxes {
  std::vector<PalmBox> boxes;
  template <class A>
  void Serialize(A* a) {
    a->Visit(DRAKE_NVP(boxes));
  }
};
// The manipulated object: a cube (half = half edge) or a sphere (half =
// radius), read from settings.controller.object_models[0].
struct ObjectShape {
  bool sphere = false;
  double half = kCubeSize / 2;
};
ObjectShape LoadObjectShape(const Settings& settings);
// Figure mode's state edits. The visualizer (--figure_mode) asks the paused
// sim to turn the cube on kSimEditRequestChannel (lcmt_c3_state, state =
// [yaw degrees about the world z axis, from the cube's pose when paused]);
// the sim moves the fingers clear of it. A pose request (any time, running or
// paused; the visualizer's --cube_pose_edit) has state_names cube_x, cube_y,
// cube_roll_degrees, cube_pitch_degrees, cube_yaw_degrees: world x, y (m) and
// the start orientation turned about the world axes; the sim locks the height
// to rest on the palm. The sim reports on kSimEditChannel
// (utime = sim time of the latest edit; state = [edit count, paused, yaw
// degrees]) after each edit and at 20 Hz while running. The OSC and C3
// controllers restart from the measured state when the count changes.
inline constexpr char kSimEditRequestChannel[] = "WUJI_SIM_EDIT_REQUEST";
inline constexpr char kSimEditChannel[] = "WUJI_SIM_EDIT";
inline constexpr char kSphereObjectModel[] =
    "examples/wuji/urdf/cube/sphere_4cm.sdf";
// Switches sim and controller to the 4 cm sphere, centered where the cube
// starts. The palm cup (~4-5 mm deep) cannot hold it alone: it settles into
// the cage formed by the fingers' standoff posture.
void UseSphereObject(Settings* settings);
// LCS only: the palm (settings.lcs_palm) and eight cube-attached,
// face-tangent corner (fillet) spheres; one pair per corner and palm geometry, so a
// "box" palm gives exactly kPalmContacts pairs. Register after the CAD and
// finger proxies; these shapes collide only with each other. Never call this
// helper in physical simulation. For a sphere object, the pairs are the
// object's own sphere against each palm geometry (needs >= kPalmContacts
// palm geometries, i.e. "boxes"); so is a cube with
// settings.lcs_cube_palm == "mesh" (its collision mesh against each palm
// geometry, e.g. the tiles).
ContactPairs AddLcsPalmContacts(Plant*, SceneGraph*, Index cube,
                                const Settings&);
// Actor-major full hand state: [q_hand(20), cube pose(7), v_hand(20),
// cube angular/translational velocity(6)]. Hand inputs are joint torques.
VectorXd JointState(const VectorXd& q, const VectorXd& v, const VectorXd& cube);
// Desired-angle actuator used by the quasidynamic planner and execution.
VectorXd ImplicitJointServo(const Plant&, Context*, const VectorXd& q,
                           const VectorXd& v, const VectorXd& command,
                           const VectorXd& stiffness, double period,
                           double speed_fraction = .8, double damping_ratio = 1.);
// Pair each finger's four URDF collision meshes with the object's
// collision geometry. The last group holds the palm contact candidates.
ContactGroups HandCubeContactPairs(
    const Plant& plant, Index hand, Index cube, const std::string& side,
    const ContactPairs& palm_contacts);
VectorXd FingerContactForces(const Plant& plant, const Context& context,
                             Index hand, const std::string& side);
VectorXd FingerContactForces(
    const Plant& plant,
    const drake::multibody::ContactResults<double>& contacts, Index hand,
    const std::string& side);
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
  bool JointSelfSafe(const VectorXd& q);
  VectorXd TipCubeClearances(const VectorXd& q);
  double TipCubeClearance(const VectorXd& q);
  bool SolveIk(const MatrixXd& target, const VectorXd& seed, VectorXd* result,
               double clearance = -1, double tolerance = .00001);
  VectorXd State(const VectorXd& q, const VectorXd& v, const VectorXd& cube);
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
  // Finger links whose object surface is the glove's pieces (SetGloveCovers).
  std::set<std::string> glove_pieces_;
  std::array<drake::geometry::GeometryId, 5> tip_geometries_;
  Eigen::Matrix<double, 5, 1> tip_radii_;
  // The object's collision geometries (one for the cube/rod, three capsules
  // for the jack).
  std::vector<drake::geometry::GeometryId> cube_geometries_;
  bool with_cube_;
};
}  // namespace dairlib::wuji

namespace dairlib::wuji {
struct OptunaScenario {
  double duration, settling_duration, goal_yaw, fall_penalty,
      fall_drop_below_palm, max_cube_distance;
  Vector3d cube_center_right, cube_center_left;
  VectorXd q_init_right, q_init_left;
  template <class A>
  void Serialize(A* a) {
#define WUJI_OPTUNA_VISIT(x) a->Visit(DRAKE_NVP(x))
    WUJI_OPTUNA_VISIT(duration);
    WUJI_OPTUNA_VISIT(settling_duration);
    WUJI_OPTUNA_VISIT(goal_yaw);
    WUJI_OPTUNA_VISIT(fall_penalty);
    WUJI_OPTUNA_VISIT(fall_drop_below_palm);
    WUJI_OPTUNA_VISIT(max_cube_distance);
    WUJI_OPTUNA_VISIT(cube_center_right);
    WUJI_OPTUNA_VISIT(cube_center_left);
    WUJI_OPTUNA_VISIT(q_init_right);
    WUJI_OPTUNA_VISIT(q_init_left);
#undef WUJI_OPTUNA_VISIT
  }
};

Settings OptunaSettings(const std::string& side, const OptunaScenario& scenario,
                        const std::string& c3_options_file = "");
double QuaternionError(const Eigen::Vector4d& goal,
                       const Eigen::Vector4d& actual);
Eigen::Vector4d YawGoal(const Eigen::Vector4d& initial, double yaw);
Eigen::Vector4d RollGoal(const Eigen::Vector4d& initial, double roll);
bool CubeHasFallen(const Settings& settings, const OptunaScenario& scenario,
                   const Vector3d& position);
}  // namespace dairlib::wuji

namespace dairlib::wuji {
// Full-hand joint-space reference coordinator and shared inverse-dynamics OSC.
// Minimum-norm world XYZ forces at the five fingertip contact frames, from
// generalized reaction torques using the Jacobian-transpose pseudoinverse.
VectorXd JointTorquesToCartesianForces(const MatrixXd& jacobian,
                                        const VectorXd& reaction_torques);
class WujiControl {
 public:
  explicit WujiControl(const Settings&, bool force_tracking = false);
  void SetMode(bool c3);
  bool SetSample(const VectorXd& sample);
  bool SetTrajectory(const lcmt_timestamped_saved_traj&);
  bool SetReference(const VectorXd& times, const MatrixXd& positions,
                    const MatrixXd& torques,
                    const MatrixXd& velocities = MatrixXd{},
                    double reference_time = -1,
                    const MatrixXd& accelerations = MatrixXd{});
  void SetMeasuredTorques(const VectorXd& torque, double time);
  // osc hold_grasp_force: the fingertips' feedforward hold torque at (q, cube).
  VectorXd GraspHoldTorque(const VectorXd& q, const VectorXd& cube);
  // The sim's state was edited (figure mode): drop the reference and hold the
  // measured posture until the next one.
  void Restart() {
    changed_ = true;
    times_.resize(0);
    have_torque_plan_ = false;
    reference_time_ = -1;
  }
  VectorXd Compute(const VectorXd& q, const VectorXd& v, const VectorXd& cube,
                   double t, bool repositioning = false);
  bool ready() const { return ready_; }
  bool mode_c3() const { return mode_c3_; }
  int failures() const { return failures_; }
  int rejected_plans() const { return rejected_plans_; }
  const lcmt_osc_output& debug() const { return debug_; }
  const VectorXd& reference_q() const { return q_ref_; }
  const MatrixXd& cartesian_force_plan() const { return cartesian_forces_; }
  const VectorXd& cartesian_force_target() const { return force_target_; }
  // Joint-space alternative to force tracking: the OSC is told to expect the
  // plan's generalized contact reaction (M vdot + C - g - u_plan), so it
  // outputs C3's planned joint torque when that contact happens, whichever
  // links touch the object.
  void set_torque_feedforward(bool on, double limit = 0) {
    torque_feedforward_ = on;
    feedforward_limit_ = limit;
  }
  // Joint PD in place of the OSC QP: torque = Kp (q_ref - q) + Kd (v_ref - v)
  // + C3's planned torque while tracking a plan with --torque_feedforward
  // (it already holds gravity), else gravity compensation. Gains are torque
  // gains per joint (N m/rad, N m s/rad); empty: the OSC.
  // The PD reference follows q_ref at most `reference_speed` (rad/s; <= 0:
  // no limit) and the position error is clamped to +-`max_error` (rad; <= 0:
  // none): the light distal joints (~1e-6 kg m^2) otherwise whip at
  // Kp/Kd x error (~100 rad/s per rad) after a plan jump or a slip.
  // While tracking a C3 plan (one with torques), the reference follows the
  // plan's velocity and approaches its positions with time constant
  // `plan_filter` (s; <= 0: tracks them directly). The plan's positions are
  // the measured state at its solve (C3 moves the fingers by torque), so a
  // stiff PD on them is a delayed position loop: it oscillates at the C3
  // rate (~10 Hz).
  // `damping_limit` (1/s; <= 0: off): per finger, Kd is scaled down so the
  // fastest damped mode, max eig(M_f^-1 Kd_f) with M_f the finger's block of
  // the joint-space mass matrix at the measured posture, stays below it.
  // Diagonal Kd tuned in one posture can exceed the sampled, delayed loop's
  // stability edge (~600/s at 1 kHz) where a finger's coupled inertia is
  // small: e.g. the pinky curled against the cube limit-cycles at ~90 Hz.
  void set_joint_pd(const VectorXd& kp, const VectorXd& kd,
                    double reference_speed = 0, double max_error = 0,
                    double plan_filter = 0, double damping_limit = 0) {
    DRAKE_THROW_UNLESS(kp.size() == 20 && kd.size() == 20 &&
                       (kp.array() >= 0).all() && (kd.array() >= 0).all());
    pd_kp_ = kp;
    pd_kd_ = kd;
    pd_reference_speed_ = reference_speed;
    pd_max_error_ = max_error;
    pd_plan_filter_ = plan_filter;
    pd_damping_limit_ = damping_limit;
  }
  HandModel model;

 private:
  VectorXd Interpolate(const MatrixXd&, double time) const;
  void AdvanceReference(const VectorXd& goal, double dt, double speed);
  Settings settings_;
  Plant osc_plant_{0.0};
  std::unique_ptr<Context> plant_context_, osc_context_;
  std::unique_ptr<systems::controllers::OperationalSpaceControl> osc_;
  std::array<systems::controllers::JointSpaceTrackingData*, 5> tasks_{};
  std::shared_ptr<drake::solvers::BoundingBoxConstraint> accel_bounds_;
  VectorXd q_ref_, v_ref_, sample_, last_torque_, times_;
  VectorXd command_stiffness_;
  MatrixXd positions_, velocities_, torques_, cartesian_forces_, reactions_;
  bool torque_feedforward_ = false;
  double feedforward_limit_ = 0;  // Per joint (N m); 0: unbounded.
  VectorXd pd_kp_, pd_kd_, pd_reference_;
  double pd_reference_speed_ = 0, pd_max_error_ = 0, pd_plan_filter_ = 0,
         pd_damping_limit_ = 0;
  VectorXd force_target_{VectorXd::Zero(15)};
  VectorXd measured_torque_{VectorXd::Zero(20)};
  bool force_tracking_, mode_c3_{false}, changed_{false}, initialized_{false},
      ready_{false}, have_sample_{false}, flatten_{true}, have_torque_plan_{false};
  double last_time_{-1}, reference_time_{-1}, measured_torque_time_{-1e6};
  int failures_{0}, rejected_plans_{0};
  lcmt_osc_output debug_{};
};
}  // namespace dairlib::wuji

namespace dairlib::wuji {
// Joint-space C3 contact resolution (one contact per link per finger group):
// for the four non-thumb fingers, count the first two links from the palm
// (<hand>_<finger>_proximal and _proximal_abd) as one link, so each of those
// fingers resolves its contacts from three links: the merged base link,
// middle and distal. The thumb keeps its four links. `plant` is the
// controller's LCS plant.
void MergeBaseFingerLinksForContactResolution(
    const drake::multibody::MultibodyPlant<double>& plant,
    const std::string& hand, systems::LLMC3Controller* controller);
// C3 state constraint |cube x| <= max_dx (world x of the cube center at
// x[cube_position_index]). If the measured cube is already farther out, that
// side's bound is loosened to its current x (no further outward motion; the
// QP stays feasible).
systems::LLMC3Controller::StateConstraint CubeCenterlineConstraint(
    double max_dx, const VectorXd& x, int cube_position_index);
// C3 state constraint keeping the object (center at x[cube_position_index])
// out of the palm, linear along the palm normal n (world): n . center >=
// level + (the object's smallest resting depth, any attitude) - max_penetration.
// Palm up, the level is the lowest support the object has been measured
// resting on (*support_level: center height less its resting depth at its
// attitude; NaN starts it at settings.initial_cube): the cupped palm and
// first links hold it lower than the palm's top, and the compliant sim lets
// it settle a few mm. Palm down (settings.table), it is the palm surface
// (geometry.palm_top in the hand frame, placed by HandWorldPose); C3 does not
// model that palm, so this keeps the fingers from pushing the object up into
// it. Loosened to the measured value when already past it (the QP stays
// feasible).
systems::LLMC3Controller::StateConstraint PalmDepthConstraint(
    const Settings& settings, const VectorXd& x, int cube_position_index,
    double* support_level);
// How far the object's lowest point lies below its center (m) at this
// body-to-world rotation (examples/wuji/model.py support_depth), and its
// smallest value over all rotations.
double SupportDepth(const std::string& object, const Eigen::Matrix3d& R_WB);
double MinSupportDepth(const std::string& object);


class JointRepositioner;
struct RepositionParams;
class WujiC3Controller {
 public:
  explicit WujiC3Controller(const Settings& settings);
  void Update(const VectorXd& measured, const VectorXd& sample,
              const VectorXd& subgoal, const VectorXd& final, bool ready,
              double time, bool force_c3 = false);
  systems::LLMC3Controller& controller() { return *controller_; }
  const Context& context() const { return *context_; }

 private:
  SamplingC3ControllerParams params_;
  std::vector<std::vector<drake::SortedPair<drake::geometry::GeometryId>>>
      pairs_;
  std::unique_ptr<drake::systems::Diagram<double>> diagram_;
  std::unique_ptr<Context> model_context_, context_;
  std::unique_ptr<drake::multibody::MultibodyPlant<drake::AutoDiffXd>>
      plant_ad_;
  std::unique_ptr<drake::systems::Context<drake::AutoDiffXd>> autodiff_context_;
  std::unique_ptr<systems::LLMC3Controller> controller_;
  VectorXd lower_, upper_;  // URDF joint limits (the sample is clamped to them)
  double cube_max_dx_;
  Settings settings_;  // for PalmDepthConstraint
  double support_level_ = std::numeric_limits<double>::quiet_NaN();
};
}  // namespace dairlib::wuji

namespace dairlib::wuji {
class Actuation final : public drake::systems::LeafSystem<double> {
 public:
  explicit Actuation(const Settings& settings);
  const auto& get_input_port_hand_state() const { return get_input_port(0); }
  const auto& get_input_port_command() const { return get_input_port(1); }
  // The sim's state was edited at `time` (figure mode): drop queued commands
  // and those stamped up to `time`, and hold posture q until new ones arrive.
  void Restart(const VectorXd& q, double time) const;

 private:
  drake::systems::EventStatus Update(
      const Context&, drake::systems::DiscreteValues<double>*) const;
  void Output(const Context&, drake::systems::BasicVector<double>*) const;
  Settings settings_;
  Plant plant_{0};
  std::unique_ptr<Context> plant_context_;
  struct Command {
    double time;
    VectorXd torque;
    std::chrono::steady_clock::time_point received;
  };
  mutable std::deque<Command> pending_;
  mutable std::optional<Command> command_;
  mutable VectorXd standby_q_, efforts_;
  mutable bool was_active_{false};
  mutable double received_stamp_{-1};
};

// Sample every physics step; publish a complete mean force window at the hand
// feedback rate, so short impulses survive the slower LCM sampling period.
class FingerForceSampler final : public drake::systems::LeafSystem<double> {
 public:
  FingerForceSampler(const Plant&, Index hand, const Settings&);

 private:
  drake::systems::EventStatus Update(
      const Context&, drake::systems::DiscreteValues<double>*) const;
  void Output(const Context&, systems::TimestampedVector<double>*) const;
  void JointTorques(const Context&, systems::TimestampedVector<double>*) const;
  const Plant& plant_;
  Index hand_;
  std::string side_;
  int samples_;
};

// Optional tuning horizon. Default simulation remains a normal AdvanceTo loop;
// the finite tuning run ends on the first C3 target's simulated-time deadline.
class SimulationHorizon final : public drake::systems::LeafSystem<double> {
 public:
  SimulationHorizon(double duration, double period);
  double end_time(const Context& context) const {
    return context.get_discrete_state_vector().GetAtIndex(0);
  }

 private:
  drake::systems::EventStatus Update(
      const Context&, drake::systems::DiscreteValues<double>*) const;
  double duration_;
};
}  // namespace dairlib::wuji

namespace dairlib::wuji {
// Wuji counterpart of TrifingerKinematics: typed measured states ->
// 53-coordinate joint state, with normalized WXYZ object orientation and the
// hand timestamp.
class WujiKinematics final : public drake::systems::LeafSystem<double> {
 public:
  explicit WujiKinematics(const Settings& settings);
  const auto& get_input_port_hand_state() const { return get_input_port(0); }
  const auto& get_input_port_object_state() const { return get_input_port(1); }
  const auto& get_output_port_lcs_state() const { return get_output_port(0); }

 private:
  void Output(const Context&, systems::TimestampedVector<double>*) const;
  VectorXd initial_cube_;
};

// Standard timestamped-vector -> lcmt_c3_state sender for diagnostics.
class WujiStateSender final : public drake::systems::LeafSystem<double> {
 public:
  explicit WujiStateSender(int size, const std::string& prefix);

 private:
  void Output(const Context&, lcmt_c3_state*) const;
  std::vector<std::string> names_;
};
}  // namespace dairlib::wuji

namespace dairlib::wuji {
// Five-finger version of TrifingerPositionSplitter. The same system splits
// either a 20-row joint position, velocity, or torque block into four-joint
// trajectories.
class WujiPositionSplitter final : public drake::systems::LeafSystem<double> {
 public:
  explicit WujiPositionSplitter(std::string trajectory_name);
  const auto& get_input_port_trajectory() const { return get_input_port(0); }
  const auto& get_output_port_finger(int finger) const {
    return get_output_port(finger);
  }

 private:
  void Output(const Context&, drake::AbstractValue*, int finger) const;
  std::string trajectory_name_;
};
}  // namespace dairlib::wuji

namespace dairlib::wuji {
// Diagram adapter for the tested reference coordinator and native OSC QP.
// Solves run in update events; output evaluations only read cached results.
class WujiOscSystem final : public drake::systems::LeafSystem<double> {
 public:
  WujiOscSystem(const Settings&, bool force_tracking, bool continuous_c3,
                bool trajectory_playback = false);
  // Track the controller's trajectory in every mode: the LLM controllers plan
  // the reposition paths (wuji_LLM_{c3,pd}_controller --controller_reposition)
  // and publish them on the same channel as C3 plans / PD playback.
  void set_controller_reposition(bool on) { controller_reposition_ = on; }
  // See WujiControl::set_torque_feedforward (use without force tracking).
  void set_torque_feedforward(bool on, double limit = 0) {
    torque_feedforward_ = on;
    feedforward_limit_ = limit;
    control_->set_torque_feedforward(on, limit);
  }
  // See WujiControl::set_joint_pd.
  void set_joint_pd(const VectorXd& kp, const VectorXd& kd,
                    double reference_speed = 0, double max_error = 0,
                    double plan_filter = 0, double damping_limit = 0) {
    control_->set_joint_pd(kp, kd, reference_speed, max_error, plan_filter,
                           damping_limit);
  }
  const auto& get_input_port_hand_state() const { return get_input_port(0); }
  const auto& get_input_port_object_state() const { return get_input_port(1); }
  const auto& get_input_port_trajectory() const { return get_input_port(2); }
  const auto& get_input_port_mode() const { return get_input_port(3); }
  const auto& get_input_port_sample() const { return get_input_port(4); }
  const auto& get_input_port_forces() const { return get_input_port(5); }
  const auto& get_input_port_position(int i) const {
    return get_input_port(6 + i);
  }
  const auto& get_input_port_force(int i) const {
    return get_input_port(11 + i);
  }
  const auto& get_input_port_velocity(int i) const {
    return get_input_port(16 + i);
  }
  // Optional: the sim's edit notices (kSimEditChannel). A new edit restarts
  // the control from the measured state; plans stamped up to the edit (made
  // from the state before it) are ignored.
  const auto& get_input_port_sim_edit() const { return get_input_port(21); }
  const auto& get_output_port_command() const { return get_output_port(0); }
  const auto& get_output_port_debug() const { return get_output_port(1); }
  const auto& get_output_port_ready() const { return get_output_port(2); }
  const auto& get_output_port_status() const { return get_output_port(3); }

 private:
  struct Output {
    VectorXd torque{VectorXd::Zero(20)};
    lcmt_osc_output debug{};
    lcmt_c3_state ready{}, status{};
    double stamp{-1};
    int64_t trajectory_stamp{-1};
    double edit_count{0};
    int64_t edit_utime{-1};
  };
  drake::systems::EventStatus Update(const Context&,
                                     drake::systems::State<double>*) const;
  void Command(const Context&, systems::TimestampedVector<double>*) const;
  void Debug(const Context&, lcmt_osc_output*) const;
  void Ready(const Context&, lcmt_c3_state*) const;
  void Status(const Context&, lcmt_c3_state*) const;
  Settings settings_;
  bool force_tracking_, continuous_c3_, trajectory_playback_;
  bool controller_reposition_{false};
  bool torque_feedforward_ = false;
  double feedforward_limit_ = 0;
  drake::systems::AbstractStateIndex output_state_;
  mutable std::unique_ptr<WujiControl> control_;
};

// C3 controller adapter for a feedback-driven diagram. The full hand plant and
// LLMC3Controller remain owned by WujiC3Controller; its outputs are cached per
// solve.
class WujiC3System final : public drake::systems::LeafSystem<double> {
 public:
  enum TrajectoryPort {
    kTracking,
    kActorPlan,
    kObjectPlan,
    kC3Execution,
    kRepositionExecution,
    kFeasibleActor,
    kFeasibleObject,
    kMode,
    kNumTrajectories
  };
  WujiC3System(const Settings&, bool continuous_c3, double goal_yaw,
               bool reduced_model = false, bool llm_subgoals = false,
               bool roll_mode = false, double goal_roll = 0.0);
  const auto& get_input_port_lcs_state() const { return get_input_port(0); }
  const auto& get_input_port_sample() const { return get_input_port(1); }
  const auto& get_input_port_subgoal() const { return get_input_port(2); }
  const auto& get_input_port_ready() const { return get_input_port(3); }
  // Optional: the sim's edit notices (kSimEditChannel). A new edit while
  // repositioning plans the move again from the edited state.
  const auto& get_input_port_sim_edit() const { return get_input_port(4); }
  const auto& get_output_port_trajectory(TrajectoryPort i) const {
    return get_output_port(i);
  }
  const auto& get_output_port_debug() const {
    return get_output_port(kNumTrajectories);
  }
  const auto& get_output_port_actual() const {
    return get_output_port(kNumTrajectories + 1);
  }
  const auto& get_output_port_target() const {
    return get_output_port(kNumTrajectories + 2);
  }
  const auto& get_output_port_final() const {
    return get_output_port(kNumTrajectories + 3);
  }
  // lcmt_c3_inspection of the latest full-model solve (EnableC3Inspection).
  const auto& get_output_port_c3_inspection() const {
    return get_output_port(kNumTrajectories + 4);
  }
  // C3 inspector: record every solve's ADMM QPs, rollout and mode-fixed QP
  // (LLMC3Controller::set_c3_inspection). Full model only.
  void EnableC3Inspection(bool on);
  // LLM mode (not continuous, full model): plan collision-free joint paths to
  // each LLM sample here and publish them on the tracking trajectory (the
  // joint-PD executor, wuji_osc_controller --controller_reposition, tracks
  // it), instead of reading the executor's reposition_ready channel.
  void EnableReposition(const RepositionParams& params);
  // Test only: once a C3 stage starts, never end it (the radio's force-C3
  // switch), so C3 keeps running on the subgoal after reaching it.
  void KeepC3AfterEntry(bool keep) { keep_c3_ = keep; }

 private:
  struct Output {
    std::array<lcmt_timestamped_saved_traj, kNumTrajectories> trajectories{};
    bool c3_entered{false};
    // The sample the last C3 stage started from (ignored until a new one).
    VectorXd consumed;
    bool aborted{false};
    lcmt_sampling_c3_debug debug{};
    lcmt_c3_state actual{}, target{}, final{};
    VectorXd goal{VectorXd::Zero(53)};
    double stamp{-1};
    VectorXd llm_target{VectorXd::Zero(53)}, hold_command{VectorXd::Zero(20)};
    int64_t accepted_subgoal_stamp{-1};
    double stage_start{0};
    double stage_success_threshold{0};
    bool llm_active{false};
    double edit_count{0};
    lcmt_c3_inspection inspection{};
  };
  drake::systems::EventStatus Update(const Context&,
                                     drake::systems::State<double>*) const;
  Settings settings_;
  bool continuous_c3_;
  bool keep_c3_{false};
  bool c3_inspection_{false};
  double goal_yaw_;
  drake::systems::AbstractStateIndex output_state_;
  mutable std::unique_ptr<WujiC3Controller> planner_;
  bool reduced_model_{false};
  mutable std::shared_ptr<class WujiReducedModel> reduced_planner_;
  bool llm_subgoals_{false};
  double llm_stage_duration_{4}, llm_success_threshold_{.08},
      llm_max_subgoal_angle_{M_PI/6};
  bool roll_mode_{false};
  double goal_roll_{0.0};
  mutable std::shared_ptr<JointRepositioner> repositioner_;
  std::shared_ptr<RepositionParams> reposition_params_;
};
}  // namespace dairlib::wuji

namespace dairlib::wuji {
// Feedback-driven five-fingertip playback adapter. The shared PD controller
// owns plan acceptance and playback; Wuji OSC owns feasible repositioning.
class WujiPdSystem final : public drake::systems::LeafSystem<double> {
 public:
  // spline: LLMPDController::UseCubicSpline (query_wuji_pd.py --spline).
  explicit WujiPdSystem(const Settings&, bool spline = false);
  const auto& get_input_port_lcs_state() const { return get_input_port(0); }
  const auto& get_input_port_sample() const { return get_input_port(1); }
  const auto& get_input_port_subgoal() const { return get_input_port(2); }
  const auto& get_input_port_ready() const { return get_input_port(3); }
  const auto& get_input_port_trajectory() const { return get_input_port(4); }
  const auto& get_output_port_tracking() const { return get_output_port(0); }
  const auto& get_output_port_playback() const { return get_output_port(1); }
  const auto& get_output_port_reposition() const { return get_output_port(2); }
  const auto& get_output_port_mode() const { return get_output_port(3); }
  const auto& get_output_port_debug() const { return get_output_port(4); }
  const auto& get_output_port_actual() const { return get_output_port(5); }
  const auto& get_output_port_target() const { return get_output_port(6); }
  const auto& get_output_port_final() const { return get_output_port(7); }
  // As WujiC3System::EnableReposition: plan collision-free joint paths to the
  // trajectory's first knot here and publish them on the tracking trajectory.
  void EnableReposition(const RepositionParams& params);

 private:
  struct Output {
    std::array<lcmt_timestamped_saved_traj, 4> trajectories{};
    lcmt_sampling_c3_debug debug{};
    std::array<lcmt_c3_state, 3> states{};
    double stamp{-1};
    VectorXd consumed, rejected;
    bool aborted{false};
  };
  drake::systems::EventStatus Update(const Context&,
                                     drake::systems::State<double>*) const;
  // Empty when the trajectory is acceptable, else the reason.
  std::string ValidateTrajectory(const lcmt_saved_traj&) const;
  void ResetController() const;
  Settings settings_;
  bool spline_;
  HandModel model_;
  VectorXd final_goal_{VectorXd::Zero(53)};
  drake::systems::AbstractStateIndex output_state_;
  mutable std::unique_ptr<systems::LLMPDController> controller_;
  mutable std::unique_ptr<Context> controller_context_;
  mutable std::shared_ptr<JointRepositioner> repositioner_;
  std::shared_ptr<RepositionParams> reposition_params_;
};
}  // namespace dairlib::wuji
