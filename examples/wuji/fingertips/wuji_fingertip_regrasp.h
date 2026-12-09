#pragma once

// Stage logic shared by the fingertip toy and the fingertip C3 controller:
// sampling_c3-style lookahead sub-goals, stall detection, and regrasps that
// move the fingertips to new IK-reachable contact locations on the cube.

#include <string>
#include <utility>
#include <vector>

#include "examples/wuji/fingertips/wuji_fingertip_model.h"

namespace dairlib::wuji {

// sampling_c3 GenerateLineTrajectoryWithLookahead on the fingertip state
// [15 tips, cube quat, cube pos, ...]: the cube pose of `goal` stepped from
// the current state `x` by at most `angle` (rad) and `step` (m).
VectorXd LookaheadTarget(const VectorXd& goal, const VectorXd& x, double angle,
                         double step);

// Orientation error (deg) of state `x` against `goal`.
double CubeErrorDegrees(const VectorXd& goal, const VectorXd& x);

// "Stalled" when the error dropped less than `progress` (deg) over the last
// `window` seconds of the current stage, or (with `regress` > 0) rose more
// than `regress` above the stage's best.
class StallDetector {
 public:
  StallDetector(double window, double progress, double regress = 0)
      : window_(window), progress_(progress), regress_(regress) {}
  void Reset(double t) { history_.clear(); start_ = t; }
  bool Update(double t, double error);

 private:
  double window_, progress_, regress_, start_ = 0;
  std::vector<std::pair<double, double>> history_;
};

// IK-checked contact placement for finger f (see the .cc). nearest: closest
// to `home`; ratchet: maximizes the lever arm about `pivot`/`rotation_axis` (the
// signed rotation toward the goal) x followable rotation.
// With `clearance`, candidates whose finger links would hit the cube are
// rejected. A nonzero `face` (world unit vector) keeps only spots whose
// surface normal is within 45 deg of it.
bool IkContact(FingertipKinematics* kin, int f, const VectorXd& seed,
               const Vector3d& home, const VectorXd& cube_pose, double radius,
               bool ratchet, const Vector3d& rotation_axis, const Vector3d& pivot,
               Vector3d* best, VectorXd* q,
               FingerCubeClearance* clearance = nullptr,
               const ObjectShape& shape = ObjectShape(), double gap = 0,
               Vector3d* normal = nullptr,
               const std::vector<Vector3d>& avoid = {}, double separation = 0,
               const Vector3d& face = Vector3d::Zero());

// x with the 15 tip velocities clipped to [lower, upper] (C3's
// ee_velocity_limits). C3 bounds the initial state too, so a measured tip
// faster than the bound would make every QP infeasible.
VectorXd ClipTipVelocities(VectorXd x, double lower, double upper);

// `limits` grown to contain each finger's tip (first 15 entries of `x`)
// +/- `margin`: C3 also bounds the initial state.
FingertipLimits ContainTips(FingertipLimits limits, const VectorXd& x,
                            double margin);

// Per-finger workspace boxes: each tip (first 15 entries of `x`) +/-
// `halfwidth` on every axis, in end_effector_workspace_limits form.
FingertipLimits TipBoxes(const VectorXd& x, double halfwidth);

struct RegraspPlan {
  VectorXd targets;              // 15 new sphere-center targets.
  MatrixXd path;                 // 15 x 7: current, back-off, 3 arc points
                                 // around the object, target back-off, target.
  FingertipLimits limits;        // New IK-verified boxes around the targets.
  std::vector<bool> placed;      // false: no useful spot, finger retracted.
  VectorXd q;                    // 20 joints reaching `targets` (per-finger IK).
  VectorXd contacts;             // 15: placed fingers' spots touching the cube
                                 // (targets minus the gap); others = targets.
  VectorXd normals;              // 15: placed fingers' face normals; others:
                                 // outward from the object's center.
};
// New contacts for every finger at once. `x` is the current fingertip state,
// `goal` the final goal (sets the rotation direction), `homes` the initial
// tip positions, `seed` a joint configuration for IK. A nonzero
// `thumb_face` puts the thumb on the face whose normal is within 45 deg of it,
// at the reachable spot nearest its home (a brace, not a ratchet push), or,
// when that face has none, at the reachable spot nearest its home. A positive
// `contact_gap` (with `collision`) slides each placed finger's target along
// its normal until the finger's real URDF geometry is that far off the cube.
RegraspPlan PlanRegrasp(FingertipKinematics* kin, const VectorXd& seed,
                        const VectorXd& homes, const VectorXd& x,
                        const VectorXd& goal, const std::string& mode,
                        double clearance, double max_reach,
                        FingerCubeClearance* collision = nullptr,
                        const ObjectShape& shape = ObjectShape(),
                        double gap = 0, double separation = 0,
                        const Vector3d& thumb_face = Vector3d::Zero(),
                        double contact_gap = 0);

// Reposition back to a designed grasp: each tip's contact point from
// `grasp_tips` (15) with the cube at `grasp_cube` (quaternion WXYZ, position),
// carried to the cube's current pose in `x`, then IK-checked (the closest
// reachable point within 10 mm). Same path shape as PlanRegrasp; a finger
// whose spot is further out of reach stays put.
RegraspPlan PlanGraspReturn(FingertipKinematics* kin, const VectorXd& seed,
                            const VectorXd& grasp_tips,
                            const VectorXd& grasp_cube, const VectorXd& x,
                            double clearance, double max_reach,
                            const ObjectShape& shape = ObjectShape());

// Finger gaiting for objects the palm cannot hold (a sphere): one finger at a
// time follows the same waypoints as RegraspPlan::path while the others
// hold. 15 x (1 + 6 k) knots for the k fingers whose target moved > 1 mm.
MatrixXd SequentialPath(const VectorXd& x, const VectorXd& targets,
                        double clearance,
                        const ObjectShape& shape = ObjectShape());

// "Flatten, then curl" reposition, in joint space: every finger opens to a
// flat hand (flexion joints 0, abduction kept, roughly parallel to the
// palm), then curls along the joint interpolation to a pre-contact posture
// `clearance` out from its target (radially from the object center in `x`),
// then approaches the target. Tip positions, 15 x (2 + 2 knots).
// For a yaw task the cube rests on the palm while the fingers are away.
// Flatten-and-curl regrasp for the joint model (fingers already stopped):
// 1. every finger flattens (flexion joints 0, abduction kept; the thumb's
//    first joint is chosen for the most cube clearance);
// 2. each finger's spot is its designed-grasp spot carried with the cube: on
//    the current face whose normal is closest to the grasp contact's face
//    (from `grasp_spots`, sphere centers, and `grasp_cube`), at the grasp
//    spot's offset along the face (4 mm inset from the edges; the nearest
//    reachable point within 3 mm; else the nearest reachable spot on any
//    non-palm face, its other links clear), then slid along
//    the face normal until the finger's real URDF geometry is `contact_gap`
//    off. Spots keep the grasp's finger order across the hand (index at +x
//    through pinky at -x) and 13 mm apart, so fingers do not cross; they are
//    not chosen to push toward the goal. A nonzero `thumb_face` / `pinky_face`
//    (world direction) puts that finger on the face whose normal is closest
//    to it instead (the thumb at its grasp offset, the pinky at the face's
//    center; then the nearest reachable spot on that face first). With
//    `spots`, each finger it placed starts from its contact and normal
//    instead (e.g. the ratchet planner's useful spots). A nonzero
//    `torque_offset` (m, signed by the yaw direction) moves the thumb and
//    pinky off their faces' centers by it along z x (face normal), so their
//    normal forces turn the cube about z (overriding `spots` for them).
//    With `boxes` (C3's per-finger workspace, e.g. CurledTipBoxes), every
//    spot lies in its finger's box, reached `joint_margin` inside the joint
//    limits; the legs reaching it need not.
//    Spot postures keep every finger's last two joints >= 0 (curled in) and
//    its abduction within 0.3 rad of `seed`'s (its lane).
// 3. each finger curls from flat to its spot along a straight joint line, or,
//    if that passes through the cube, to a pre-contact posture 1-3 cm off the
//    spot and then approaches.
// 0. (first) each tip backs 6 mm off the cube along its outward normal.
// `joints` receives 20 x 5 knots (start, retracted, flat, pre-contact, spot);
// `durations` (4) leg times at `speed` (rad/s, max joint; the approach at
// half of it). Legs are checked against the cube (off by `margin`, the thumb
// out of it, except while leaving the start and touching the spot); problems
// are printed.
RegraspPlan PlanFlatCurl(FingertipKinematics* kin, FingerCubeClearance* collision,
                         const VectorXd& q_now, const VectorXd& x,
                         const VectorXd& seed, const VectorXd& grasp_spots,
                         const VectorXd& grasp_cube, double contact_gap,
                         double margin, double speed, MatrixXd* joints,
                         VectorXd* durations,
                         const Vector3d& thumb_face = Vector3d::Zero(),
                         const Vector3d& pinky_face = Vector3d::Zero(),
                         const RegraspPlan* spots = nullptr,
                         double torque_offset = 0,
                         const FingertipLimits* boxes = nullptr,
                         double joint_margin = 0);

// Joint-space reposition for the joint model: per finger, retract (the tip
// moves 1-3 cm away from the object's center, or the finger opens 30-100%
// toward flat), transfer to a pre-contact posture (1-3 cm off the target along
// its normal, or the target posture 30-60% opened; via the open finger if
// needed), then approach. Every leg is a straight line in the finger's joints,
// sampled against the real URDF links: off the cube by `margin` (thumb: out of
// it, its base sits at the cube's corner) except while leaving the start and
// reaching the target. A finger with no clear path holds. Returns 20 x 5 joint
// knots; `durations` (4) receives leg times at `speed` (rad/s, max joint).
MatrixXd JointRepositionPath(FingertipKinematics* kin,
                             FingerCubeClearance* collision,
                             const VectorXd& q_now, const RegraspPlan& plan,
                             const VectorXd& x, double margin, double speed,
                             VectorXd* durations);

// With `collision` (real URDF links), each finger's curl leg is sampled and
// its pre-contact distance grows (by 5 mm, up to 25 mm) until no link comes
// within 1 mm of the cube on the way in. `joint_path` (20 x cols) receives
// the joint postures at the same knots, for the OSC's posture task.
MatrixXd FlattenCurlPath(FingertipKinematics* kin, const VectorXd& q_now,
                         const VectorXd& q_target, const VectorXd& targets,
                         const VectorXd& x, double clearance, int knots = 3,
                         FingerCubeClearance* collision = nullptr,
                         MatrixXd* joint_path = nullptr);

}  // namespace dairlib::wuji
