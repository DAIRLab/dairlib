#pragma once

#include <future>
#include <optional>
#include <string>
#include <vector>

#include "dairlib/lcmt_timestamped_saved_traj.hpp"
#include "drake/geometry/collision_filter_manager.h"
#include "drake/geometry/geometry_set.h"
#include "drake/geometry/query_object.h"
#include "examples/wuji/wuji_utils.h"

namespace dairlib::wuji {

// Joint-space repositioning to an LLM's requested hand posture (20 joints),
// with the cube held where it is measured. The cube rests on the palm and on
// the non-thumb fingers' first links (proximal, proximal_abd): those support
// contacts may stay. Every other link keeps `margin` from the cube and from
// the other fingers while it moves.
struct RepositionParams {
  double speed{1.};             // rad/s, the fastest joint's top speed
  double acceleration{4.};      // rad/s^2, its acceleration limit
  double margin{.002};          // m, clearance while moving between postures
  double clearance{0};          // m, minimum signed distance at the target
  double step{.15};             // rad, RRT extension: largest joint change per edge
  double sample{.02};           // s, spacing of the published path samples
  double tolerance{.05};        // rad: ready at once when every joint is this
                                // close to the end and settled...
  double settled_velocity{.1};  // rad/s, ...slower than this
  double settle_time{.2};       // s at rest after the path ends: ready wherever
                                // the hand is (a finger blocked by the cube)
  double stall_timeout{4};      // s after the path ends: ready even if moving
  // The cube is lost (fell, flipped) beyond these from the start of the
  // move: reject at once. Smaller, temporary displacements never reject.
  double cube_position_limit{.04};       // m
  double cube_angle_limit{.78539816};    // rad (45 degrees)
  double budget{10};            // s of planning before rejecting the request
};

// Collision-free inverse kinematics on the simulator's geometry (URDF link
// meshes and the cube box). A plan has three phases, each starting and
// ending at rest with a trapezoidal speed profile (`speed`, `acceleration`,
// every joint):
//  1. retract: a straight move from the measured posture to the closest one
//     whose free pairs (all but the support contacts) are `margin` apart;
//     pairs already closer may not get deeper on the way. Best effort: if
//     no such move exists the transfer starts at the measured posture, with
//     pairs closer than `margin` there only kept from getting deeper (the
//     same for the target end in 3.); `margin` never rejects a request;
//  2. transfer: to the retracted target, every posture on the path keeping
//     `margin` (checked every 0.01 rad of joint motion): the straight line
//     if clear, else a few fingers at a time (breadth-first over which
//     fingers have moved: a 4-joint RRT-Connect per finger, or 8 joints for
//     two adjacent fingers, the others held; most of the time slice), else
//     RRT-Connect over all 20 joint limits (then random shortcutting); half
//     the remaining budget at `margin`, then at `margin` / 2 until the
//     budget runs out. No full path: the fingers that reached their targets
//     move, the others stay at their retracted start (as fingers blocked on
//     the way); a request no IK can clear keeps the fewest fingers (one or
//     two) at their measured joints;
//  3. approach: a straight move into the target, the closest posture to the
//     request with `clearance` (support contacts: no deeper than at the
//     start; pairs closer at the target may only close in from the
//     retracted side).
// Support contacts (palm and first links against the cube) may not get
// deeper than at the start (or than `clearance`). Every returned path is
// verified (CheckPath): it is rejected only if its final posture penetrates
// the cube; small dips along the way are reported, not rejected. Pairs that already
// overlap at the flat and initial postures (neighboring links within a
// finger) are excluded as structural. Planning gives up after `budget`
// seconds (it runs inside the controller loop); WUJI_REPOSITION_DEBUG=1
// prints each IK solve's outcome and time. test/wuji_reposition_test <file>
// replans a recorded case.
class JointRepositionPlanner {
 public:
  explicit JointRepositionPlanner(const Settings& settings);
  struct Path {
    VectorXd times;   // s from the start, one per sample
    MatrixXd q;       // 20 x samples
    MatrixXd v;       // 20 x samples, rad/s
    std::string error;  // empty on success
  };
  Path Plan(const VectorXd& start, const VectorXd& request,
            const VectorXd& cube_pose, const RepositionParams& params);
  // Empty unless a finger link ends inside the cube (at `cube_pose`) at the
  // path's final posture: a link outside the cube at the start ends outside,
  // one already inside (resting contact) ends no deeper. Else that violation.
  // `warning` (optional): the deepest such dip along the path, checked every
  // `resolution` rad of joint motion (empty if none); never a rejection.
  std::string CheckPath(const Path& path, const VectorXd& cube_pose,
                        double resolution = .01, std::string* warning = nullptr);
  // Smallest signed distance (m) over the checked pairs at hand posture q,
  // with the cube at the last planned pose.
  double MinDistance(const VectorXd& q);
  void SetCube(const VectorXd& pose);
  // The hand posture closest to `q` (IK) that clears the cube moved from
  // `previous_cube` to `cube` (figure mode's state edits, wuji_sim): every
  // finger link keeps `clearance` from the cube, except that the non-thumb
  // first links (which hold it up) may stay as close as they were to
  // `previous_cube`; finger pairs may not get closer than they were (or than
  // 0.5 mm). IK rounds start from `q` (a guess far from it, e.g. the flat
  // hand, drops the cube off the first links); gives up after `budget` s. On
  // failure, q is the attempt with the smallest violation (or the input).
  // WUJI_REPOSITION_DEBUG=1 prints each round and the violated pairs.
  struct Clearance {
    VectorXd q;
    bool success{false};
    double cube_distance{0};  // m, the finger links' smallest to the cube
  };
  Clearance ClearOfCube(const VectorXd& q, const VectorXd& previous_cube,
                        const VectorXd& cube, double clearance, double budget);

 private:
  using Id = drake::geometry::GeometryId;
  struct Floor {  // A pair checked on its own: distance >= floor.
    Id a, b;
    double floor;
  };
  void SetHand(const VectorXd& q);
  const drake::geometry::QueryObject<double>& Query();
  bool Project(const VectorXd& desired, const VectorXd& guess, double bound,
               VectorXd* q);
  bool SegmentClear(const VectorXd& a, const VectorXd& b, double bound);
  // Clear at b and every 0.01 rad between a and b (a itself not checked).
  bool EdgeClear(const VectorXd& a, const VectorXd& b, double bound);
  // Appends a path from a (excluded) to b keeping margin: the straight edge
  // if clear, else RRT-Connect (`step` rad edges) and shortcutting. Gives up
  // when Remaining() < reserve.
  // fingers: bit f set = finger f's four joints move (a and b differ only
  // there); samples vary only them. 31: all twenty (then shortcut).
  bool Rrt(const VectorXd& a, const VectorXd& b, double margin, double step,
           double reserve, std::vector<VectorXd>* knots, std::string* error,
           int fingers = 31);
  // Appends a path from a (excluded) to b moving one finger (or two adjacent
  // fingers) at a time: breadth-first over which fingers have moved, each
  // move an Rrt over its fingers; false when none reaches b before
  // Remaining() < reserve.
  // On failure, `partial` (if given) gets the path from a to the composite
  // with the most fingers moved (`partial_set`, a finger bit set; 0: none).
  bool FingerByFinger(const VectorXd& a, const VectorXd& b, double margin, double step,
                      double reserve, std::vector<VectorXd>* knots,
                      std::vector<VectorXd>* partial = nullptr, int* partial_set = nullptr);
  // Shortcuts `path` in place (straight edges keeping margin).
  void Shortcut(double margin, std::vector<VectorXd>* path);
  // Unfiltered pairs' smallest distance >= bound and every floor met.
  bool Clear(const VectorXd& q, double bound);
  // Unfiltered pairs closer than bound at q.
  std::vector<Floor> Near(const VectorXd& q, double bound);
  // Leaves `pairs` out of the distance query until the returned id is removed.
  drake::geometry::FilterId Exclude(const std::vector<Floor>& pairs);
  void Release(drake::geometry::FilterId id);
  // A straight move from `from` (pairs closer than margin there may not get
  // deeper) to the closest posture keeping `margin`; empty on failure.
  VectorXd Retract(const VectorXd& from, double margin, std::vector<VectorXd>* knots);
  std::vector<Floor> floors_;
  std::vector<drake::geometry::GeometryId> support_links_, cube_geometry_;
  std::vector<drake::geometry::GeometryId> finger_geometry_;  // Hand, no palm.
  // The planning budget: Remaining() s are left; a SIGCONT (resume after a
  // freeze) restarts it.
  void StartBudget(double budget);
  double Remaining();
  double deadline_{0}, budget_{0};
  int continues_{0};
  std::unique_ptr<drake::systems::Diagram<double>> diagram_;
  Plant* plant_{nullptr};
  SceneGraph* scene_graph_{nullptr};
  std::unique_ptr<Context> root_;
  Context* context_{nullptr};
  std::vector<int> hand_q_;
  VectorXd lower_, upper_;
  const drake::multibody::Joint<double>* cube_joint_{nullptr};
};

// Per-update state machine for the LLM controllers. For each new target it
// plans the whole reposition once (IK path planning, then the cube
// intersection check) on a worker thread, never in the control loop, while
// holding the measured posture. When the plan is ready the entire path is
// published once, timed from that moment, and the joint controller plays it
// in sequence. Ready once the path has ended and the hand is at the target
// or at rest (a finger blocked short of it is fine). Planning failure or
// loss of the object requests a new LLM proposal.
class JointRepositioner {
 public:
  JointRepositioner(const Settings& settings, const RepositionParams& params);
  // state: [20 joints, cube WXYZ+XYZ, 20 joint velocities, cube twist].
  // target: the requested 20 joints (all zero: none).
  void Update(const VectorXd& target, const VectorXd& state, double time);
  // After C3/PD playback ends: hold the measured posture, forget the target.
  void Reset(const VectorXd& q, double time);
  // The sim's state was edited (figure mode): hold the measured posture; the
  // next Update plans to the same target again from the edited state (an
  // aborted target stays aborted).
  void Restart(const VectorXd& q, double time);
  bool ready() const { return ready_; }
  bool aborted() const { return aborted_; }
  // A plan is running on the worker thread.
  bool planning() const { return planning_; }
  const lcmt_timestamped_saved_traj& reference() const { return reference_; }

 private:
  void Hold(const VectorXd& q, double time);
  void Reject(const std::string& reason, const VectorXd& q, double time);
  JointRepositionPlanner planner_;  // used only by the worker thread
  RepositionParams params_;
  std::optional<double> rod_support_height_;  // palm or table top in world z
  VectorXd target_, rejected_;
  Eigen::Vector3d initial_cube_position_;
  Eigen::Quaterniond initial_cube_orientation_;
  JointRepositionPlanner::Path path_;
  double start_{0};               // time the published path starts
  double settled_since_{-1};      // s; < 0: moving
  bool moving_{false}, ready_{false}, aborted_{false};
  bool pending_{false};           // target_ awaits planning
  bool planning_{false};          // plan_ is running
  int generation_{0}, plan_generation_{0};  // a plan for a dropped request is discarded
  VectorXd plan_start_, plan_cube_;  // the running plan's start and cube (saved on rejection)
  lcmt_timestamped_saved_traj reference_{};
  // Declared after planner_: destroyed (joined) before it.
  std::future<JointRepositionPlanner::Path> plan_;
};

// Joint position (and velocity) targets for the joint controller; times are
// absolute (s).
// v: 20 x samples (empty: forward differences of q).
lcmt_timestamped_saved_traj JointPathMessage(const VectorXd& times,
                                             const MatrixXd& q, double stamp,
                                             const MatrixXd& v = MatrixXd());

}  // namespace dairlib::wuji
