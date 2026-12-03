#pragma once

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
  double speed{.3};             // rad/s, the fastest joint's top speed
  double acceleration{1.};      // rad/s^2, its acceleration limit
  double margin{.002};          // m, clearance while moving between postures
  double clearance{-.0005};     // m, minimum signed distance at the target
  double step{.05};             // rad, largest joint change between knots
  double sample{.02};           // s, spacing of the published path samples
  double lead{.03};             // rad: the path slows once a joint lags its
                                // reference by more than this and stops at 2x
  double tolerance{.05};        // rad, ready when every joint is this close
  double settled_velocity{.1};  // rad/s, ...and slower than this
  double timeout_margin{4};     // s past the path's end before giving up
  double budget{4};             // s of planning before rejecting the request
};

// Collision-free inverse kinematics on the simulator's geometry (URDF link
// meshes and the cube box). A plan has three phases, each starting and
// ending at rest with a trapezoidal speed profile (`speed`, `acceleration`,
// every joint):
//  1. retract: a straight move from the measured posture to the closest one
//     whose free pairs (all but the support contacts) are `margin` apart;
//     pairs already closer may not get deeper on the way;
//  2. transfer: to the retracted target, every knot and segment keeping
//     `margin` (straight joint-space line, colliding knots projected out,
//     colliding segments repaired with projected midpoints); if no such path
//     exists, `margin` / 2 is tried, then paths through random detour
//     postures at `margin` / 2 until the budget runs out;
//  3. approach: a straight move into the target, the closest posture to the
//     request with `clearance` (pairs closer at the target may only close in
//     from the retracted side).
// Support contacts (palm and first links against the cube) may not get more
// than 1 mm deeper than at the start (or than `clearance`). Pairs that already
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
  // Appends knots from a (excluded) to b: b itself when the segment is clear,
  // else via projected midpoints, at most four levels deep.
  bool Connect(const VectorXd& a, const VectorXd& b, double bound, int depth,
               std::vector<VectorXd>* knots);
  // Appends a path from a (excluded) to b keeping margin: the straight
  // line in `step` knots, colliding knots projected, segments repaired.
  bool Line(const VectorXd& a, const VectorXd& b, double margin, double step,
            std::vector<VectorXd>* knots, std::string* error);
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

// Per-update state machine for the LLM controllers: plans to each new target,
// publishes the path (or a hold) for the joint-PD executor, and reports ready
// once the hand settles at the target, or aborted when planning fails or the
// move times out (the shared query then asks the LLM again). An aborted
// target is ignored until a different one arrives. The path advances with
// time only while every joint tracks it: progress slows when the largest
// joint lag exceeds `lead` and stops at twice that, so a blocked finger never
// builds up a large error that it releases at once.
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
  const lcmt_timestamped_saved_traj& reference() const { return reference_; }

 private:
  void Hold(const VectorXd& q, double time);
  JointRepositionPlanner planner_;
  RepositionParams params_;
  void Publish(double time, double rate);
  VectorXd target_, rejected_;
  JointRepositionPlanner::Path path_;
  double progress_{0}, last_{0};  // s along path_, time of the last update
  double start_{0}, end_{0};
  bool moving_{false}, ready_{false}, aborted_{false};
  bool pending_{false};  // target_ awaits planning
  lcmt_timestamped_saved_traj reference_{};
};

// Joint position (and velocity) targets for the joint-PD executor; times are
// absolute (s).
// v: 20 x samples (empty: forward differences of q).
lcmt_timestamped_saved_traj JointPathMessage(const VectorXd& times,
                                             const MatrixXd& q, double stamp,
                                             const MatrixXd& v = MatrixXd());

}  // namespace dairlib::wuji
