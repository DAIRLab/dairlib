#pragma once

// Fingertip-only planning model for Wuji: each fingertip is a floating,
// gravity-free sphere with XYZ force actuation. Only fingertip/cube and
// cube/palm contacts are modeled. The OSC maps the planned fingertip motion
// and forces back onto the articulated hand.

#include <array>
#include <map>
#include <memory>
#include <set>
#include <string>
#include <vector>

#include "examples/wuji/wuji_utils.h"

#include "drake/geometry/scene_graph_inspector.h"
#include "drake/systems/framework/diagram.h"

namespace dairlib::wuji {

// A sphere fixed to a distal link. At the initial grasp it is tangent to the
// real distal mesh at that link's closest point to the cube, lying inside the
// link, so the sphere touches the cube where the real pad does.
struct FingertipSphere {
  std::string body;
  Vector3d center;  // In the distal body frame.
  double radius;
};
// Per finger, a sphere on its distal link fitted to the link's collision mesh
// (convex hull) for contact normals within 45 degrees of its contact in the
// designed grasp (settings.initial_q, settings.initial_cube): one radius
// shared by all five (4-15 mm) and each center minimize the sum over fingers
// of the largest gap between the hull's and the sphere's extent along those
// normals. `radius` only seeds the grasp-contact tangent.
std::array<FingertipSphere, 5> FingertipSpheres(const Settings& settings,
                                                double radius = kTipRadius);
// Vertices of an OBJ file.
std::vector<Vector3d> ObjVertices(const std::string& path);

// Kinematics of the five sphere centers on the articulated hand.
class FingertipKinematics {
 public:
  FingertipKinematics(const Settings& settings,
                      const std::array<FingertipSphere, 5>& spheres);
  VectorXd Positions(const VectorXd& q);                       // 15
  VectorXd Velocities(const VectorXd& q, const VectorXd& v);   // 15
  MatrixXd Jacobian(const VectorXd& q);                        // 15 x 20
  // [15 tip positions, 7 cube pose, 15 tip velocities, 6 cube velocities].
  VectorXd State(const VectorXd& q, const VectorXd& v, const VectorXd& cube);
  // Per-finger damped least-squares IK on that finger's four joints, joint
  // limits only. Returns the final position error.
  double FingerIk(int finger, const Vector3d& target, VectorXd* q);
  Plant plant{0.0};
  std::unique_ptr<Context> context;
  VectorXd lower, upper;
  double radius;  // The tip spheres' (shared) radius.

 private:
  std::array<const drake::multibody::RigidBody<double>*, 5> bodies_;
  std::array<Vector3d, 5> centers_;
};

// Clearance between one finger and the cube using the real URDF collision
// geometry. Ok(f, q, cube_pose): every link of finger f other than its distal
// is > link_margin from the cube box, and the distal penetrates by < 1 mm.
class FingerCubeClearance {
 public:
  // Non-distal links must stay > `link_margin` (m) from the cube (the
  // thumb's: out of it).
  explicit FingerCubeClearance(const Settings& settings,
                               double link_margin = 1e-3);
  bool Ok(int f, const VectorXd& q, const VectorXd& cube_pose);
  // Smallest signed distance from any link of finger f to the cube.
  double Distance(int f, const VectorXd& q, const VectorXd& cube_pose);

 private:
  std::unique_ptr<drake::systems::Diagram<double>> diagram_;
  std::unique_ptr<Context> root_;
  Plant* plant_;
  Index hand_, cube_;
  drake::geometry::GeometryId cube_box_;
  double link_margin_;
  // Per finger: (geometry, is_distal).
  std::array<std::vector<std::pair<drake::geometry::GeometryId, bool>>, 5> links_;
};

// Keeps different fingers' links apart (the thumb must not slide under the
// other fingers). Pairs: every thumb link against every link of the other
// fingers, and the outer (middle/distal) links of the other fingers against
// each other. A pair within `margin` at settings.initial_q keeps that
// clearance less 0.5 mm; pairs touching there are left out.
class FingerSeparation {
 public:
  FingerSeparation(const Settings& settings, double margin);
  // Rows a, bounds b of a . vdot >= b for the closest (at most `rows`) pairs
  // within `activation` (m): the distance predicted `horizon` (s) ahead,
  // d + h n.(J_A - J_B)(v + h vdot / 2), stays >= margin. Returns the count.
  int Constraints(const VectorXd& q, const VectorXd& v, double activation,
                  double horizon, int rows, MatrixXd* a, VectorXd* b);
  // Smallest distance between included pairs (m), and the link names.
  double Closest(const VectorXd& q, std::string* names = nullptr);

 private:
  std::unique_ptr<drake::systems::Diagram<double>> diagram_;
  std::unique_ptr<Context> root_;
  Plant* plant_;
  const drake::geometry::SceneGraphInspector<double>* inspector_;
  double margin_;
  std::set<drake::SortedPair<drake::geometry::GeometryId>> pairs_;
  std::map<drake::SortedPair<drake::geometry::GeometryId>, double> margins_;
};

// settings.initial_q with each fingertip sphere moved `standoff` (m) straight
// away from the initial cube (per-finger IK, joint limits only), so the
// fingers start near the cube without touching it (less where joint limits
// block it). `spheres` must come from
// the original grasp.
VectorXd StandoffPosture(const Settings& settings,
                         const std::array<FingertipSphere, 5>& spheres,
                         double standoff);

// Per-finger axis-aligned boxes around the initial sphere centers whose eight
// corners are all reachable by FingerIk within joint limits. Returned as
// end_effector_workspace_limits rows [axis(3), lower, upper].
std::vector<std::vector<VectorXd>> FingertipWorkspace(
    FingertipKinematics* kinematics, const VectorXd& initial_q,
    double max_reach = .03);

// Per-finger workspace boxes, as returned by FingertipWorkspace.
using FingertipLimits = std::vector<std::vector<VectorXd>>;

// Fixed per-finger axis-aligned boxes spanning each finger's range of motion
// near the cube with the fingers curled: the bounds of the tips of `samples`
// uniformly sampled postures of each finger (forward kinematics),
// `joint_margin` inside the joint limits with the last two joints >= 0
// (curled in, as the OSC's curl floor) plus that margin, so a placed finger
// has slack to press with, within the band `z_band` about the center height
// of the cube at `cube_pose` and within `cube_reach` of its sides
// (horizontally, in the cube frame). Rows as FingertipWorkspace.
FingertipLimits CurledTipBoxes(FingertipKinematics* kinematics,
                               const VectorXd& seed_q, const VectorXd& cube_pose,
                               double z_band, double joint_margin = .15,
                               double cube_reach = .03, int samples = 400000);

// Adds the five floating tip spheres (3 prismatic joints each, welded at the
// world origin so joint positions are world coordinates), the cube, and the
// LCS palm box/corner proxies to an unfinalized plant. With `limits`, the tip
// joints use those boxes as joint limits; otherwise +/-0.3 m. Returns the
// contact groups: one sphere/cube pair per finger, then the palm pairs.
ContactGroups AddFingertipScene(Plant* plant, SceneGraph* scene_graph,
                                const Settings& settings,
                                const std::array<FingertipSphere, 5>& spheres,
                                double tip_mass,
                                const FingertipLimits* limits = nullptr);

// LCS plant: five floating spheres (3 prismatic joints each, welded at the
// world origin so joint positions are world coordinates), the cube, and the
// LCS palm (settings.lcs_palm)/corner contacts. Groups: one sphere/cube pair
// per finger, then every corner/palm-geometry pair; resolve [1, 1, 1, 1, 1, 8]
// (the eight closest).
class FingertipLcsModel {
 public:
  FingertipLcsModel(const Settings& settings,
                    const std::array<FingertipSphere, 5>& spheres,
                    double tip_mass = .001,
                    const FingertipLimits* limits = nullptr);
  Plant* plant;
  std::unique_ptr<drake::systems::Diagram<double>> diagram;
  std::unique_ptr<Context> root_context;
  Context* context;
  std::unique_ptr<drake::multibody::MultibodyPlant<drake::AutoDiffXd>> autodiff;
  std::unique_ptr<drake::systems::Context<drake::AutoDiffXd>> ad_context;
  ContactGroups pairs;
};
}  // namespace dairlib::wuji
