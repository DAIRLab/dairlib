#pragma once

#include <optional>

#include "examples/wuji/wuji_utils.h"

namespace dairlib::wuji {
// The object/scene task folders, examples/wuji/<object>/<scene>/ with object
// cube, jack or rod and scene palm_up or palm_down (e.g. --task=jack/palm_up).
// Each owns a complete parameters/ directory, the LLM prompts and the procman
// files; the binaries and query scripts are shared (as trifinger_LLM's tasks).
// parameters/task_params.yaml holds what is not a sampling_c3 parameter:
struct TaskParams {
  std::string object;  // cube, jack or rod
  std::string scene;   // palm_up or palm_down
  // palm_down: the hand's world pose (applied before the calibrated mount, as
  // the table scene's SetHandWorldPose); the table top is world z = 0.
  Vector3d hand_xyz{0, 0, 0}, hand_rpy{0, 0, 0};
  // LCS environment: Settings::lcs_palm (tiles, table, ...),
  // Settings::lcs_cube_palm (mesh or spheres; jack and rod: their
  // ObjectContactSpheres), Settings::lcs_cube_edge_spheres (cube only),
  // Settings::cube_max_dx and Settings::palm_contact_spread_distance.
  std::string lcs_palm, lcs_object_palm;
  bool lcs_cube_edge_spheres{false};
  double cube_max_dx{-1}, palm_contact_spread_distance{-1};
  // Settings::cube_max_dy; absent: -1 (off).
  std::optional<double> cube_max_dy;
  // Settings::cube_min_y (world, m); absent: off.
  std::optional<double> cube_min_y;
  // Rod: world XY displacement from the start pose (m).
  double rod_goal_dx{0};
  std::optional<double> rod_goal_dy;
  // Jack: the goal center's world XY (m); absent, the start center's XY.
  std::optional<Eigen::Vector2d> goal_xy;
  // Cube: the goal is the start turned by this about world z (degrees), at
  // the start center; absent, a random axis-aligned orientation.
  std::optional<double> cube_goal_yaw_deg;
  // Palm up, LCS only (Settings::palm_skirt_*): the palm tiles within this
  // inset (m) of the palm's +-x edges are replaced by slabs sloping down and
  // outward at palm_skirt_angle_deg; absent or negative: off.
  std::optional<double> palm_skirt_inset, palm_skirt_angle_deg;
  template <class A>
  void Serialize(A* a) {
    a->Visit(DRAKE_NVP(object));
    a->Visit(DRAKE_NVP(scene));
    a->Visit(DRAKE_NVP(hand_xyz));
    a->Visit(DRAKE_NVP(hand_rpy));
    a->Visit(DRAKE_NVP(lcs_palm));
    a->Visit(DRAKE_NVP(lcs_object_palm));
    a->Visit(DRAKE_NVP(lcs_cube_edge_spheres));
    a->Visit(DRAKE_NVP(cube_max_dx));
    a->Visit(DRAKE_NVP(cube_max_dy));
    a->Visit(DRAKE_NVP(cube_min_y));
    a->Visit(DRAKE_NVP(palm_contact_spread_distance));
    a->Visit(DRAKE_NVP(rod_goal_dx));
    a->Visit(DRAKE_NVP(rod_goal_dy));
    a->Visit(DRAKE_NVP(goal_xy));
    a->Visit(DRAKE_NVP(cube_goal_yaw_deg));
    a->Visit(DRAKE_NVP(palm_skirt_inset));
    a->Visit(DRAKE_NVP(palm_skirt_angle_deg));
  }
};
// "examples/wuji/<task>/".
std::string TaskRoot(const std::string& task);
TaskParams LoadTaskParams(const std::string& task);
// Replace every parameter file's contents with the task folder's
// (sampling_c3_controller_params.yaml and the files it names: C3 options,
// goal, progress, sim, OSC, channels, ...), and set the scene from
// task_params.yaml: the object (its model in sim_params / the controller
// params), the start (sim_params' q_init_wuji and q_init_objects), the hand
// pose and table (palm_down), and the LCS environment contacts. Call after
// any other settings change (UseGrasp, LCS flags): it overrides them. Right
// hand only. The final goal stays the goal params' fixed target, centered on
// the start; SetTaskFinalGoal draws the task's goal.
void UseTask(const std::string& task, Settings* settings);
// The task's final goal, into goal_params.fixed_target_{orientations,
// positions}[0] (printed). seed < 0: a random seed.
// - cube: the start turned by task_params' cube_goal_yaw_deg about world z;
//   absent, a random axis-aligned orientation (every cube axis parallel to
//   a world axis: one of the 24) other than the start's. At the start center.
// - jack: trifinger_LLM/jack's draw (sampling_c3 kNominalOrientationsJack):
//   one of the eight stable orientations, excluding the start's support,
//   with a random world yaw, at task_params' goal_xy (else the start
//   center's XY; no random offset), at the start height.
// - rod: the start pose moved by task_params' rod_goal_dx and rod_goal_dy.
void SetTaskFinalGoal(Settings* settings, int seed);
}  // namespace dairlib::wuji
