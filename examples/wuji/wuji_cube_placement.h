#pragma once

#include <memory>
#include <optional>

#include <Eigen/Dense>

#include "examples/wuji/wuji_utils.h"

namespace dairlib::wuji {

// Places the object at a world x, y and orientation with its height locked to
// where it first touches the palm (the wrist and, with the glove covers, its
// pads' contact pieces), the hand at settings.initial_q; the fingers are
// ignored. Shared by wuji_sim (cube pose edits, the start pose) and
// wuji_visualizer --cube_pose_edit (the preview while no sim runs), so both
// put the cube at the same height. Uses the process's SetGloveCovers.
class CubePlacer {
 public:
  // coarse_object: the object's contact hull <mesh>_sim.obj when it exists
  // (wuji_sim --coarse_object).
  CubePlacer(const Settings& settings, bool coarse_object = true);
  ~CubePlacer();
  // The object's pose [qw qx qy qz x y z]: at x, y (m), the start orientation
  // (settings.initial_cube) turned by roll, pitch, yaw (deg, world axes about
  // its center), resting on the palm plus `drop` (m). Empty if it is not over
  // the palm (it touches at 3 cm above the start height or not 10 cm lower).
  std::optional<Eigen::VectorXd> Place(double x, double y, double roll_deg,
                                       double pitch_deg, double yaw_deg,
                                       double drop) const;

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

// The visualizer's start pose for the next sim (--cube_pose_edit; wuji_sim
// --start_pose_from_visualizer). lcmt_c3_state, published at 10 Hz while the
// sliders are off their start values: state = [x (m), y (m), roll, pitch, yaw
// (deg)], then, once the fingers' IK is done, the cube pose (7) and the hand
// posture (20).
inline constexpr char kSimStartPoseChannel[] = "WUJI_SIM_START_POSE";

}  // namespace dairlib::wuji
