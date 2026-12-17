// Prints where wuji_visualizer --cube_pose_edit (and wuji_sim
// --start_pose_from_visualizer) would put the cube for a slider pose: the
// object pose [qw qx qy qz x y z] on one line, 7 numbers. The slider pose
// comes from --pose_file (a cube_pose_default.yaml: x_mm, y_mm, roll_deg,
// pitch_deg, yaw_deg); empty: the task's parameters/cube_pose_default.yaml.
// A pose at the task's start (sim_params q_init_objects' x, y, no turn) is
// that start itself, as in the visualizer. Used by the C3 inspector's push-up
// driver for its goal (examples/c3_inspector/wuji_cube_push_up.pmd).
#include <cstdio>
#include <filesystem>
#include <string>

#include <gflags/gflags.h>

#include "drake/common/yaml/yaml_io.h"
#include "examples/wuji/wuji_cube_placement.h"
#include "examples/wuji/wuji_task.h"
#include "examples/wuji/wuji_utils.h"

DEFINE_string(task, "cube/palm_up", "Wuji task folder (examples/wuji/<task>)");
DEFINE_string(hand, "right", "left or right hand");
DEFINE_bool(glove_covers, true, "Padded hand (as the visualizer's --glove_covers)");
DEFINE_string(pose_file, "",
              "Slider pose file (x_mm, y_mm, roll_deg, pitch_deg, yaw_deg); "
              "empty: the task's parameters/cube_pose_default.yaml");
DEFINE_double(edit_drop, .0005, "As wuji_visualizer / wuji_sim --edit_drop (m)");

namespace dairlib::wuji {
namespace {
struct SliderPose {
  double x_mm{}, y_mm{}, roll_deg{}, pitch_deg{}, yaw_deg{};
  template <typename Archive>
  void Serialize(Archive* a) {
    a->Visit(DRAKE_NVP(x_mm));
    a->Visit(DRAKE_NVP(y_mm));
    a->Visit(DRAKE_NVP(roll_deg));
    a->Visit(DRAKE_NVP(pitch_deg));
    a->Visit(DRAKE_NVP(yaw_deg));
  }
};

int DoMain(int argc, char** argv) {
  gflags::ParseCommandLineFlags(&argc, &argv, true);
  Settings settings(FLAGS_hand);
  UseTask(FLAGS_task, &settings);
  SetGloveCovers(FLAGS_glove_covers);
  const std::string file = !FLAGS_pose_file.empty()
                               ? FLAGS_pose_file
                               : "examples/wuji/" + FLAGS_task + "/parameters/cube_pose_default.yaml";
  Eigen::VectorXd pose = settings.initial_cube;
  if (std::filesystem::exists(file)) {
    const auto p = drake::yaml::LoadYamlFile<SliderPose>(file);
    // The visualizer's sliders step 0.5 mm and 1 deg; the task start is the
    // sim_params start itself.
    const bool at_start = std::abs(p.x_mm - 1e3 * settings.initial_cube[4]) < .25 &&
                          std::abs(p.y_mm - 1e3 * settings.initial_cube[5]) < .25 &&
                          p.roll_deg == 0 && p.pitch_deg == 0 && p.yaw_deg == 0;
    if (!at_start) {
      const auto placed = CubePlacer(settings).Place(1e-3 * p.x_mm, 1e-3 * p.y_mm, p.roll_deg,
                                                     p.pitch_deg, p.yaw_deg, FLAGS_edit_drop);
      if (!placed) {
        std::fprintf(stderr, "wuji_cube_place: (%.1f, %.1f) mm is not over the palm\n", p.x_mm,
                     p.y_mm);
        return 1;
      }
      pose = *placed;
    }
  }
  for (int i = 0; i < 7; ++i) std::printf(i ? " %.7f" : "%.7f", pose[i]);
  std::printf("\n");
  return 0;
}
}  // namespace
}  // namespace dairlib::wuji

int main(int argc, char** argv) { return dairlib::wuji::DoMain(argc, argv); }
