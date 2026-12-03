#pragma once

#include <chrono>
#include <cstdio>
#include <memory>
#include <string>
#include <vector>

#include <gflags/gflags.h>

#include "drake/geometry/meshcat.h"

// Set by a visualizer's --figure_mode flag (defined in
// meshcat_figure_controls.cc together with the other --figure_* flags).
DECLARE_bool(figure_mode);

namespace dairlib::systems {

// Figure mode for a Meshcat visualizer: figures of a running (or frozen)
// experiment.
//
// It opens the Meshcat page in its own Chrome window (the "figure window",
// systems/visualization/meshcat_figure_browser.py). In that window the Scene
// panel's visibility checkboxes belong to the user: once clicked, nothing the
// visualizer draws or hides changes them. Captures render that window's view.
//
// Meshcat GUI controls (they reach every browser):
//  - "object alpha" sets the opacity of the object(s),
//  - "goal alpha" (when goal paths are given) the opacity of the goal drawing,
//  - "white background" shows and captures a white world background instead
//    of the gradient (--figure_white_background starts with it),
//  - "freeze / resume experiment" (key F) stops or continues the experiment
//    processes named by --figure_freeze_procs (freeze_experiment.py),
//  - "capture figure" (key C) saves the figure window's view as a
//    --figure_width x --figure_height PNG in --figure_dir, without the grid and
//    axes.
class MeshcatFigureControls {
 public:
  // `name` prefixes the figure file names; `object_paths` are the Meshcat
  // paths the object alpha slider applies to, `goal_paths` those of the goal
  // alpha slider; `hidden_paths` start hidden (see ApplyInitialVisibility).
  MeshcatFigureControls(std::shared_ptr<drake::geometry::Meshcat> meshcat,
                        std::string name, std::vector<std::string> object_paths,
                        std::vector<std::string> goal_paths = {},
                        std::vector<std::string> hidden_paths = {});
  ~MeshcatFigureControls();

  // Polls the GUI. Rate limited internally, so it may be called on every
  // iteration of a visualizer loop.
  void Poll();

  // Hides the `hidden_paths`. Called once at construction; call it again
  // after deleting one of them (a deleted path is drawn again visible). A
  // checkbox the user has clicked in the figure window is unaffected.
  void ApplyInitialVisibility();

 private:
  void ApplyAlpha();
  void ApplyBackground();
  void ToggleFreeze();
  void StartBrowser();
  void Capture();

  std::shared_ptr<drake::geometry::Meshcat> meshcat_;
  const std::string name_;
  const std::vector<std::string> object_paths_;
  const std::vector<std::string> goal_paths_;
  const std::vector<std::string> hidden_paths_;
  std::vector<std::string> freeze_procs_;
  std::string figure_dir_;
  FILE* browser_ = nullptr;  // meshcat_figure_browser.py's stdin.
  double alpha_ = 1;
  double goal_alpha_ = 1;
  bool white_background_ = false;
  int freeze_clicks_ = 0;
  int capture_clicks_ = 0;
  int captures_ = 0;
  std::chrono::steady_clock::time_point last_poll_{};
  std::chrono::steady_clock::time_point last_reassert_{};
};

}  // namespace dairlib::systems
