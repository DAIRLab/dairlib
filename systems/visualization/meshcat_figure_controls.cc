#include "systems/visualization/meshcat_figure_controls.h"

#include <csignal>
#include <cstdlib>
#include <ctime>
#include <filesystem>
#include <iostream>
#include <sstream>

DEFINE_bool(figure_mode, false,
            "Figure mode: draw every visualizer option, open a figure window "
            "whose Scene checkboxes show and hide them, set the object's "
            "alpha, freeze the experiment and capture grid-free figures.");
DEFINE_bool(figure_headless, false,
            "Figure mode: run the figure window headless (tests, machines "
            "without a display).");
DEFINE_string(figure_dir, "",
              "Directory for captured figures (default ~/figures/<task>).");
DEFINE_double(figure_goal_alpha, 0.5,
              "Initial opacity of the goal drawing (the 'goal alpha' slider).");
DEFINE_bool(figure_white_background, false,
            "Figure mode: start with a white world background (the 'white "
            "background' slider), in the view and in captures.");
DEFINE_int32(figure_width, 1920, "Captured figure width in pixels.");
DEFINE_int32(figure_height, 1080, "Captured figure height in pixels.");
DEFINE_int32(figure_supersample, 2,
             "Render figures at this multiple of their size and downsample, "
             "for smoother edges.");
DEFINE_string(figure_freeze_procs, "",
              "Comma-separated program paths (or path suffixes) that the "
              "'freeze / resume experiment' button stops and continues; see "
              "systems/visualization/freeze_experiment.py.");

namespace dairlib::systems {
namespace {

constexpr char kFreezeButton[] = "freeze / resume experiment";
constexpr char kCaptureButton[] = "capture figure";
constexpr char kAlphaSlider[] = "object alpha";
constexpr char kGoalAlphaSlider[] = "goal alpha";
constexpr char kBackgroundSlider[] = "white background";
constexpr char kFreezeScript[] = "systems/visualization/freeze_experiment.py";
constexpr char kBrowserScript[] =
    "systems/visualization/meshcat_figure_browser.py";

std::string Quote(const std::string& s) {
  std::string quoted = "'";
  for (const char c : s) {
    if (c == '\'')
      quoted += "'\\''";
    else
      quoted += c;
  }
  return quoted + "'";
}

// A JSON string literal.
std::string Json(const std::string& s) {
  std::string quoted = "\"";
  for (const char c : s) {
    if (c == '"' || c == '\\') quoted += '\\';
    quoted += c;
  }
  return quoted + "\"";
}

std::vector<std::string> SplitCommas(const std::string& list) {
  std::vector<std::string> items;
  std::stringstream stream(list);
  std::string item;
  while (std::getline(stream, item, ','))
    if (!item.empty()) items.push_back(item);
  return items;
}

}  // namespace

MeshcatFigureControls::MeshcatFigureControls(
    std::shared_ptr<drake::geometry::Meshcat> meshcat, std::string name,
    std::vector<std::string> object_paths, std::vector<std::string> goal_paths,
    std::vector<std::string> hidden_paths)
    : meshcat_(std::move(meshcat)),
      name_(std::move(name)),
      object_paths_(std::move(object_paths)),
      goal_paths_(std::move(goal_paths)),
      hidden_paths_(std::move(hidden_paths)),
      freeze_procs_(SplitCommas(FLAGS_figure_freeze_procs)) {
  figure_dir_ = FLAGS_figure_dir;
  if (figure_dir_.empty()) {
    const char* home = std::getenv("HOME");
    figure_dir_ = std::string(home ? home : ".") + "/figures/" + name_;
  }
  if (!freeze_procs_.empty()) meshcat_->AddButton(kFreezeButton, "KeyF");
  meshcat_->AddButton(kCaptureButton, "KeyC");
  meshcat_->AddSlider(kAlphaSlider, 0.05, 1, 0.05, alpha_);
  if (!goal_paths_.empty()) {
    goal_alpha_ = FLAGS_figure_goal_alpha;
    meshcat_->AddSlider(kGoalAlphaSlider, 0.05, 1, 0.05, goal_alpha_);
  }
  white_background_ = FLAGS_figure_white_background;
  meshcat_->AddSlider(kBackgroundSlider, 0, 1, 1, white_background_);
  ApplyBackground();
  ApplyInitialVisibility();
  ApplyAlpha();
  // A figure window that exits must not take the visualizer with it.
  std::signal(SIGPIPE, SIG_IGN);
  StartBrowser();
  std::cout << "\n[figure mode] Use the figure window (" << meshcat_->web_url()
            << "): its Scene checkboxes stay as you set them, and captures "
               "show its view. Figures go to "
            << figure_dir_ << "\n"
            << std::endl;
}

MeshcatFigureControls::~MeshcatFigureControls() {
  if (browser_) pclose(browser_);
}

void MeshcatFigureControls::StartBrowser() {
  std::string command = std::string("python3 ") + kBrowserScript + " --url " +
                        Quote(meshcat_->web_url());
  if (FLAGS_figure_headless) command += " --headless";
  browser_ = popen(command.c_str(), "w");
  if (!browser_)
    std::cerr << "[figure mode] could not start " << kBrowserScript
              << std::endl;
}

void MeshcatFigureControls::Poll() {
  const auto now = std::chrono::steady_clock::now();
  if (now - last_poll_ < std::chrono::milliseconds(50)) return;
  last_poll_ = now;

  const double alpha = meshcat_->GetSliderValue(kAlphaSlider);
  const double goal_alpha =
      goal_paths_.empty() ? 1 : meshcat_->GetSliderValue(kGoalAlphaSlider);
  const bool alpha_changed = alpha != alpha_ || goal_alpha != goal_alpha_;
  alpha_ = alpha;
  goal_alpha_ = goal_alpha;
  const bool white = meshcat_->GetSliderValue(kBackgroundSlider) > .5;
  if (white != white_background_) {
    white_background_ = white;
    ApplyBackground();
  }
  // A MeshcatVisualizer sets its geometries' opacity on its first draw, after
  // the object paths' opacity was set: re-assert it while it is not 1.
  const bool reassert = now - last_reassert_ > std::chrono::milliseconds(500);
  if (reassert) last_reassert_ = now;
  if (alpha_changed || (reassert && (alpha_ < 1 || goal_alpha_ < 1)))
    ApplyAlpha();

  if (!freeze_procs_.empty()) {
    const int clicks = meshcat_->GetButtonClicks(kFreezeButton);
    if (clicks != freeze_clicks_) {
      freeze_clicks_ = clicks;
      ToggleFreeze();
    }
  }
  const int clicks = meshcat_->GetButtonClicks(kCaptureButton);
  if (clicks != capture_clicks_) {
    capture_clicks_ = clicks;
    Capture();
  }
}

void MeshcatFigureControls::ApplyInitialVisibility() {
  for (const auto& path : hidden_paths_)
    meshcat_->SetProperty(path, "visible", false);
}

void MeshcatFigureControls::ApplyAlpha() {
  for (const auto& path : object_paths_)
    meshcat_->SetProperty(path, "modulated_opacity", alpha_);
  for (const auto& path : goal_paths_)
    meshcat_->SetProperty(path, "modulated_opacity", goal_alpha_);
}

void MeshcatFigureControls::ApplyBackground() {
  // Without the gradient background Meshcat draws on white.
  meshcat_->SetProperty("/Background", "visible", !white_background_);
}

void MeshcatFigureControls::ToggleFreeze() {
  std::string command = std::string("python3 ") + kFreezeScript + " toggle";
  for (const auto& proc : freeze_procs_) command += " " + Quote(proc);
  if (std::system(command.c_str()) != 0)
    std::cerr << "[figure mode] freeze_experiment.py failed" << std::endl;
}

void MeshcatFigureControls::Capture() {
  std::filesystem::create_directories(figure_dir_);
  char stamp[32];
  const std::time_t time = std::time(nullptr);
  std::strftime(stamp, sizeof(stamp), "%Y%m%d_%H%M%S", std::localtime(&time));
  const std::string output = figure_dir_ + "/" + name_ + "_" + stamp + "_" +
                             std::to_string(captures_++) + ".png";
  std::ostringstream request;
  request << "{\"output\": " << Json(output)
          << ", \"width\": " << FLAGS_figure_width
          << ", \"height\": " << FLAGS_figure_height
          << ", \"supersample\": " << FLAGS_figure_supersample
          << ", \"white\": " << (white_background_ ? "true" : "false")
          << "}\n";
  // The figure window renders in the background; the visualizer keeps
  // serving Meshcat meanwhile.
  for (int attempt = 0; attempt < 2; ++attempt) {
    if (browser_ && std::fputs(request.str().c_str(), browser_) >= 0 &&
        std::fflush(browser_) == 0) {
      std::cout << "[figure mode] capturing " << output << std::endl;
      return;
    }
    // The figure browser script exited: start it again.
    if (browser_) pclose(browser_);
    StartBrowser();
  }
  std::cerr << "[figure mode] could not reach " << kBrowserScript << std::endl;
}

}  // namespace dairlib::systems
