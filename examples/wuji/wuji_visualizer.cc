#include <gflags/gflags.h>

#include "dairlib/lcmt_object_state.hpp"
#include "dairlib/lcmt_robot_output.hpp"
#include "examples/sampling_c3/parameter_headers/visualizer_params.h"
#include "examples/wuji/wuji_common.h"

#include "drake/geometry/meshcat_visualizer.h"
#include "drake/lcm/drake_lcm.h"
DEFINE_string(hand, "right", "left or right hand");
DEFINE_string(lcm_url, "udpm://239.255.76.67:7667?ttl=0", "LCM URL");
int main(int argc, char** argv) {
  gflags::ParseCommandLineFlags(&argc, &argv, true);
  using namespace dairlib;
  using namespace dairlib::wuji;
  const Settings s(FLAGS_hand);
  const auto vis =
      Load<SamplingC3VisualizerParams>(s.controller.vis_params_file);
  std::string hand_path = vis.ee_vis_model;
  const auto token = hand_path.find("{hand}");
  if (token != std::string::npos) hand_path.replace(token, 6, s.hand);
  HandModel model(s, true, hand_path, vis.object_vis_models.at(0));
  DRAKE_THROW_UNLESS(
      !vis.visualize_c3_workspace && !vis.visualize_center_of_mass_plan_curr &&
      !vis.visualize_c3_forces_curr &&
      !vis.visualize_center_of_mass_plan_best &&
      !vis.visualize_c3_forces_best && !vis.visualize_is_c3_mode &&
      !vis.visualize_sample_locations && !vis.visualize_sample_buffer &&
      !vis.visualize_execution_plan && !vis.visualize_c3_plan_curr &&
      !vis.visualize_c3_plan_best);
  drake::geometry::MeshcatParams mp;
  mp.port = Load<MeshcatSettings>(s.controller.vis_params_file).meshcat_port;
  auto meshcat = std::make_shared<drake::geometry::Meshcat>(mp);
  meshcat->SetCameraPose(vis.camera_pose, vis.camera_target);
  drake::geometry::MeshcatVisualizerParams params;
  params.publish_period = 1 / vis.visualizer_publish_rate;
  drake::geometry::MeshcatVisualizer<double> visualizer(meshcat, params);
  auto context = visualizer.CreateDefaultContext();
  drake::lcm::DrakeLcm bus(FLAGS_lcm_url);
  double last = -1;
  drake::lcm::Subscribe<lcmt_object_state>(
      &bus, s.channels.object_state_channels.at(0), [&](const auto& m) {
        if (m.num_positions == 7)
          model.SetCube(Eigen::Map<const VectorXd>(m.position.data(), 7));
      });
  drake::lcm::Subscribe<lcmt_robot_output>(
      &bus, s.channels.wuji_state_channel, [&](const auto& m) {
        const double t = m.utime * 1e-6;
        if (m.num_positions != 20 || !vis.visualize_c3_state ||
            t - last < params.publish_period)
          return;
        model.SetState(Eigen::Map<const VectorXd>(m.position.data(), 20));
        const auto& query =
            model.scene_graph->get_query_output_port()
                .Eval<drake::geometry::QueryObject<double>>(
                    model.scene_graph->GetMyContextFromRoot(*model.context));
        visualizer.query_object_input_port().FixValue(context.get(), query);
        context->SetTime(t);
        visualizer.ForcedPublish(*context);
        last = t;
      });
  std::cout << meshcat->web_url() << std::endl;
  while (true) bus.HandleSubscriptions(100);
}
