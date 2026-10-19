#include <gflags/gflags.h>

#include "dairlib/lcmt_c3_state.hpp"
#include "dairlib/lcmt_object_state.hpp"
#include "dairlib/lcmt_robot_output.hpp"
#include "examples/sampling_c3/parameter_headers/visualizer_params.h"
#include "examples/wuji/wuji_common.h"
#include "examples/wuji/wuji_sim_systems.h"

#include "drake/geometry/meshcat_visualizer.h"
#include "drake/lcm/drake_lcm.h"
#include "drake/multibody/parsing/parser.h"
#include "drake/systems/analysis/simulator.h"
#include "drake/systems/framework/diagram_builder.h"
DEFINE_string(hand, "right", "left or right hand");
DEFINE_string(lcm_url, "udpm://239.255.76.67:7667?ttl=0", "LCM URL");
DEFINE_double(duration, std::numeric_limits<double>::infinity(),
              "Simulation duration");
DEFINE_double(realtime_rate, -1, "Override realtime rate; negative uses YAML");
DEFINE_bool(meshcat, false, "Show Meshcat visualization");
int main(int argc, char** argv) {
  gflags::ParseCommandLineFlags(&argc, &argv, true);
  using namespace dairlib;
  using namespace dairlib::wuji;
  const Settings s(FLAGS_hand);
  drake::systems::DiagramBuilder<double> builder;
  auto [plant, sg] =
      drake::multibody::AddMultibodyPlantSceneGraph(&builder, s.sim.dt);
  const auto hand = AddHand(&plant, &sg, s.hand);
  const auto cube = drake::multibody::Parser(&plant)
                        .AddModels(s.sim.object_models.at(0))
                        .at(0);
  plant.Finalize();
  auto* actuation = builder.AddSystem<Actuation>(s);
  builder.Connect(plant.get_state_output_port(hand),
                  actuation->get_input_port());
  builder.Connect(actuation->get_output_port(),
                  plant.get_actuation_input_port(hand));
  if (FLAGS_meshcat || s.sim.visualize_drake_sim) {
    const auto vis =
        Load<SamplingC3VisualizerParams>(s.controller.vis_params_file);
    drake::geometry::MeshcatParams mp;
    mp.port = Load<MeshcatSettings>(s.controller.vis_params_file).meshcat_port;
    auto meshcat = std::make_shared<drake::geometry::Meshcat>(mp);
    meshcat->SetCameraPose(vis.camera_pose, vis.camera_target);
    drake::geometry::MeshcatVisualizerParams vp;
    vp.publish_period = 1 / vis.visualizer_publish_rate;
    drake::geometry::MeshcatVisualizer<double>::AddToBuilder(&builder, sg,
                                                             meshcat, vp);
    std::cout << meshcat->web_url() << std::endl;
  }
  auto diagram = builder.Build();
  drake::systems::Simulator<double> simulator(*diagram);
  simulator.set_target_realtime_rate(
      FLAGS_realtime_rate < 0 ? s.sim.realtime_rate : FLAGS_realtime_rate);
  auto& pc =
      plant.GetMyMutableContextFromRoot(&simulator.get_mutable_context());
  plant.SetPositions(&pc, hand, s.initial_q);
  plant.SetPositions(&pc, cube, s.initial_cube);
  simulator.Initialize();
  drake::lcm::DrakeLcm bus(FLAGS_lcm_url);
  drake::lcm::Subscribe<lcmt_robot_input>(
      &bus, s.channels.wuji_input_channel,
      [&](const auto& msg) { actuation->Receive(msg); });
  HandModel kinematics(s, false);
  std::vector<std::string> q_names(20), v_names(20);
  for (auto ji : plant.GetJointIndices(hand)) {
    const auto& j = plant.get_joint(ji);
    if (j.num_positions()) {
      q_names[j.position_start()] = j.name();
      v_names[j.velocity_start()] = j.name() + "dot";
    }
  }
  double last_object = -1;
  const double period = 1 / s.sim.wuji_publish_rate;
  for (double t = 0; t < FLAGS_duration;) {
    bus.HandleSubscriptions(0);
    const double previous = t;
    t = std::min(t + period, FLAGS_duration);
    VectorXd measured_force = VectorXd::Zero(15);
    for (double sub = previous; sub < t - 1e-12;) {
      const double next = std::min(sub + s.sim.dt, t);
      simulator.AdvanceTo(next);
      measured_force +=
          (next - sub) * FingertipContactForces(plant, pc, hand, s.hand);
      sub = next;
    }
    measured_force /= (t - previous);
    const VectorXd q = plant.GetPositions(pc, hand),
                   v = plant.GetVelocities(pc, hand),
                   cq = plant.GetPositions(pc, cube),
                   cv = plant.GetVelocities(pc, cube);
    lcmt_robot_output state{};
    state.utime = std::llround(t * 1e6);
    state.num_positions = state.num_velocities = 20;
    state.position_names = q_names;
    state.velocity_names = v_names;
    state.position.assign(q.data(), q.data() + 20);
    state.velocity.assign(v.data(), v.data() + 20);
    lcmt_c3_state forces{};
    forces.utime = state.utime;
    forces.num_states = 15;
    forces.state.assign(measured_force.data(), measured_force.data() + 15);
    forces.state_names.resize(15);
    for (int i = 0; i < 15; ++i)
      forces.state_names[i] =
          kFingerNames[i / 3] + "_force_" + std::to_string(i % 3);
    drake::lcm::Publish(&bus, s.channels.fingertip_contact_forces_channel,
                        forces);
    if (s.sim.publish_efforts) {
      const auto tau = actuation->get_output_port().Eval(
          actuation->GetMyContextFromRoot(simulator.get_context()));
      state.num_efforts = 20;
      state.effort_names = q_names;
      state.effort.assign(tau.data(), tau.data() + 20);
    }
    drake::lcm::Publish(&bus, s.channels.wuji_state_channel, state);
    if (t - last_object >= 1 / s.sim.object_publish_rate - 1e-9) {
      lcmt_object_state object{};
      object.utime = state.utime;
      object.object_name = "cube";
      object.num_positions = 7;
      object.num_velocities = 6;
      object.position_names = {"qw", "qx", "qy", "qz", "x", "y", "z"};
      object.velocity_names = {"wx", "wy", "wz", "vx", "vy", "vz"};
      object.position.assign(cq.data(), cq.data() + 7);
      object.velocity.assign(cv.data(), cv.data() + 6);
      drake::lcm::Publish(&bus, s.channels.object_state_channels.at(0), object);
      last_object = t;
    }
    VectorXd c(13);
    c << cq, cv;
    const auto reduced = kinematics.ReducedState(q, v, c);
    lcmt_c3_state lcs{};
    lcs.utime = state.utime;
    lcs.num_states = 43;
    lcs.state.assign(reduced.data(), reduced.data() + 43);
    lcs.state_names.resize(43, "state");
    drake::lcm::Publish(&bus, s.channels.lcs_state_channel, lcs);
  }
  std::cout << "Simulated " << FLAGS_duration << " seconds with the " << s.hand
            << " hand." << std::endl;
}
