// Continuous C3 MPC for the Wuji yaw/roll tasks, with stall-triggered
// regrasps. --model=fingertip: the fingertip-only model (floating XYZ
// spheres); publishes fingertip position knots and XYZ forces for
// wuji_fingertip_osc_controller. --model=joint: the articulated hand with
// its URDF collision meshes, actuated by joint torques; publishes joint
// position/velocity/torque knots for wuji_osc_controller (joint PD + force
// tracking). Stage, regrasp and settle logic work on fingertip positions in
// both models. --llm (fingertip model): query_wuji_fingertip's samples and
// subgoals drive LLMC3Controller (or, with --pd, LLMPDController with the
// LLM's fingertip trajectory), whose plans the fingertip OSC tracks.
#include <gflags/gflags.h>

#include <algorithm>
#include <chrono>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <optional>
#include <sstream>

#include "dairlib/lcmt_c3_state.hpp"
#include "dairlib/lcmt_radio_out.hpp"
#include "examples/wuji/wuji_fingertip_model.h"
#include "examples/wuji/wuji_fingertip_regrasp.h"
#include "lcm/lcm_trajectory.h"
#include "examples/wuji/wuji_reduced_model.h"
#include "examples/wuji/wuji_utils.h"
#include "systems/controllers/LLM_c3_controller.h"
#include "systems/controllers/LLM_pd_controller.h"
#include "systems/primitives/object_pose_noise.h"
#include "systems/robot_lcm_systems.h"

#include "drake/lcm/drake_lcm.h"
#include "drake/multibody/parsing/parser.h"
#include "drake/systems/framework/diagram_builder.h"
#include "drake/lcm/drake_lcm_interface.h"

DEFINE_string(hand, "right", "left or right hand");
DEFINE_string(grasp, "designed",
              "Starting grasp (as wuji_sim --grasp): designed (with "
              "--tip_standoff) or shelf (the cube on the middle/ring first "
              "links, the thumb behind it; regrasps keep those two fingers' "
              "MCPs at the grasp's); also the regrasps' target");
DEFINE_string(joint_contacts, "meshes",
              "Joint model: the finger contact geometry, meshes (URDF "
              "collision meshes) or spheres (the fitted contact spheres)");
DEFINE_string(joint_contact_links, "",
              "Joint model: comma-separated links (proximal, proximal_abd, "
              "middle, distal) whose geometry may be an index-pinky finger "
              "contact; C3 resolves each finger's closest pairs among them. "
              "Empty: every link");
DEFINE_string(joint_thumb_contact_links, "",
              "Joint model: as --joint_contact_links, for the thumb");
DEFINE_string(model, "fingertip",
              "C3 model: fingertip (XYZ spheres) or joint (articulated hand, "
              "URDF collision meshes, joint torques)");
DEFINE_double(position_feedback, 0.,
              "Each solve, place the cube position target this gain times "
              "the horizontal drift past its home, opposite the drift "
              "(capped at 2 cm): the drift direction turns with the cube, so "
              "a fixed offset cannot cancel it");
DEFINE_string(goal_position, "initial",
              "Object position goal: initial (the designed start) or current "
              "(where it rests when C3 starts)");
DEFINE_string(object, "cube", "Manipulated object: cube or sphere (4 cm)");
DEFINE_bool(lcs_cube_edge_spheres, false,
            "C3's cube/palm contact spheres also at the cube's 12 edge midpoints "
            "(a cupped palm holds the cube along its edges)");
DEFINE_double(lcs_palm_offset, 0.,
              "Shift C3's palm geometry up by this (m; negative: down), e.g. "
              "for the simulator's compliant cube resting a few mm into the palm");
DEFINE_string(lcs_palm, "box",
              "LCS palm model: box, boxes (planar tiles of the true wrist mesh), "
              "tiles (the true wrist top surface as small convex pieces, keeping "
              "its cup; fit_palm_tiles.py), or urdf (the true surface mesh, which "
              "Drake's distance queries treat as its convex hull)");
DEFINE_string(lcm_url, "udpm://239.255.76.67:7667?ttl=0", "LCM URL");
DEFINE_bool(yaw_mpc, false, "Yaw task (yaw grasp, 4 cm cube)");
DEFINE_bool(roll_mpc, false, "Roll task (roll grasp, 4 cm cube)");
DEFINE_double(yaw_degrees, -30., "Signed yaw goal");
DEFINE_double(roll_degrees, -90., "Signed roll goal");
DEFINE_string(c3_options_file, "",
              "C3 options (default: --model=fingertip, "
              "parameters/fingertip_c3plus_options.yaml; --model=joint, "
              "parameters/sampling_c3_controller_params.yaml's "
              "sampling_c3_options_file, parameters/sampling_c3plus_options.yaml)");
DEFINE_string(osqp_settings_file, "",
              "Override the C3 OSQP settings file (default: "
              "parameters/sampling_c3_controller_params.yaml's); diagnostics");
DEFINE_double(max_reach, .03, "Largest per-axis fingertip workspace (m)");
DEFINE_double(tip_mass, .001,
              "Planner fingertip mass (kg); small so u is ~ the contact push");
DEFINE_double(lookahead_angle, 0.,
              "sampling_c3 sub-goal orientation lookahead (rad); 0 = off");
DEFINE_double(lookahead_step, 0.01, "Sub-goal position lookahead (m)");
DEFINE_double(cube_target_dx, 0., "Cube position target offset, world x (m)");
DEFINE_double(cube_target_dy, 0., "Cube position target offset, world y (m)");
DEFINE_bool(regrasp, false,
            "When C3 stalls, move the tips to new contact locations and resume");
DEFINE_string(regrasp_mode, "ratchet", "nearest or ratchet");
DEFINE_double(stall_window, 1.5, "Stall window (s)");
DEFINE_double(stall_progress, 1.0, "Minimum progress over the window (deg)");
DEFINE_double(success_degrees, 5.73, "Stop C3 below this orientation error");
DEFINE_double(success_yaw_degrees, 0.,
              "Also succeed when, after a settle release, the yaw error is "
              "below this (deg) and the cube rests on the palm (tilt is not "
              "judged). Stalls are then judged on the yaw error (0: off)");
DEFINE_string(thumb_face, "+x",
              "Regrasps put the thumb on the cube face whose normal is within "
              "45 deg of this world direction (+x, -x, +y, -y; any: no "
              "restriction; --grasp=shelf default: any, i.e. its fitted face)");
DEFINE_double(c3_acceleration_cost, 0.,
              "C3 cost weight on the plan's state accelerations, "
              "sum_i |v[i+1] - v[i]|^2 (C3::AddAccelerationCost; 0: off)");
DEFINE_string(flat_curl_spots, "grasp",
              "--regrasp_path=flat_curl spots: grasp (the designed grasp's, "
              "carried with the cube) or ratchet (PlanRegrasp's ratchet spots, "
              "chosen to turn the cube toward the goal)");
DEFINE_string(plan_clock, "solve",
              "C3 execution knot times: solve (from the solve's end) or "
              "measurement (from the measured state's time; the executor then "
              "starts partway along the plan)");
DEFINE_bool(tips_follow_cube, true,
              "Fingertip model: each stage's tip goals are its contact spots "
              "carried with the cube (fixed in the cube frame and placed with "
              "every lookahead target's cube pose), instead of fixed in the world");
DEFINE_bool(llm, false,
            "LLM mode (fingertip model): starts in repositioning mode, holding "
            "the hand still while query_wuji_fingertip plans; its fingertip "
            "sample (15) and cube subgoal (43) then open and curl the hand onto "
            "the sample and go to LLMC3Controller, which runs C3 toward the "
            "subgoal and returns to repositioning mode (hand frozen, asking for "
            "the next proposal) once its progress toward the task's final goal "
            "stalls (progress_params). The --regrasp, --stall_* and --settle_* "
            "logic is off. "
            "Publishes the fingertip state the query reads");
DEFINE_bool(pd, false,
            "With --llm: LLMPDController in place of C3. It repositions the tips "
            "to the sample, then plays query_wuji_fingertip_pd's fingertip "
            "trajectory (LLM_ee_trajectory) for the fingertip OSC");
DEFINE_bool(spline, false,
            "With --pd: "
            "Treat LLM trajectory knots as a cubic Hermite spline (positions with MuJoCo MPC finite-difference slopes; pair with query --spline) and resample it for the OSC, instead of first-order holds");
DEFINE_string(llm_reposition_params_file,
              "examples/wuji/parameters/fingertip_reposition_params.yaml",
              "LLM mode: the controllers' fingertip repositioning to the sample");
DEFINE_double(llm_open_curl, .2,
              "LLM mode: the open posture the fingers pass through is the flat hand "
              "with each finger's last two joints curled at least this much "
              "(rad), clear of the fingertip OSC's curl-floor spring "
              "(--curl_floor + --curl_floor_margin), so its tasks agree there");
DEFINE_string(llm_limits_file, "examples/wuji/test/results/fingertip_llm_limits.json",
              "LLM mode: written at startup with the tip boxes, bands, separation, "
              "sphere radius and tip limits, for the query's prompts and checks");
DEFINE_string(tip_state_channel, "",
              "lcmt_c3_state of 15 tip positions + 15 velocities (e.g. "
              "WUJI_TOY_TIPS from wuji_fingertip_toy_sim) used for C3's tips "
              "instead of the hand state's FK (empty: FK)");
DEFINE_double(flat_curl_torque_offset, 0.,
              "flat_curl: the thumb and pinky push this far (m) off their faces' "
              "centers, so their normal forces turn the cube toward the yaw goal "
              "(0: the thumb at its grasp offset, the pinky at the center)");
DEFINE_string(pinky_face, "-x",
              "--regrasp_path=flat_curl: put the pinky on the cube face whose "
              "normal is closest to this world direction (+x, -x, +y, -y; any: "
              "its grasp face)");
DEFINE_string(execute, "full",
              "Diagnostic (fingertip model): what C3 stages send to the OSC. "
              "full: the plan; hold: the current tips, zero force; positions: "
              "the plan's tips, zero force; forces: the current tips, the "
              "plan's forces");
DEFINE_double(stall_regress, 0.,
              "Also end a stage once its error rises this far (deg) above the "
              "stage's best (0: off)");
DEFINE_double(regrasp_clearance, .01, "Back-off distance when repositioning (m)");
DEFINE_string(initial_reposition, "ratchet",
              "From a standoff start, the first reposition: ratchet (spots "
              "for the goal rotation), grasp (back to the designed grasp, "
              "carried to the cube's resting pose), or none (C3 starts from "
              "the standoff; a sphere settles into that cage)");
DEFINE_double(tip_standoff, 0.,
              "The sim's initial fingertip standoff (m); sets the home posture");
DEFINE_bool(probe, false,
            "OSC probe instead of C3: from the first state, each probed tip "
            "targets probe_depth past the cube surface along its contact "
            "normal and commands probe_forces (N) along it, 2 s per level");
DEFINE_int32(probe_finger, -1, "Finger to probe (-1: all)");
DEFINE_double(probe_depth, .001, "Probe target depth past the surface (m)");
DEFINE_string(probe_forces, "0,0.2,0.5,1", "Probe force levels (N)");
DEFINE_double(tip_box_halfwidth, .015,
              "C3 tip workspace without --reachable_workspace: current tip "
              "+/- this, every solve (m)");
DEFINE_double(print_posture_for_yaw, NAN,
              "Print the hand posture (INITIAL_Q, for wuji_sim --initial_q) "
              "with every finger on its in-box spot on the cube turned by this "
              "yaw (deg), then exit");
DEFINE_bool(curled_boxes, true,
            "Fingertip model: C3's tip workspace is a fixed box per finger, "
            "spanning its range of motion with the last joints curled, in the "
            "tip z band and within 3 cm of the cube's sides (CurledTipBoxes), and "
            "flat_curl's spots lie in it; a tip "
            "outside it (e.g. a finger left flat) only widens its box to itself");
DEFINE_string(curled_boxes_cache, "examples/wuji/calibration/curled_tip_boxes.txt",
              "Cache of the curled tip boxes (first line: their inputs; "
              "recomputed when those differ)");
DEFINE_double(box_joint_margin, .05,
              "Curled boxes and flat_curl spots keep this (rad) from every joint "
              "limit, so a placed finger has slack to press with");
DEFINE_double(tip_z_band, .01,
              "Fingertip model: each tip sphere center stays within this (m) of "
              "the cube center's height in C3's plans (linear in the state), and "
              "the curled boxes lie in that band at the start; a finger that "
              "cannot reach the band keeps its nearest reachable height (0: off)");
DEFINE_double(finger_separation, .013,
              "Minimum fingertip-sphere center distance between any two "
              "fingers in C3's plans and regrasp spots (m; 0: off; the real "
              "fingertips touch at ~12-15 mm). Linearized each solve along "
              "the current direction between the tips (through the finger "
              "Jacobians in the joint model). C3's models have no "
              "finger/finger contact, so it otherwise plans tips through each "
              "other and the real fingers jam");
DEFINE_bool(c3_joint_limits, true,
            "Joint model: joint position limits as C3 state constraints at "
            "every knot. Off: the executor (wuji_osc_controller) clamps the "
            "plan to them instead");
DEFINE_bool(c3_joint_velocity_limits, true,
            "Joint model: joint velocity limits as C3 state constraints");
DEFINE_bool(reachable_workspace, true,
            "Fingertip model: C3's tip boxes are those reachable within the "
            "URDF joint limits (FingertipWorkspace, up to --max_reach) from "
            "the posture at each stage start, grown each solve to contain "
            "the tips +/- 2 mm");
DEFINE_string(regrasp_path, "arc",
              "Reposition path: arc (back off, around the object, approach), "
              "flatten (open the fingers flat, then curl to the spots) or "
              "joint (joint model: collision-checked joint-space legs, see "
              "JointRepositionPath) or flat_curl (stop, flatten "
              "every finger, curl to the designed-grasp spots carried with the "
              "cube; see PlanFlatCurl)");
DEFINE_double(contact_gap, 0.,
              "Regrasp targets: slide along the normal until the finger's real "
              "URDF geometry is this far (m) off the cube (0: the sphere "
              "model's --regrasp_gap)");
DEFINE_double(reposition_margin, .003,
              "--regrasp_path=joint/flat_curl: finger links stay this far (m) off the "
              "cube between leaving it and approaching the new spot");
DEFINE_double(reposition_speed, 4.,
              "--regrasp_path=joint/flat_curl: fastest joint's speed on each leg (rad/s)");
DEFINE_bool(release_before_planning, true,
            "At a stall, hold the tips with zero force while the regrasp is "
            "planned (otherwise the OSC keeps the last plan's force)");
DEFINE_double(settle_yaw_degrees, 0.,
              "When the yaw error alone is below this (deg), release the cube "
              "and judge success on its resting pose (0: off)");
DEFINE_double(settle_seconds, .6, "Settling time after the release (s)");
DEFINE_double(waypoint_degrees, 0.,
              "Yaw only: reach the goal through waypoints this far apart "
              "(advancing within 30 deg of each), committing to the goal's "
              "rotation direction; a 180 deg goal is otherwise ambiguous and "
              "C3 dithers. Success is still judged on the final goal");
DEFINE_double(link_margin, .001,
              "Regrasp spots need every non-distal finger link this far (m) "
              "from the cube. The thumb proximal sits ~0.4 mm from it in this "
              "grasp, so 1 mm rejects nearly every thumb spot; 0 places the "
              "thumb but did worse in the real sim (round 15)");
DEFINE_bool(track_joint_path, false,
            "flatten: also send the joint path, so the OSC's posture task "
            "moves the whole finger along the collision-checked motion");
DEFINE_bool(regrasp_sequential, false,
            "Regrasp one finger at a time (finger gaiting; for a sphere)");
DEFINE_double(regrasp_gap, .005,
              "Regrasp targets sit this far (m) off the cube surface; C3 "
              "makes the contact");
DEFINE_double(regrasp_segment, .3, "Duration of each reposition segment (s)");

namespace dairlib::wuji {
namespace {
lcmt_c3_state StateMessage(const VectorXd& x, double time) {
  lcmt_c3_state message{};
  message.utime = std::llround(time * 1e6);
  message.num_states = x.size();
  message.state.assign(x.data(), x.data() + x.size());
  for (int i = 0; i < x.size(); ++i)
    message.state_names.push_back("x_" + std::to_string(i));
  return message;
}
// Execution message in the C3 tracking format: tip positions and tip forces.
// With `joints` (20 x knots), also the hand posture along the path.
lcmt_timestamped_saved_traj TrackingMessage(const VectorXd& times,
                                            const MatrixXd& positions,
                                            const MatrixXd& forces, double t,
                                            const MatrixXd& joints = MatrixXd()) {
  LcmTrajectory::Trajectory p, u;
  p.traj_name = "end_effector_position_target";
  p.datatypes = std::vector<std::string>(15, "double");
  p.datapoints = positions;
  p.time_vector = times;
  u = p;
  u.traj_name = "end_effector_force_target";
  u.datapoints = forces;
  LcmTrajectory traj({p, u}, {p.traj_name, u.traj_name}, p.traj_name,
                     p.traj_name, false);
  if (joints.size()) {
    LcmTrajectory::Trajectory j = p;
    j.traj_name = "joint_position_target";
    j.datatypes = std::vector<std::string>(20, "double");
    j.datapoints = joints;
    traj.AddTrajectory(j.traj_name, j);
  }
  lcmt_timestamped_saved_traj message;
  message.saved_traj = traj.GenerateLcmObject();
  message.utime = std::llround(t * 1e6);
  return message;
}
// Joint-space reference for wuji_osc_controller: hand posture knots.
lcmt_timestamped_saved_traj JointTrackingMessage(const VectorXd& times,
                                                 const MatrixXd& joints,
                                                 double t) {
  LcmTrajectory::Trajectory j;
  j.traj_name = "joint_position_target";
  j.datatypes = std::vector<std::string>(20, "double");
  j.datapoints = joints;
  j.time_vector = times;
  LcmTrajectory traj({j}, {j.traj_name}, j.traj_name, j.traj_name, false);
  lcmt_timestamped_saved_traj message;
  message.saved_traj = traj.GenerateLcmObject();
  message.utime = std::llround(t * 1e6);
  return message;
}
// Hand postures along a fingertip path: per-finger IK, each knot seeded
// with the previous one.
MatrixXd JointPath(FingertipKinematics* kin, const VectorXd& q_now,
                   const MatrixXd& tips) {
  MatrixXd joints(20, tips.cols());
  VectorXd q = q_now;
  for (int k = 0; k < tips.cols(); ++k) {
    for (int f = 0; f < kFingers; ++f)
      kin->FingerIk(f, tips.col(k).segment<3>(3 * f), &q);
    joints.col(k) = q;
  }
  joints.col(0) = q_now;
  return joints;
}
// The articulated hand with its URDF collision meshes, the cube and the LCS
// palm: the joint-space C3 model.
struct JointLcsModel {
  JointLcsModel(const Settings& settings, bool contact_spheres) {
    drake::systems::DiagramBuilder<double> builder;
    auto [p, scene_graph] =
        drake::multibody::AddMultibodyPlantSceneGraph(&builder, 0.0);
    plant = &p;
    // The URDF collision meshes (convex hulls), or the fitted contact
    // spheres inside them (calibration/<hand>_contact_spheres.json): C3
    // resolves the closest link/cube contacts per finger.
    const auto hand =
        AddHand(plant, &scene_graph, settings.hand, "", contact_spheres);
    const auto cube = drake::multibody::Parser(plant)
                          .AddModels(settings.controller.object_models.at(0))
                          .at(0);
    const auto palm = AddLcsPalmContacts(plant, &scene_graph, cube, settings);
    pairs = HandCubeContactPairs(*plant, hand, cube, settings.hand, palm);
    // --joint_contact_links / --joint_thumb_contact_links: only those links'
    // geometry stays a finger contact candidate.
    FilterFingerContactLinks(*plant, scene_graph, settings.hand,
                             FLAGS_joint_contact_links,
                             FLAGS_joint_thumb_contact_links, &pairs);
    plant->Finalize();
    DRAKE_THROW_UNLESS(plant->num_positions() == 27 &&
                       plant->num_velocities() == 26 &&
                       plant->num_actuators() == 20);
    autodiff = drake::systems::System<double>::ToAutoDiffXd(*plant);
    ad_context = autodiff->CreateDefaultContext();
    diagram = builder.Build();
    root_context = diagram->CreateDefaultContext();
    context = &plant->GetMyMutableContextFromRoot(root_context.get());
  }
  Plant* plant;
  std::unique_ptr<drake::systems::Diagram<double>> diagram;
  std::unique_ptr<Context> root_context;
  Context* context;
  std::unique_ptr<drake::multibody::MultibodyPlant<drake::AutoDiffXd>> autodiff;
  std::unique_ptr<drake::systems::Context<drake::AutoDiffXd>> ad_context;
  ContactGroups pairs;
};
}  // namespace

int DoMain(int argc, char** argv) {
  gflags::ParseCommandLineFlags(&argc, &argv, true);
  DRAKE_THROW_UNLESS(FLAGS_yaw_mpc != FLAGS_roll_mpc);
  auto settings = FLAGS_roll_mpc ? RollGraspSettings(FLAGS_hand)
                                 : YawGraspSettings(FLAGS_hand);
  settings.lcs_palm = FLAGS_lcs_palm;
  settings.lcs_palm_offset = FLAGS_lcs_palm_offset;
  settings.lcs_cube_edge_spheres = FLAGS_lcs_cube_edge_spheres;
  auto& params = settings.controller;
  DRAKE_THROW_UNLESS(FLAGS_model == "fingertip" || FLAGS_model == "joint");
  const bool joint = FLAGS_model == "joint";
  // Joint model: the master params file's options, already loaded.
  if (!FLAGS_c3_options_file.empty() || !joint)
    params.sampling_c3_options = Load<SamplingC3Options>(
        FLAGS_c3_options_file.empty()
            ? "examples/wuji/parameters/fingertip_c3plus_options.yaml"
            : FLAGS_c3_options_file);
  if (!FLAGS_osqp_settings_file.empty())
    params.osqp_settings_file = FLAGS_osqp_settings_file;
  DRAKE_THROW_UNLESS(!FLAGS_llm || !joint);
  DRAKE_THROW_UNLESS(!FLAGS_pd || FLAGS_llm);
  DRAKE_THROW_UNLESS(!FLAGS_spline || FLAGS_pd);
  // LLM mode: the controllers move each tip to the sample on the fingertip
  // repositioning path (the shared Wuji file's is for joint space).
  if (FLAGS_llm)
    params.reposition_params =
        Load<SamplingC3RepositionParams>(FLAGS_llm_reposition_params_file);
  // Fingertip: one sphere/cube pair per finger. Joint: the one to four
  // closest segment/cube pairs per finger (one per link). Both: the closest
  // palm pairs.
  {
    const auto& lists = params.sampling_c3_options.resolve_contacts_to_lists;
    DRAKE_THROW_UNLESS(lists.size() == 1 && lists[0].size() == kFingers + 1);
    const int per_finger = lists[0][0];
    for (int f = 0; f < kFingers; ++f)
      DRAKE_THROW_UNLESS(lists[0][f] == per_finger);
    // Joint: up to one contact per finger link (closest sphere per link).
    DRAKE_THROW_UNLESS(joint ? per_finger >= 1 && per_finger <= 4
                             : per_finger == 1);
    DRAKE_THROW_UNLESS(lists[0][kFingers] > 0);
  }
  DRAKE_THROW_UNLESS(!joint || !FLAGS_probe);
  const auto spheres = FingertipSpheres(settings);
  // The tip spheres come from the designed grasp; the shelf grasp then
  // replaces the posture (the regrasps' target) and the cube position.
  const bool shelf = FLAGS_grasp.rfind("shelf", 0) == 0;  // shelf, shelf_yaw<deg>
  UseGrasp(FLAGS_grasp, &settings);
  const VectorXd grasp_q = settings.initial_q;
  const VectorXd grasp_tips =
      FingertipKinematics(settings, spheres).Positions(grasp_q);
  // The fingertip spheres always come from the designed cube grasp (as in
  // the OSC); only then switch the object.
  if (FLAGS_object == "sphere") UseSphereObject(&settings);
  else DRAKE_THROW_UNLESS(FLAGS_object == "cube");
  const ObjectShape shape = LoadObjectShape(settings);
  DRAKE_THROW_UNLESS(!FLAGS_probe || !shape.sphere);
  // (The shelf grasp is already fitted with its fingertips just off the faces.)
  if (!shelf)
    settings.initial_q = StandoffPosture(settings, spheres, FLAGS_tip_standoff);
  // A sphere is caged by the standoff posture itself (the cube grasp's spots
  // do not lie on it): the grasp reposition closes that standoff radially.
  const VectorXd grasp_seed = shape.sphere ? settings.initial_q : grasp_q;
  const VectorXd grasp_spots =
      shape.sphere
          ? FingertipKinematics(settings, spheres).Positions(settings.initial_q)
          : grasp_tips;
  FingertipKinematics kinematics(settings, spheres);
  if (joint)
    params.sampling_c3_options.end_effector_workspace_limits.clear();
  else
    params.sampling_c3_options.end_effector_workspace_limits =
        TipBoxes(kinematics.Positions(settings.initial_q), FLAGS_tip_box_halfwidth);
  const VectorXd homes = kinematics.Positions(settings.initial_q);
  FingerCubeClearance collision(settings, FLAGS_link_margin);
  // "+x", "-x", "+y", "-y" -> a world unit vector; "any" -> zero.
  const auto face_direction = [](const std::string& face) {
    Vector3d direction = Vector3d::Zero();
    if (face == "any") return direction;
    DRAKE_THROW_UNLESS(face.size() == 2 && (face[0] == '+' || face[0] == '-') &&
                       (face[1] == 'x' || face[1] == 'y'));
    direction[face[1] - 'x'] = face[0] == '+' ? 1 : -1;
    return direction;
  };
  // Shelf grasp: unless set, the thumb keeps its fitted face (the back, -y;
  // the +x default would move it off the back at the first regrasp).
  const Vector3d thumb_face = face_direction(
      shelf && gflags::GetCommandLineFlagInfoOrDie("thumb_face").is_default
          ? std::string("any")
          : FLAGS_thumb_face);
  const Vector3d pinky_face = face_direction(FLAGS_pinky_face);
  bool resume = false;
  double settle_ready = 0, settle_end = -1;
  VectorXd resume_contacts;
  Eigen::Vector4d quat0, final_quat;
  double waypoint = 0;  // Current yaw waypoint (deg); 0 = the final goal.
  VectorXd q_goal;      // Joint model: hand posture goal (20).
  FingertipLimits stage_limits;  // Fingertip model: reachable tip boxes.
  FingertipLimits curled_boxes;  // Fingertip model: fixed curled-grasp boxes.
  // The boxes' (and their spots') seed posture: the grasp, with the pinky
  // abducted outward (its abduction joint near the limit taking its tip
  // farthest toward -x), so it reaches around the cube's -x face.
  VectorXd box_seed = grasp_seed;
  if (!joint) {
    const int a = 4 * 4 + 1;
    VectorXd low = grasp_seed, high = grasp_seed;
    low[a] = kinematics.lower[a] + .05;
    high[a] = kinematics.upper[a] - .05;
    box_seed = kinematics.Positions(low)[12] < kinematics.Positions(high)[12] ? low : high;
  }
  // Per finger, tip z - cube z bounds (--tip_z_band).
  std::vector<Eigen::Vector2d> z_bands(kFingers, Eigen::Vector2d(-FLAGS_tip_z_band,
                                                                FLAGS_tip_z_band));
  if (!joint && FLAGS_curled_boxes) {
    const auto start = std::chrono::steady_clock::now();
    const double cube_z = settings.initial_cube[6];
    // Cached: the boxes take ~3 s; the key is every input.
    const double band = FLAGS_tip_z_band > 0 ? FLAGS_tip_z_band : .02;
    std::ostringstream key;
    key << std::setprecision(9) << settings.hand << " range of motion within .03 band " << band
        << " margin " << FLAGS_box_joint_margin << " " << box_seed.transpose() << " "
        << settings.initial_cube.transpose();
    const std::string cache = FLAGS_curled_boxes_cache;
    {
      std::ifstream in(cache);
      std::string line;
      if (in && std::getline(in, line) && line == key.str()) {
        curled_boxes.assign(kFingers, std::vector<VectorXd>(3, VectorXd::Zero(5)));
        for (int f = 0; f < kFingers; ++f)
          for (int axis = 0; axis < 3; ++axis) {
            curled_boxes[f][axis][axis] = 1;
            in >> curled_boxes[f][axis][3] >> curled_boxes[f][axis][4];
          }
        if (!in) curled_boxes.clear();
      }
    }
    if (curled_boxes.empty()) {
      curled_boxes = CurledTipBoxes(&kinematics, box_seed, settings.initial_cube, band,
                                    FLAGS_box_joint_margin);
      std::ofstream out(cache);
      out << key.str() << "\n" << std::setprecision(9);
      for (int f = 0; f < kFingers; ++f)
        for (int axis = 0; axis < 3; ++axis)
          out << curled_boxes[f][axis][3] << " " << curled_boxes[f][axis][4] << "\n";
    }
    for (int f = 0; f < kFingers && FLAGS_tip_z_band > 0; ++f) {
      // The band also holds the box's heights, with 3 mm for the cube
      // settling lower than its initial pose (the band follows the cube).
      z_bands[f][0] = std::min(z_bands[f][0], curled_boxes[f][2][3] - cube_z - .003);
      z_bands[f][1] = std::max(z_bands[f][1], curled_boxes[f][2][4] - cube_z + .003);
      if (curled_boxes[f][2][3] - cube_z > FLAGS_tip_z_band ||
          curled_boxes[f][2][4] - cube_z < -FLAGS_tip_z_band)
        std::printf("tip z band: %s cannot reach +-%.0f mm of the cube's center "
                    "height curled; its band is [%.1f, %.1f] mm\n",
                    kFingerNames[f].c_str(), 1e3 * FLAGS_tip_z_band,
                    1e3 * z_bands[f][0], 1e3 * z_bands[f][1]);
    }
    std::printf("curled tip boxes (mm, relative to the cube's initial center) in %.0f ms:",
                1e3 * std::chrono::duration<double>(std::chrono::steady_clock::now() - start)
                          .count());
    for (int f = 0; f < kFingers; ++f) {
      std::printf(" %s", kFingerNames[f].c_str());
      for (int axis = 0; axis < 3; ++axis)
        std::printf(" [%.0f, %.0f]", 1e3 * (curled_boxes[f][axis][3] - settings.initial_cube[4 + axis]),
                    1e3 * (curled_boxes[f][axis][4] - settings.initial_cube[4 + axis]));
    }
    std::printf("\n");
  }
  if (!std::isnan(FLAGS_print_posture_for_yaw)) {
    // The hand posture with every finger on its in-box spot (flat_curl's
    // spots) on the cube turned by this yaw about z; printed for
    // wuji_sim --initial_q, then exit.
    DRAKE_THROW_UNLESS(!joint && FLAGS_curled_boxes);
    VectorXd x = VectorXd::Zero(43);
    const Eigen::Quaterniond start(settings.initial_cube[0], settings.initial_cube[1],
                                   settings.initial_cube[2], settings.initial_cube[3]);
    const Eigen::Quaterniond turned =
        Eigen::Quaterniond(Eigen::AngleAxisd(FLAGS_print_posture_for_yaw * M_PI / 180,
                                             Vector3d::UnitZ())) *
        start.normalized();
    x.head(15) = kinematics.Positions(settings.initial_q);
    x.segment<4>(15) << turned.w(), turned.x(), turned.y(), turned.z();
    x.segment<3>(19) = settings.initial_cube.tail<3>();
    MatrixXd joints;
    VectorXd durations;
    const RegraspPlan plan = PlanFlatCurl(
        &kinematics, &collision, settings.initial_q, x, box_seed, grasp_spots,
        settings.initial_cube, FLAGS_contact_gap, FLAGS_reposition_margin,
        FLAGS_reposition_speed, &joints, &durations, thumb_face, pinky_face, nullptr,
        0., &curled_boxes, FLAGS_box_joint_margin);
    std::printf("POSTURE yaw %g placed", FLAGS_print_posture_for_yaw);
    for (int f = 0; f < kFingers; ++f) std::printf(" %d", int(plan.placed[f]));
    std::printf("\nINITIAL_Q ");
    for (int j = 0; j < 20; ++j) std::printf("%s%.6f", j ? "," : "", plan.q[j]);
    std::printf("\n");
    return 0;
  }
  for (int f = 0; f < kFingers && !joint; ++f) {
    std::cout << kFingerNames[f] << " sphere on " << spheres[f].body << " at "
              << spheres[f].center.transpose() << " r=" << spheres[f].radius
              << " | workspace";
    for (const auto& row : params.sampling_c3_options
                               .end_effector_workspace_limits[f])
      std::cout << " [" << row[3] << ", " << row[4] << "]";
    std::cout << std::endl;
  }
  // LLM mode: the limits C3 holds the fingertip-sphere centers to, for the
  // query's prompts and checks. World meters; the z bands are relative to the
  // cube's center height. Rewritten at the first state with C3's nominal
  // fingertip positions (the initial fingertips).
  std::string llm_limits;
  const auto write_llm_limits = [&](const VectorXd& nominal) {
    std::ostringstream json;
    json << std::setprecision(9) << llm_limits;
    if (nominal.size() == 15) {
      json << ",\n  \"c3_nominal_fingertips\": {";
      for (int f = 0; f < kFingers; ++f)
        json << (f ? ", " : "") << "\"" << kFingerNames[f] << "\": ["
             << nominal[3 * f] << ", " << nominal[3 * f + 1] << ", "
             << nominal[3 * f + 2] << "]";
      json << "}";
    }
    json << "\n}\n";
    const std::filesystem::path path(FLAGS_llm_limits_file);
    if (path.has_parent_path()) std::filesystem::create_directories(path.parent_path());
    std::ofstream(path) << json.str();
  };
  if (FLAGS_llm) {
    const auto& options = params.sampling_c3_options;
    const FingertipLimits& boxes =
        FLAGS_curled_boxes ? curled_boxes : options.end_effector_workspace_limits;
    const auto pair = [](double lower, double upper) {
      std::ostringstream text;
      text << std::setprecision(9) << "[" << lower << ", " << upper << "]";
      return text.str();
    };
    std::ostringstream json;
    json << std::setprecision(9) << "{\n  \"hand\": \"" << settings.hand << "\",\n"
         << "  \"finger_order\": [";
    for (int f = 0; f < kFingers; ++f)
      json << (f ? ", " : "") << "\"" << kFingerNames[f] << "\"";
    json << "],\n  \"fingertip_sphere_radius\": " << kinematics.radius
         << ",\n  \"min_fingertip_separation\": " << FLAGS_finger_separation
         << ",\n  \"tip_velocity_limit\": "
         << pair(options.ee_velocity_limits[0], options.ee_velocity_limits[1])
         << ",\n  \"tip_force_limit\": {\"horizontal\": "
         << pair(options.u_horizontal_limits[0], options.u_horizontal_limits[1])
         << ", \"vertical\": "
         << pair(options.u_vertical_limits[0], options.u_vertical_limits[1])
         << "},\n  \"tip_boxes\": {";
    for (int f = 0; f < kFingers; ++f) {
      json << (f ? "," : "") << "\n    \"" << kFingerNames[f] << "\": {";
      for (int axis = 0; axis < 3; ++axis)
        json << (axis ? ", " : "") << "\"" << "xyz"[axis] << "\": "
             << pair(boxes[f][axis][3], boxes[f][axis][4]);
      json << "}";
    }
    json << "\n  },\n  \"tip_z_band\": ";
    if (FLAGS_tip_z_band > 0) {
      json << "{";
      for (int f = 0; f < kFingers; ++f)
        json << (f ? ", " : "") << "\"" << kFingerNames[f]
             << "\": " << pair(z_bands[f][0], z_bands[f][1]);
      json << "}";
    } else {
      json << "null";
    }
    llm_limits = json.str();
    write_llm_limits(VectorXd());
    std::cout << "LLM limits written to " << FLAGS_llm_limits_file << std::endl;
  }
  std::unique_ptr<FingertipLcsModel> tip_model;
  std::unique_ptr<JointLcsModel> joint_model;
  std::unique_ptr<systems::LLMC3Controller> c3;
  if (joint) {
    DRAKE_THROW_UNLESS(FLAGS_joint_contacts == "meshes" ||
                       FLAGS_joint_contacts == "spheres");
    joint_model = std::make_unique<JointLcsModel>(
        settings, FLAGS_joint_contacts == "spheres");
    c3 = std::make_unique<systems::LLMC3Controller>(
        *joint_model->plant, joint_model->context, *joint_model->autodiff,
        joint_model->ad_context.get(), joint_model->pairs, params,
        systems::LLMC3Controller::JointSpaceActor{20, kFingers});
  } else {
    tip_model = std::make_unique<FingertipLcsModel>(settings, spheres, FLAGS_tip_mass);
    c3 = std::make_unique<systems::LLMC3Controller>(
        *tip_model->plant, tip_model->context, *tip_model->autodiff,
        tip_model->ad_context.get(), tip_model->pairs, params, kFingers);
  }
  auto& controller = *c3;
  controller.set_acceleration_cost(FLAGS_c3_acceleration_cost);
  DRAKE_THROW_UNLESS(FLAGS_plan_clock == "solve" || FLAGS_plan_clock == "measurement");
  controller.set_measurement_clock(FLAGS_plan_clock == "measurement");
  controller.set_workspace_checks_enabled(false);
  if (joint) {
    // The palm group (last) pairs every cube corner sphere with every palm
    // tile; resolve its contacts on distinct corner spheres (otherwise one
    // corner over several tiles takes most of them). Each finger group pairs
    // that finger's contact spheres with the cube: its closest spheres on
    // distinct links (neighboring spheres on one link overlap, so the two
    // closest are otherwise often the same patch counted twice).
    controller.set_one_contact_per_object_geometry_groups({kFingers});
    controller.set_one_contact_per_body_pair_groups({0, 1, 2, 3, 4});
    controller.set_joint_limit_constraints_enabled(FLAGS_c3_joint_limits);
    controller.set_velocity_constraints_enabled(FLAGS_c3_joint_velocity_limits);
  }
  auto context = controller.CreateDefaultContext();
  lcmt_radio_out radio{};
  // Continuous C3 (no repositioning), except in LLM mode: there
  // LLMC3Controller switches between repositioning to the LLM sample and C3.
  radio.channel[12] = !FLAGS_llm;
  controller.get_input_port_radio().FixValue(context.get(), radio);
  controller.get_input_port_sample().FixValue(context.get(),
                                              VectorXd::Zero(joint ? 20 : 15));
  controller.get_input_port_reposition_ready().FixValue(context.get(),
                                                        VectorXd::Ones(1));
  // LLM PD mode: LLMPDController on the fingertip state (15 tips + cube).
  std::unique_ptr<systems::LLMPDController> pd;
  std::unique_ptr<drake::systems::Context<double>> pd_context;
  if (FLAGS_pd) {
    pd = std::make_unique<systems::LLMPDController>(3 * kFingers + 7, 3 * kFingers + 6,
                                                    params, kFingers);
    if (FLAGS_spline) pd->UseCubicSpline();
    pd_context = pd->CreateDefaultContext();
    pd->get_input_port_radio().FixValue(pd_context.get(), lcmt_radio_out{});
    pd->get_input_port_reposition_ready().FixValue(pd_context.get(),
                                                   VectorXd::Ones(1));
  }

  Plant hand_plant(0);
  AddHand(&hand_plant, nullptr, settings.hand);
  hand_plant.Finalize();
  systems::RobotOutputReceiver receiver(hand_plant);
  auto receiver_context = receiver.CreateDefaultContext();
  systems::ObjectPoseNoise pose_noise(
      settings.controller.enable_object_pose_noise.value_or(false));
  auto noise_context = pose_noise.CreateDefaultContext();
  drake::lcm::DrakeLcm bus(FLAGS_lcm_url);
  drake::lcm::Subscriber<lcmt_robot_output> hand(
      &bus, settings.channels.wuji_state_channel);
  std::unique_ptr<drake::lcm::Subscriber<lcmt_c3_state>> tip_state;
  if (!FLAGS_tip_state_channel.empty())
    tip_state = std::make_unique<drake::lcm::Subscriber<lcmt_c3_state>>(
        &bus, FLAGS_tip_state_channel);
  drake::lcm::Subscriber<lcmt_object_state> cube(
      &bus, settings.channels.object_state_channels.at(0));
  drake::lcm::Subscriber<lcmt_c3_state> llm_sample(&bus, settings.channels.LLM_sample);
  drake::lcm::Subscriber<lcmt_c3_state> llm_subgoal(&bus, settings.channels.LLM_subgoal);
  drake::lcm::Subscriber<lcmt_saved_traj> llm_trajectory(
      &bus, settings.channels.LLM_ee_trajectory);
  // LLM stages (C3 and PD). At the start, and as soon as the controller
  // leaves C3 mode (PD: playback), the hand freezes in its posture and holds
  // still in repositioning mode while the LLM is queried (kHold). Once its
  // proposal arrives, the fingers open in joint space to the flat hand with
  // the last joints slightly curled (open_q), then curl straight in joint
  // space to the posture whose tips are at its fingertip sample (kCurl). Only
  // then does the controller get the sample (kHandedOver); it starts C3
  // (playback) once every tip is within 5 mm of it (C3: or once the tips stop
  // approaching it for 1 s, e.g. blocked by the cube) (kActive), and it alone
  // ends the stage (LLMC3Controller: progress_params toward the task's final
  // goal; PD: the playback's end). The wrapper publishes the freeze/open/curl
  // path as joint postures and their fingertips; the fingertip OSC tracks the
  // fingertips, with zero force.
  enum class LlmPhase { kHold, kCurl, kHandedOver, kActive };
  LlmPhase llm_phase = LlmPhase::kActive;  // The first update freezes (kHold).
  double llm_phase_end = 0, llm_status_time = -1;
  // The query clears its sample when it starts planning: only a proposal
  // after that is new (it may equal the previous one).
  bool llm_cleared = false, llm_pending = false;
  std::string llm_plan_id;  // PD: the adopted trajectory's metadata.datetime.
  // The LLM's current fingertip sample (zero: none), the adopted proposal
  // (sample and subgoal), and the sample given to the controller: the adopted
  // one while handed over, else zero (LLMC3Controller takes any change of its
  // target, which the lookahead moves every solve, as a new proposal).
  VectorXd llm_tips = VectorXd::Zero(15), llm_adopted, llm_feed = VectorXd::Zero(15);
  const auto read_llm = [](const lcmt_c3_state& message, int size) {
    if (message.num_states != size || message.state.size() != size_t(size))
      return VectorXd();
    const VectorXd value =
        Eigen::Map<const Eigen::VectorXf>(message.state.data(), size).cast<double>();
    return value.allFinite() ? value : VectorXd();
  };
  VectorXd goal;
  Vector3d final_position;        // The task's cube goal position.
  Eigen::Vector2d feedback_home;  // --position_feedback's cube xy goal.
  double last = -1, reposition_end = -1, pd_stamp = -1;
  StallDetector stall(FLAGS_stall_window, FLAGS_stall_progress,
                      FLAGS_stall_regress);
  int regrasps = 0;
  bool done = false;
  // The joint model's posture held after success (fixed at success, so the
  // hold does not follow a sagging hand).
  VectorXd done_q;
  bool fresh_stage = true, reported_workspace_time = false;
  // C3's goal: the fingertip-layout goal as is (fingertip model), or the
  // joint posture goal with the goal's cube pose (joint model).
  const auto c3_goal = [&](const VectorXd& tip_goal) -> VectorXd {
    if (!joint) return tip_goal;
    VectorXd g = VectorXd::Zero(53);
    g.head(20) = q_goal;
    g.segment<7>(20) = tip_goal.segment<7>(15);
    return g;
  };
  const auto set_final = [&] {
    // LLM mode: the task's final cube goal, as sampling_based_c3_controller's
    // final target. LLMC3Controller judges C3 progress (progress_params) and
    // completion against it; the stage subgoal reaches C3 through the running
    // (lookahead) target. A subgoal here would count as reached before C3
    // starts (the controller then never leaves repositioning mode), and
    // --position_feedback moving it would restart the progress tracking.
    VectorXd final_target = goal;
    if (FLAGS_llm) {
      final_target.segment<4>(15) = final_quat;
      final_target.segment<3>(19) = final_position;
    }
    controller.get_input_port_final_target().FixValue(context.get(),
                                                      c3_goal(final_target));
  };
  // C3's running target: the lookahead cube pose, and (tips_follow_cube) the
  // stage's contact spots carried to it.
  VectorXd spots_in_cube;
  const auto lookahead = [&](const VectorXd& x_now) {
    VectorXd target =
        LookaheadTarget(goal, x_now, FLAGS_lookahead_angle, FLAGS_lookahead_step);
    if (FLAGS_tips_follow_cube && !joint && !FLAGS_llm && spots_in_cube.size() == 15) {
      const Eigen::Matrix3d R = Eigen::Quaterniond(target[15], target[16], target[17],
                                                   target[18]).normalized().toRotationMatrix();
      for (int f = 0; f < kFingers; ++f)
        target.segment<3>(3 * f) =
            target.segment<3>(19) + R * spots_in_cube.segment<3>(3 * f);
    }
    return target;
  };
  const auto set_target = [&](const VectorXd& tip_target) {
    controller.get_input_port_target().FixValue(context.get(), c3_goal(tip_target));
  };
  // Fingertip path with zero force (fingertip OSC), or the hand postures
  // along it (joint OSC; IK when `joints` is empty).
  const auto publish_path = [&](const VectorXd& times, const MatrixXd& tips,
                                const VectorXd& q_now, double t,
                                const MatrixXd& joints = MatrixXd()) {
    if (joint)
      drake::lcm::Publish(&bus, settings.channels.tracking_trajectory_actor_channel,
                          JointTrackingMessage(
                              times, joints.size() ? joints
                                                   : JointPath(&kinematics, q_now, tips),
                              t));
    else
      drake::lcm::Publish(&bus, settings.channels.tracking_trajectory_actor_channel,
                          TrackingMessage(times, tips, MatrixXd::Zero(15, times.size()),
                                          t, joints));
  };
  // LLM handover path: from q_now at time t, held for `hold` s, then straight
  // in joint space through `postures` at --reposition_speed (8 knots a leg);
  // the tips follow by FK and the OSC's posture task follows the joints. The
  // last posture is held. Returns the time it is reached.
  // LLM mode: the open posture (fingers away from the cube).
  VectorXd open_q = settings.geometry.flat_q;
  for (int j = 0; j < 20; ++j)
    if (j % 4 >= 2) open_q[j] = std::clamp(std::max(open_q[j], FLAGS_llm_open_curl),
                                           kinematics.lower[j], kinematics.upper[j]);
  const auto publish_joint_legs = [&](double t, const VectorXd& q_now, double hold,
                                      const std::vector<VectorXd>& postures) {
    std::vector<VectorXd> knots{q_now};
    std::vector<double> stamps{t};
    if (hold > 0) {
      knots.push_back(q_now);
      stamps.push_back(t + hold);
    }
    for (const VectorXd& end : postures) {
      const VectorXd from = knots.back();
      const double duration =
          std::max(.3, (end - from).cwiseAbs().maxCoeff() / FLAGS_reposition_speed);
      for (int k = 1; k <= 8; ++k) {
        knots.push_back(from + k / 8. * (end - from));
        stamps.push_back(stamps.back() + duration / 8);
      }
    }
    const double reached = stamps.back();
    knots.push_back(knots.back());
    stamps.push_back(reached + 1e3);
    MatrixXd joints(20, knots.size()), tips(15, knots.size());
    VectorXd times(knots.size());
    for (size_t k = 0; k < knots.size(); ++k) {
      joints.col(k) = knots[k];
      tips.col(k) = kinematics.Positions(knots[k]);
      times[k] = stamps[k];
    }
    publish_path(times, tips, q_now, t, joints);
    return reached;
  };
  // The start, or a stage is over: freeze at q_now and hold (kHold).
  const auto llm_handover = [&](double t, const VectorXd& q_now, double error_now) {
    publish_joint_legs(t, q_now, 0, {});
    llm_phase = LlmPhase::kHold;
    llm_cleared = llm_pending = false;
    llm_feed.setZero();
    if (regrasps)
      std::printf("LLM: stage %d over at t=%.2f (error %.1f deg); holding still, "
                  "waiting for a proposal\n", regrasps, t, error_now);
    else
      std::printf("LLM: start at t=%.2f (error %.1f deg); holding still, waiting "
                  "for a proposal\n", t, error_now);
  };
  while (true) {
    // Drain the queue: always act on the newest state. Model setup takes
    // ~1.5 s after subscribing, and stale states would delay every command.
    // Bounded: the sim publishes ~5000 messages/s at 1 kHz, so "until quiet"
    // can spin.
    if (bus.HandleSubscriptions(20) > 0)
      for (int k = 0; k < 2000 && bus.HandleSubscriptions(1) > 0; ++k) {}
    if (!hand.count() || !cube.count()) continue;
    const double time = hand.message().utime * 1e-6;
    if (time <= last || cube.message().position.size() != 7 ||
        std::abs(time - cube.message().utime * 1e-6) > .05)
      continue;
    receiver.get_input_port().FixValue(receiver_context.get(), hand.message());
    const auto& state =
        receiver.get_output_port().Eval<systems::OutputVector<double>>(
            *receiver_context);
    pose_noise.get_input_port().FixValue(noise_context.get(), cube.message());
    const auto& measured_object =
        pose_noise.get_output_port().Eval<lcmt_object_state>(*noise_context);
    if (settings.controller.enable_object_pose_noise.value_or(false))
      drake::lcm::Publish(
          &bus, systems::NoisyObjectStateChannel(
                    settings.channels.object_state_channels.at(0)),
          measured_object);
    VectorXd object(13);
    object << Eigen::Map<const VectorXd>(measured_object.position.data(), 7),
        Eigen::Map<const VectorXd>(measured_object.velocity.data(), 6);
    object.head<4>().normalize();
    const VectorXd q = state.GetPositions();
    VectorXd x = kinematics.State(q, state.GetVelocities(), object);
    // A toy sim's floating tips, where its hand posture (IK) cannot reach.
    if (tip_state && tip_state->count() && tip_state->message().num_states == 30 &&
        std::abs(tip_state->message().utime * 1e-6 - time) < .01) {
      const Eigen::Map<const Eigen::VectorXf> tips(tip_state->message().state.data(), 30);
      x.head(15) = tips.head(15).cast<double>();
      x.segment(22, 15) = tips.tail(15).cast<double>();
    }
    // Hold-in-place reference for the OSC (joint model: the posture).
    const MatrixXd hold_joints = joint ? MatrixXd(q.replicate(1, 2)) : MatrixXd();
    if (FLAGS_probe) {
      static VectorXd target, normals;
      static double start = time;
      if (!target.size()) {
        target = x.head(15);
        normals = VectorXd::Zero(15);
        const drake::math::RigidTransformd X_WC(
            Eigen::Quaterniond(x[15], x[16], x[17], x[18]), x.segment<3>(19));
        const Vector3d half = Vector3d::Constant(kCubeSize / 2);
        for (int f = 0; f < kFingers; ++f) {
          if (FLAGS_probe_finger >= 0 && f != FLAGS_probe_finger) continue;
          const Vector3d c_C = X_WC.inverse() * Vector3d(x.segment<3>(3 * f));
          const Vector3d out_C = c_C - c_C.cwiseMax(-half).cwiseMin(half);
          const double gap = out_C.norm() - spheres[f].radius;
          const Vector3d n = -(X_WC.rotation() * out_C.normalized());
          normals.segment<3>(3 * f) = n;
          target.segment<3>(3 * f) += (gap + FLAGS_probe_depth) * n;
          std::printf("probe %s: gap %.2f mm, normal %.2f %.2f %.2f\n",
                      kFingerNames[f].c_str(), 1e3 * gap, n.x(), n.y(), n.z());
        }
      }
      std::vector<double> levels;
      std::stringstream list(FLAGS_probe_forces);
      for (std::string item; std::getline(list, item, ',');)
        levels.push_back(std::stod(item));
      const int k = std::min<int>((time - start) / 2, levels.size() - 1);
      VectorXd times(2);
      times << time, time + .1;
      drake::lcm::Publish(&bus, settings.channels.tracking_trajectory_actor_channel,
                          TrackingMessage(times, target.replicate(1, 2),
                                          (levels[k] * normals).replicate(1, 2),
                                          time));
      drake::lcm::Publish(&bus, settings.channels.c3_actual_state_channel,
                          StateMessage(x, time));
      drake::lcm::Publish(&bus, settings.channels.c3_target_state_channel,
                          StateMessage(target, time));
      last = time;
      continue;
    }
    if (!goal.size()) {
      goal = x;
      quat0 = x.segment<4>(15);
      goal.segment<4>(15) =
          FLAGS_roll_mpc
              ? RollGoal(x.segment<4>(15), FLAGS_roll_degrees * M_PI / 180)
              : YawGoal(x.segment<4>(15), FLAGS_yaw_degrees * M_PI / 180);
      final_quat = goal.segment<4>(15);
      if (FLAGS_waypoint_degrees > 0 && !FLAGS_roll_mpc &&
          std::abs(FLAGS_yaw_degrees) > FLAGS_waypoint_degrees) {
        waypoint = std::copysign(FLAGS_waypoint_degrees, FLAGS_yaw_degrees);
        goal.segment<4>(15) = YawGoal(quat0, waypoint * M_PI / 180);
      }
      goal.segment<3>(19) = FLAGS_goal_position == "current"
                                ? Vector3d(x.segment<3>(19))
                                : Vector3d(settings.initial_cube.tail<3>());
      goal[19] += FLAGS_cube_target_dx;
      goal[20] += FLAGS_cube_target_dy;
      goal.tail(21).setZero();
      final_position = goal.segment<3>(19);
      feedback_home = goal.segment<2>(19);
      // LLM mode: C3's nominal fingertip positions (the tip part of its
      // targets) stay these initial fingertips for every stage.
      if (FLAGS_llm) write_llm_limits(goal.head(15));
      q_goal = q;
      set_target(goal);
      set_final();
      stall.Reset(time);
    }
    // Success and stalls are judged on the final goal; C3 and the regrasp
    // planner aim at the current waypoint.
    VectorXd final_goal = goal;
    final_goal.segment<4>(15) = final_quat;
    // LLM mode: `goal` holds the stage subgoal; the query reads the task's.
    if (FLAGS_llm) final_goal.segment<3>(19) = final_position;
    const double error = CubeErrorDegrees(final_goal, x);
    const Eigen::Quaterniond to_goal =
        Eigen::Quaterniond(final_quat[0], final_quat[1], final_quat[2],
                           final_quat[3]) *
        Eigen::Quaterniond(x[15], x[16], x[17], x[18]).conjugate();
    const double yaw_error = std::abs(std::remainder(
        2 * std::atan2(to_goal.z(), to_goal.w()), 2 * M_PI)) * 180 / M_PI;
    if (FLAGS_llm) {
      const VectorXd tips = read_llm(llm_sample.message(), 15);
      llm_tips = tips.size() ? tips : VectorXd::Zero(15);
      if (llm_tips.isZero()) llm_cleared = true;
      // The mode is the previous update's.
      const bool active = FLAGS_pd ? pd->is_doing_c3() : controller.is_doing_c3();
      if (llm_phase == LlmPhase::kHandedOver && active) {
        llm_phase = LlmPhase::kActive;
        llm_feed.setZero();
        stall.Reset(time);
        std::printf("LLM: stage %d %s from t=%.2f\n", regrasps,
                    FLAGS_pd ? "playback" : "C3", time);
      }
      // At the start (stages end where the controller leaves C3, below).
      if (llm_phase == LlmPhase::kActive && !active) llm_handover(time, q, error);
      // A new proposal (PD: with its trajectory, starting at the sample).
      const VectorXd subgoal = read_llm(llm_subgoal.message(), 43);
      const auto& plan = llm_trajectory.message();
      bool plan_ready = !FLAGS_pd;
      if (FLAGS_pd && llm_trajectory.count() && plan.num_trajectories == 2 &&
          plan.metadata.datetime != llm_plan_id && !llm_tips.isZero()) {
        const LcmTrajectory saved(plan);
        plan_ready = saved.HasTrajectory("end_effector_position") &&
                     (saved.GetTrajectory("end_effector_position").datapoints.col(0) -
                      llm_tips).cwiseAbs().maxCoeff() <= .005;
      }
      if (llm_phase == LlmPhase::kHold && llm_cleared && !llm_pending &&
          subgoal.size() && !llm_tips.isZero() && plan_ready) {
        llm_adopted.resize(15 + 43);
        llm_adopted << llm_tips, subgoal;
        if (FLAGS_pd) llm_plan_id = plan.metadata.datetime;
        llm_cleared = false;
        llm_pending = true;
        // The stage's cube goal: the LLM subgoal (C3 reaches it through the
        // lookahead); success is still judged on the final goal.
        goal.segment<4>(15) = subgoal.segment<4>(15).normalized();
        goal.segment<3>(19) = subgoal.segment<3>(19);
        feedback_home = subgoal.segment<2>(19);
        resume = true;
        ++regrasps;
        std::printf("LLM: stage %d proposal at t=%.2f; subgoal error %.1f deg\n",
                    regrasps, time, CubeErrorDegrees(goal, x));
      }
      // Open, then curl to the sample (the postures from the curled grasp).
      if (llm_phase == LlmPhase::kHold && llm_pending) {
        VectorXd sample_q = FLAGS_curled_boxes ? box_seed : grasp_seed;
        for (int f = 0; f < kFingers; ++f) {
          const double miss =
              kinematics.FingerIk(f, llm_adopted.segment<3>(3 * f), &sample_q);
          if (miss > .002)
            std::printf("LLM: %s sample unreachable by %.1f mm\n",
                        kFingerNames[f].c_str(), 1e3 * miss);
        }
        llm_phase_end = publish_joint_legs(time, q, 0, {open_q, sample_q});
        llm_phase = LlmPhase::kCurl;
        llm_pending = false;
        std::printf("LLM: stage %d open and curl from t=%.2f to t=%.2f\n", regrasps,
                    time, llm_phase_end);
      }
      if (llm_phase == LlmPhase::kCurl && time >= llm_phase_end + FLAGS_regrasp_segment) {
        llm_phase = LlmPhase::kHandedOver;
        llm_feed = llm_adopted.head(15);
      }
      // While the wrapper moves the hand, the query sees repositioning mode.
      if (llm_phase != LlmPhase::kHandedOver && llm_phase != LlmPhase::kActive) {
        if (time - llm_status_time >= .05) {
          llm_status_time = time;
          lcmt_sampling_c3_debug debug{};
          debug.utime = std::llround(time * 1e6);
          debug.in_pose_tracking_mode = true;
          const auto& channels = settings.channels;
          drake::lcm::Publish(&bus, channels.sampling_c3_debug_channel, debug);
          drake::lcm::Publish(&bus, channels.c3_actual_state_channel, StateMessage(x, time));
          drake::lcm::Publish(&bus, channels.c3_target_state_channel,
                              StateMessage(goal, time));
          drake::lcm::Publish(&bus, channels.c3_final_target_state_channel,
                              StateMessage(final_goal, time));
        }
        last = time;
        continue;
      }
    }
    // LLM PD mode: LLMPDController repositions the tips to the sample, then
    // plays the LLM's fingertip trajectory; the fingertip OSC tracks either.
    if (FLAGS_pd) {
      // At the planning period, as wuji_LLM_pd_controller.
      if (pd_stamp >= 0 &&
          time - pd_stamp < params.sampling_c3_options.planning_dt_position - 1e-9)
        continue;
      pd_stamp = time;
      const VectorXd subgoal = read_llm(llm_subgoal.message(), 43);
      systems::TimestampedVector<double> measured(x);
      measured.set_timestamp(time);
      pd_context->SetTime(time);
      pd->get_input_port_lcs_state().FixValue(pd_context.get(), measured);
      pd->get_input_port_sample().FixValue(pd_context.get(), llm_feed);
      pd->get_input_port_target().FixValue(pd_context.get(),
                                           subgoal.size() ? subgoal : final_goal);
      pd->get_input_port_final_target().FixValue(pd_context.get(), final_goal);
      // The adopted plan, only while handed over.
      pd->get_input_port_ee_trajectory().FixValue(
          pd_context.get(), llm_phase == LlmPhase::kHandedOver
                                ? llm_trajectory.message()
                                : lcmt_saved_traj{});
      auto values = pd->AllocateDiscreteVariables();
      pd->CalcForcedDiscreteVariableUpdate(*pd_context, values.get());
      pd_context->get_mutable_discrete_state().SetFrom(*values);
      const auto& channels = settings.channels;
      // Playback over: freeze now, not LLMPDController's hold (it re-targets
      // the measured tips every update).
      if (llm_phase == LlmPhase::kActive && !pd->is_doing_c3())
        llm_handover(time, q, error);
      else
        drake::lcm::Publish(&bus, channels.tracking_trajectory_actor_channel,
                            pd->get_output_port_traj_execute_actor()
                                .Eval<lcmt_timestamped_saved_traj>(*pd_context));
      drake::lcm::Publish(&bus, channels.sampling_c3_debug_channel,
                          pd->get_output_port_debug().Eval<lcmt_sampling_c3_debug>(
                              *pd_context));
      drake::lcm::Publish(&bus, channels.c3_actual_state_channel, StateMessage(x, time));
      drake::lcm::Publish(&bus, channels.c3_target_state_channel,
                          StateMessage(subgoal.size() ? subgoal : final_goal, time));
      drake::lcm::Publish(&bus, channels.c3_final_target_state_channel,
                          StateMessage(final_goal, time));
      last = time;
      continue;
    }
    if (waypoint != 0 && CubeErrorDegrees(goal, x) < 30) {
      const double next = waypoint + std::copysign(FLAGS_waypoint_degrees, waypoint);
      waypoint = std::abs(next) >= std::abs(FLAGS_yaw_degrees) ? 0 : next;
      goal.segment<4>(15) =
          waypoint != 0 ? YawGoal(quat0, waypoint * M_PI / 180) : final_quat;
      set_final();
      if (FLAGS_lookahead_angle <= 0) set_target(goal);
      std::printf("WAYPOINT at t=%.2f: now %s\n", time,
                  waypoint != 0 ? std::to_string(waypoint).c_str() : "final");
    }
    if (done || error < FLAGS_success_degrees) {
      if (!done)
        std::printf("SUCCESS at t=%.2f, error %.2f deg, %d regrasps\n", time,
                    error, regrasps);
      done = true;
      // Hold the tips where they are (joint model: the posture at success;
      // shelf grasp: with the carrying fingers' MCPs at the grasp's).
      if (joint && !done_q.size()) {
        done_q = q;
        if (shelf)
          for (int f : {2, 3})
            done_q.segment<2>(4 * f) = settings.initial_q.segment<2>(4 * f);
      }
      VectorXd times(2);
      times << time, time + 1;
      publish_path(times, x.head(15).replicate(1, 2), q, time,
                   joint ? MatrixXd(done_q.replicate(1, 2)) : hold_joints);
      last = time;
      continue;
    }
    // Yaw success: judged on the resting pose once the settle release is
    // over (the fingers are off the cube, so it rests on the palm alone).
    if (settle_end > 0 && time >= settle_end) {
      settle_end = -1;
      const bool at_rest = x.segment<3>(37).norm() < .2 &&
                           x.segment<3>(40).norm() < .02 &&
                           std::abs(x[21] - settings.initial_cube[6]) < .02;
      if (FLAGS_success_yaw_degrees > 0 && at_rest &&
          yaw_error < FLAGS_success_yaw_degrees) {
        std::printf("SUCCESS at t=%.2f, yaw error %.2f deg (error %.2f deg), "
                    "%d regrasps\n", time, yaw_error, error, regrasps);
        done = true;
      }
    }
    if (time < reposition_end) {  // Repositioning: the OSC tracks the path.
      last = time;
      continue;
    }
    // Settle check: once the yaw alone is close, release (tips back off
    // radially, zero force) and judge the resting pose; the fingers tend to
    // hold the cube tilted. Not C3 time. If it fails, C3 resumes.
    // LLM mode: no (LLMC3Controller alone ends C3 stages).
    if (!FLAGS_llm && FLAGS_settle_yaw_degrees > 0 && time >= settle_ready) {
      if (yaw_error < FLAGS_settle_yaw_degrees) {
        MatrixXd path(15, 3);
        path.col(0) = x.head(15);
        for (int f = 0; f < kFingers; ++f) {
          const Vector3d tip = x.segment<3>(3 * f);
          // Shelf grasp: the middle and ring fingers carry the cube on their
          // first links; backing their tips off moves those links and drops it.
          const bool carries = shelf && (f == 2 || f == 3);
          path.block<3, 1>(3 * f, 1) =
              carries ? tip
                      : Vector3d(tip + FLAGS_regrasp_clearance *
                                           (tip - x.segment<3>(19)).normalized());
        }
        path.col(2) = path.col(1);
        VectorXd times(3);
        times << time, time + .3, time + 10;
        publish_path(times, path, q, time);
        reposition_end = time + .3 + FLAGS_settle_seconds;
        settle_end = reposition_end;
        settle_ready = reposition_end + 3;
        stall.Reset(reposition_end);
        resume = true;
        resume_contacts = x.head(15);
        std::printf("SETTLE at t=%.2f (yaw error %.1f deg, error %.1f deg)\n",
                    time, yaw_error, error);
        last = time;
        continue;
      }
    }
    if (FLAGS_llm)
      controller.get_input_port_sample().FixValue(context.get(), llm_feed);
    // From a standoff start, the first stage begins with a reposition onto
    // contact spots, like every later stage.
    const bool initial = !FLAGS_llm && FLAGS_tip_standoff > 0 && !regrasps &&
                         FLAGS_initial_reposition != "none";
    // LLM mode: LLMC3Controller decides when a stage has stalled.
    if (initial || (!FLAGS_llm && FLAGS_regrasp &&
                    stall.Update(time, FLAGS_success_yaw_degrees > 0 ? yaw_error : error))) {
      // Release first: planning takes ~1 s, and meanwhile the OSC would keep
      // applying the last C3 plan's final force.
      if (FLAGS_release_before_planning) {
        VectorXd hold_times(2);
        hold_times << time, time + 10;
        publish_path(hold_times, x.head(15).replicate(1, 2), q, time, hold_joints);
      }
      const auto plan_start = std::chrono::steady_clock::now();
      const bool flat_curl = FLAGS_regrasp_path == "flat_curl";
      MatrixXd flat_curl_joints;
      VectorXd flat_curl_durations;
      DRAKE_THROW_UNLESS(FLAGS_flat_curl_spots == "grasp" ||
                         FLAGS_flat_curl_spots == "ratchet");
      std::optional<RegraspPlan> ratchet_spots;
      if (flat_curl && FLAGS_flat_curl_spots == "ratchet")
        ratchet_spots = PlanRegrasp(&kinematics, settings.initial_q, homes, x, goal,
                                    "ratchet", FLAGS_regrasp_clearance, FLAGS_max_reach,
                                    &collision, shape, FLAGS_regrasp_gap,
                                    FLAGS_finger_separation, thumb_face,
                                    FLAGS_contact_gap);
      const RegraspPlan plan =
          flat_curl
              ? PlanFlatCurl(&kinematics, &collision, q, x,
                             FLAGS_curled_boxes ? box_seed : grasp_seed, grasp_spots,
                             settings.initial_cube, FLAGS_contact_gap,
                             FLAGS_reposition_margin, FLAGS_reposition_speed,
                             &flat_curl_joints, &flat_curl_durations, thumb_face,
                             pinky_face, ratchet_spots ? &*ratchet_spots : nullptr,
                             std::copysign(FLAGS_flat_curl_torque_offset,
                                           FLAGS_yaw_degrees),
                             curled_boxes.empty() ? nullptr : &curled_boxes,
                             FLAGS_box_joint_margin)
          : initial && FLAGS_initial_reposition == "grasp"
              ? PlanGraspReturn(&kinematics, grasp_seed, grasp_spots,
                                settings.initial_cube, x,
                                FLAGS_regrasp_clearance, FLAGS_max_reach, shape)
              : PlanRegrasp(&kinematics, settings.initial_q, homes, x, goal,
                            FLAGS_regrasp_mode, FLAGS_regrasp_clearance,
                            FLAGS_max_reach, &collision, shape,
                            FLAGS_regrasp_gap, FLAGS_finger_separation,
                            thumb_face, FLAGS_contact_gap);
      // Planning takes 1.2-1.5 s of wall time while the sim keeps running,
      // so the path starts at the current sim time, not at `time`.
      for (int k = 0; k < 400 && bus.HandleSubscriptions(1) > 0; ++k) {}
      const double wall = std::chrono::duration<double>(
                              std::chrono::steady_clock::now() - plan_start)
                              .count();
      // The sim runs in real time; the drained state may still be stale.
      const double now = std::max(hand.message().utime * 1e-6, time + wall);
      DRAKE_THROW_UNLESS(FLAGS_regrasp_path == "arc" ||
                         FLAGS_regrasp_path == "flatten" ||
                         (FLAGS_regrasp_path == "joint" && joint) || flat_curl);
      MatrixXd joint_path;
      const MatrixXd path =
          FLAGS_regrasp_path == "flatten"
              ? FlattenCurlPath(&kinematics, q, plan.q,
                                plan.targets, x, FLAGS_regrasp_clearance, 3,
                                &collision,
                                FLAGS_track_joint_path || joint ? &joint_path
                                                                : nullptr)
          : FLAGS_regrasp_sequential
              ? SequentialPath(x, plan.targets, FLAGS_regrasp_clearance, shape)
              : plan.path;
      VectorXd times(std::max<int>(path.cols(), 2));
      for (int k = 0; k < times.size(); ++k)
        times[k] = now + k * FLAGS_regrasp_segment;
      MatrixXd flat_curl_tips;
      if (flat_curl) {
        // Shelf grasp: the middle and ring fingers carry the cube on their
        // first links. Flattening them at the MCP drops it; instead their MCP
        // flexion and abduction return to the grasp's (re-leveling a sagged
        // shelf, and the next stage's posture goal with it). Their PIP/DIP
        // straighten (the flat knot's) and stay straight: a long flat shelf
        // (to y ~ 190 mm). Kept curled, their second links stand by the
        // cube's +y face and snap it back to every 90 deg of yaw.
        if (shelf)
          for (int k = 1; k < flat_curl_joints.cols(); ++k)
            for (int f : {2, 3}) {
              flat_curl_joints.block<2, 1>(4 * f, k) = settings.initial_q.segment<2>(4 * f);
              flat_curl_joints.block<2, 1>(4 * f + 2, k) =
                  k == 1 ? VectorXd(q.segment<2>(4 * f + 2))
                         : VectorXd(flat_curl_joints.block<2, 1>(4 * f + 2, 2));
            }
        // Six knots per leg: the fingertip OSC tracks the tips (straight
        // between knots) along the joint-space legs, with the postures.
        constexpr int kSub = 6;
        const int legs = flat_curl_joints.cols() - 1;
        joint_path.resize(20, legs * kSub + 1);
        times.resize(legs * kSub + 1);
        joint_path.col(0) = flat_curl_joints.col(0);
        times[0] = now;
        for (int leg = 0; leg < legs; ++leg)
          for (int k = 1; k <= kSub; ++k) {
            const int i = leg * kSub + k;
            joint_path.col(i) = flat_curl_joints.col(leg) +
                                k / double(kSub) *
                                    (flat_curl_joints.col(leg + 1) - flat_curl_joints.col(leg));
            times[i] = times[i - 1] + flat_curl_durations[leg] / kSub;
          }
        flat_curl_tips.resize(15, joint_path.cols());
        for (int k = 0; k < joint_path.cols(); ++k)
          flat_curl_tips.col(k) = kinematics.Positions(joint_path.col(k));
        std::printf("FLAT-CURL legs (s): retract %.2f flatten %.2f curl %.2f "
                    "approach %.2f\n", flat_curl_durations[0], flat_curl_durations[1],
                    flat_curl_durations[2], flat_curl_durations[3]);
      } else if (FLAGS_regrasp_path == "joint") {
        VectorXd durations;
        joint_path = JointRepositionPath(&kinematics, &collision, q, plan, x,
                                         FLAGS_reposition_margin,
                                         FLAGS_reposition_speed, &durations);
        times.resize(joint_path.cols());
        times[0] = now;
        for (int k = 1; k < times.size(); ++k) times[k] = times[k - 1] + durations[k - 1];
        std::printf("JOINT PATH legs (s): retract %.2f transfer %.2f %.2f approach %.2f\n",
                    durations[0], durations[1], durations[2], durations[3]);
      }
      publish_path(times,
                   flat_curl ? flat_curl_tips
                             : path.cols() > 1 ? path : MatrixXd(path.replicate(1, 2)),
                   q, now, joint_path);
      reposition_end = times[times.size() - 1] + FLAGS_regrasp_segment;
      ++regrasps;
      std::printf("REGRASP %d at t=%.2f (error %.1f deg, planned in %.2f s wall,"
                  " path starts at t=%.2f), placed:",
                  regrasps, time, error, wall, now);
      for (int f = 0; f < kFingers; ++f) std::printf(" %d", int(plan.placed[f]));
      if (flat_curl) {
        std::printf(" | targets - cube center (mm):");
        for (int f = 0; f < kFingers; ++f)
          std::printf(" [%.0f %.0f %.0f]", 1e3 * (plan.targets[3 * f] - x[19]),
                      1e3 * (plan.targets[3 * f + 1] - x[20]),
                      1e3 * (plan.targets[3 * f + 2] - x[21]));
      }
      std::printf("\n");
      stall.Reset(reposition_end);
      resume = true;
      resume_contacts = plan.contacts.size() ? plan.contacts : plan.targets;
      last = time;
      continue;
    }
    if (FLAGS_position_feedback > 0) {
      Eigen::Vector2d offset =
          FLAGS_position_feedback * (feedback_home - x.segment<2>(19));
      if (offset.norm() > .02) offset *= .02 / offset.norm();
      goal.segment<2>(19) = feedback_home + offset;
      set_final();
      if (FLAGS_lookahead_angle <= 0) set_target(goal);
    }
    if (FLAGS_lookahead_angle > 0)
      set_target(lookahead(x));
    if (resume) fresh_stage = true;
    if (resume) {  // First solve after a regrasp: aim at the new spots.
      // The tips stop `regrasp_gap` short; C3's tip goal is the contact.
      // LLM mode: the initial fingertips, set at the start (C3's nominal tips).
      if (!FLAGS_llm)
        goal.head(15) = resume_contacts.size() ? resume_contacts : VectorXd(x.head(15));
      // The stage's contact spots in the cube frame (tips_follow_cube).
      {
        const Eigen::Quaterniond cube_q(x[15], x[16], x[17], x[18]);
        const Eigen::Matrix3d R = cube_q.normalized().toRotationMatrix();
        spots_in_cube.resize(15);
        for (int f = 0; f < kFingers; ++f)
          spots_in_cube.segment<3>(3 * f) =
              R.transpose() * (goal.segment<3>(3 * f) - x.segment<3>(19));
      }
      if (joint) {  // The posture that puts the tips on those spots.
        q_goal = q;
        for (int f = 0; f < kFingers; ++f)
          kinematics.FingerIk(f, goal.segment<3>(3 * f), &q_goal);
      }
      set_final();
      if (FLAGS_lookahead_angle <= 0) set_target(goal);
      // The lookahead target is set before this; refresh it with the new goal.
      if (FLAGS_lookahead_angle > 0)
        set_target(lookahead(x));
      resume = false;
    }
    // Workspace boxes follow the tips (a fixed rule, independent of the
    // regrasp), so the initial state is always feasible. LLM mode: also the
    // sample, from which LLMC3Controller plans while repositioning.
    const bool llm_sample_set = FLAGS_llm && !llm_feed.isZero();
    const auto contain = [&](const FingertipLimits& limits, double margin) {
      const FingertipLimits around_tips = ContainTips(limits, x, margin);
      return llm_sample_set ? ContainTips(around_tips, llm_feed, margin) : around_tips;
    };
    if (!joint) {
      if (FLAGS_curled_boxes) {
        controller.set_end_effector_workspace_limits(contain(curled_boxes, 5e-4));
      } else if (FLAGS_reachable_workspace) {
        if (stage_limits.empty() || fresh_stage) {
          const auto start = std::chrono::steady_clock::now();
          stage_limits = FingertipWorkspace(&kinematics, q, FLAGS_max_reach);
          if (stage_limits.size() && !reported_workspace_time) {
            std::printf("reachable workspace computed in %.0f ms\n",
                        1e3 * std::chrono::duration<double>(
                                  std::chrono::steady_clock::now() - start)
                                  .count());
            reported_workspace_time = true;
          }
        }
        controller.set_end_effector_workspace_limits(contain(stage_limits, .002));
      } else {
        controller.set_end_effector_workspace_limits(
            contain(TipBoxes(x, FLAGS_tip_box_halfwidth), 0));
      }
    }
    fresh_stage = false;
    context->SetTime(time);
    const auto& velocity_limits = params.sampling_c3_options.ee_velocity_limits;
    // C3 bounds the actor velocities at the initial knot too: clip them.
    VectorXd c3_state;
    if (joint) {
      c3_state = JointState(q, state.GetVelocities(), object);
      // The sim's joint limits are compliant; C3 bounds the initial state.
      c3_state.head<20>() =
          c3_state.head<20>()
              .cwiseMax(kinematics.lower + VectorXd::Constant(20, 1e-4))
              .cwiseMin(kinematics.upper - VectorXd::Constant(20, 1e-4));
      const VectorXd upper = kinematics.plant.GetVelocityUpperLimits().cwiseMin(
          velocity_limits[1]);
      const VectorXd lower = kinematics.plant.GetVelocityLowerLimits().cwiseMax(
          velocity_limits[0]);
      c3_state.segment<20>(27) =
          c3_state.segment<20>(27).cwiseMax(.99 * lower).cwiseMin(.99 * upper);
    } else {
      c3_state = ClipTipVelocities(x, .99 * velocity_limits[0],
                                   .99 * velocity_limits[1]);
    }
    std::vector<systems::LLMC3Controller::StateConstraint> extra;
    if (!joint && FLAGS_tip_z_band > 0) {
      // Tip z - cube z within each finger's band (relaxed to admit the
      // current state and the LLM sample).
      for (int f = 0; f < kFingers; ++f) {
        Eigen::RowVectorXd row = Eigen::RowVectorXd::Zero(c3_state.size());
        row[3 * f + 2] = 1;
        row[21] = -1;
        const double now = row.dot(c3_state);
        const double sample = llm_sample_set ? llm_feed[3 * f + 2] - c3_state[21] : now;
        extra.push_back({row, std::min({z_bands[f][0], now - 5e-4, sample - 5e-4}),
                         std::max({z_bands[f][1], now + 5e-4, sample + 5e-4})});
      }
    }
    if (FLAGS_finger_separation > 0) {
      // n . (p_i - p_j) >= d at every knot, n the current unit direction;
      // relaxed to the current distance (minus 1 mm) when already closer,
      // and likewise for the LLM sample.
      std::vector<systems::LLMC3Controller::StateConstraint> separation;
      const MatrixXd J = joint ? kinematics.Jacobian(c3_state.head<20>())
                               : MatrixXd();
      const VectorXd tips =
          joint ? kinematics.Positions(c3_state.head<20>()) : VectorXd(x.head(15));
      for (int i = 0; i < kFingers; ++i)
        for (int j = i + 1; j < kFingers; ++j) {
          const Vector3d delta = tips.segment<3>(3 * i) - tips.segment<3>(3 * j);
          const double distance = delta.norm();
          if (distance < 1e-6 || distance > FLAGS_finger_separation + .02) continue;
          const Vector3d n = delta / distance;
          const double bound = std::min(FLAGS_finger_separation, distance - .001);
          Eigen::RowVectorXd row = Eigen::RowVectorXd::Zero(c3_state.size());
          double lower = bound;
          if (joint) {
            const Eigen::RowVectorXd g =
                n.transpose() * (J.middleRows<3>(3 * i) - J.middleRows<3>(3 * j));
            row.head(20) = g;
            lower = bound - distance + g.dot(c3_state.head<20>());
          } else {
            row.segment<3>(3 * i) = n.transpose();
            row.segment<3>(3 * j) = -n.transpose();
            if (llm_sample_set)
              lower = std::min(lower, n.dot(llm_feed.segment<3>(3 * i) -
                                            llm_feed.segment<3>(3 * j)) - .001);
          }
          separation.push_back({row, lower, 1e9});
        }
      extra.insert(extra.end(), separation.begin(), separation.end());
    }
    controller.set_extra_state_constraints(extra);
    systems::TimestampedVector<double> measured(c3_state);
    measured.set_timestamp(time);
    controller.get_input_port_lcs_state().FixValue(context.get(), measured);
    auto discrete = controller.AllocateDiscreteVariables();
    controller.CalcForcedDiscreteVariableUpdate(*context, discrete.get());
    context->get_mutable_discrete_state().SetFrom(*discrete);
    const auto& channels = settings.channels;
    const auto& plan_message =
        controller.get_output_port_traj_execute_actor()
            .Eval<lcmt_timestamped_saved_traj>(*context);
    if (FLAGS_llm && llm_phase == LlmPhase::kActive && !controller.is_doing_c3()) {
      // LLMC3Controller's progress check ended the stage in this solve:
      // freeze at the newest measured posture (the solve's is one solve old),
      // not at the controller's hold, which re-targets the tips every solve.
      for (int k = 0; k < 2000 && bus.HandleSubscriptions(0) > 0; ++k) {}
      receiver.get_input_port().FixValue(receiver_context.get(), hand.message());
      llm_handover(hand.message().utime * 1e-6,
                   receiver.get_output_port()
                       .Eval<systems::OutputVector<double>>(*receiver_context)
                       .GetPositions(),
                   error);
    } else if (joint || FLAGS_execute == "full") {
      drake::lcm::Publish(&bus, channels.tracking_trajectory_actor_channel,
                          plan_message);
    } else {
      DRAKE_THROW_UNLESS(FLAGS_execute == "hold" ||
                         FLAGS_execute == "positions" ||
                         FLAGS_execute == "forces");
      const LcmTrajectory plan(plan_message.saved_traj);
      const auto& p = plan.GetTrajectory("end_effector_position_target");
      const auto& u = plan.GetTrajectory("end_effector_force_target");
      const MatrixXd hold = x.head(15).replicate(1, p.time_vector.size());
      auto message = TrackingMessage(
          p.time_vector, FLAGS_execute == "positions" ? p.datapoints : hold,
          FLAGS_execute == "forces" ? u.datapoints
                                    : MatrixXd::Zero(15, p.time_vector.size()),
          time);
      message.utime = plan_message.utime;
      drake::lcm::Publish(&bus, channels.tracking_trajectory_actor_channel,
                          message);
    }
    drake::lcm::Publish(
        &bus, channels.c3_object_curr_plan_channel,
        controller.get_output_port_c3_solution_curr_plan_object()
            .Eval<lcmt_timestamped_saved_traj>(*context));
    drake::lcm::Publish(
        &bus, channels.c3_actor_curr_plan_channel,
        controller.get_output_port_c3_solution_curr_plan_actor()
            .Eval<lcmt_timestamped_saved_traj>(*context));
    // The query (LLM mode) reads LLMC3Controller's mode from the debug
    // message, the fingertip state, and the task's final goal.
    drake::lcm::Publish(&bus, channels.sampling_c3_debug_channel,
                        controller.get_output_port_debug()
                            .Eval<lcmt_sampling_c3_debug>(*context));
    drake::lcm::Publish(&bus, channels.c3_actual_state_channel,
                        StateMessage(x, time));
    drake::lcm::Publish(&bus, channels.c3_final_target_state_channel,
                        StateMessage(FLAGS_llm ? final_goal : goal, time));
    drake::lcm::Publish(&bus, channels.c3_target_state_channel,
                        StateMessage(goal, time));
    last = time;
  }
  return 0;
}
}  // namespace dairlib::wuji

int main(int argc, char** argv) { return dairlib::wuji::DoMain(argc, argv); }
