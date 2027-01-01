#pragma once

#include <optional>

#include <drake/common/yaml/yaml_io.h>

#include "common/file_utils.h"
#include "examples/deform/tool.h"

#include "drake/common/yaml/yaml_read_archive.h"

/* Reduction type options:
    0. kSupportDirections:  grabs support points along specified directions. */
enum ReducedModelTypes {
  kSupportDirections,
};

/* Methods for spring constant computation from tetrahedral mesh:
    0. kVanGelder:  "Approximate simulation of elastic membranes by triangulated
       spring meshes" 1998
    1. kLloydEtAl:  "Identification of spring parameters for deformable object
       simulation" 2007 */
enum SpringConstantMethods {
  kVanGelder,
  kLloydEtAl,
};

struct ReducedModelParams {
  ReducedModelTypes reduction_type;
  std::vector<Eigen::Vector3d> support_directions_vec;
  std::vector<Eigen::Vector4i> tetrahedra_vec;
  SpringConstantMethods spring_constant_method;
  double sim_youngs_modulus;
  double sim_yield_stress;
  double sim_to_control_stiffness_multiplier;
  double sim_density;
  double sim_to_control_density_multiplier;
  Eigen::Vector3d object_half_widths;

  // T-006: optional 9th node p, the dough point closest to the end effector
  // (see examples/deform/ninth_vertex.h).  The floors keep p's springs and
  // mass usable when its two tetrahedra are thin.
  bool use_ninth_vertex{false};
  double ninth_vertex_min_volume{0};  // [m^3]
  double ninth_vertex_min_mass{0};    // [kg]
  // T-031: if > 0, p connects through the body with this total normal yield
  // force [N] (ApplyNinthVertexDentJoints) instead of to its face's corners.
  std::optional<double> ninth_vertex_dent_yield;
  // T-060: if > 0 [Pa] (with ninth_vertex_dent_yield), the yield force of p's
  // joints in a rollout is this pressure times the area of the EE sphere that
  // is in contact with the dough along the planned path.  A shallow dent then
  // gives way before the dough slides, a deep one carries the dough along.
  std::optional<double> ninth_vertex_contact_pressure;
  // T-078: lower bound of that yield force [N], default 0.05.  It should exceed
  // p's weight (0.1 N at 0.01 kg): when a plan slides the EE along the dough
  // without entering it, p otherwise falls and drags the nodes along.
  std::optional<double> ninth_vertex_min_yield;
  // T-100, ablation: joints that are springs instead of plastic, with the
  // stiffness the network has (yield force * youngs_modulus / (yield_stress *
  // length)) and at rest where the dough is observed.  "ninth": the joints of
  // the 9th node; "all": every joint.  Unset: every joint is plastic.
  std::optional<std::string> elastic_joints;
  // T-109: the 8 support nodes are one rigid body, and only the 9th node is
  // joined to it, by its 4 plastic joints.  The joints between the support nodes
  // and their complementarity variables are gone, and C3 plans in the body's
  // rigid motion instead of the node positions.  The weights of the internal
  // contacts (g_internal_slack, ...) then have 4 (sigma: 8) entries.
  std::optional<bool> rigid_support;
  // T-109: C3 scales forces by |A| / |D|, which depends on the joints that are
  // gone; this factor on the scale makes up for that (default 1).
  std::optional<double> rigid_support_force_scale;
  // T-060: if > 0 [m], p lies in the mean direction of the particles near the
  // EE (weights exp(-(distance - closest) / this)), at the closest distance,
  // instead of at the closest particle.  Particles are 7 mm apart.
  std::optional<double> ninth_vertex_softness;
  // T-022: LCS node collision sphere radius [m]; <= 0 keeps the URDF's 1 cm.
  double lcs_node_collision_radius{-1};
  // T-073: radius of the spherical tip [m].  Default: that of
  // end_effector_full.urdf.  The simulator needs the same tip
  // (run_sim_headless.sh --tool-radius).
  std::optional<double> ee_radius;
  // T-090: if set, the tip is a horizontal roller with round ends instead of a
  // sphere: [length of its axis without the ends [m], direction of the axis from
  // world x [rad]], with radius ee_radius (run_sim_headless.sh --tool-roller).
  std::optional<std::vector<double>> ee_roller;
  // T-091: if set, the arm can turn the roller about the vertical axis, and the
  // planner chooses the direction of its axis (from world x [rad]) with each
  // start location, among these.  Must contain ee_roller's direction, which the
  // tool has at the start.  The arm's controller must track the orientation
  // (franka_osc_controller --track_orientation; run_sim_headless.sh sets it).
  std::optional<std::vector<double>> ee_roller_yaws;
  // T-054: mass of the LCS end effector [kg], without gravity.  The OSC
  // cancels gravity and tracks the EE's acceleration, so a force on the real EE
  // moves the Franka's operational-space mass (7-27 kg at the dough poses,
  // analysis/franka_effective_mass.cc), not the URDF's 57 g.  Set
  // Kp/Kd_for_ee_pd_rollout to this mass times the OSC gains with it.
  std::optional<double> ee_effective_mass;
  // T-079: fixed boxes [x_min, y_min, z_min, x_max, y_max, z_max] in the world
  // frame, as in the simulator's `walls`.  The nodes contact them (fourth entry
  // of resolve_contacts_to_lists and mu_per_pair_type), predicted particles
  // stop at them, and samples and strokes keep the EE out of them.
  std::optional<std::vector<std::vector<double>>> walls;
  // T-034: if true (with use_ninth_vertex), the EE can contact only p in the
  // LCS.  p is by construction the dough point closest to the EE or sample,
  // so contacts with the 8 support-point spheres are fictitious: at the
  // rounded MPM corners they protrude past the dough and let side samples
  // plan pushes on nothing.  The EE-object counts in resolve_contacts_to_lists
  // must then be at most 1.
  std::optional<bool> ee_contacts_ninth_vertex_only;
  // T-028: soft support points.  Each node is the weighted mean of the
  // particles whose projection on its (unit) support direction is within this
  // distance [m] of the maximum, with weights falling linearly from 1 at the
  // maximum to 0.  The argmax (unset or <= 0) flips between distant particles
  // when an edge or face of the dough is perpendicular to the direction.
  std::optional<double> support_softness;
  // T-093: if > 0 [m], two nodes whose support directions differ only in the
  // sign of z may not be closer than this.  On a thin tongue at a corner of the
  // dough both directions find the same particle; the tetrahedra there then
  // have no volume and C3's QPs fail.  Both nodes are found again with more
  // weight on z until they are this far apart.  Other nodes do not change.
  std::optional<double> support_min_gap;
  // T-086: if set, the controller does not see the simulator's particles but a
  // cloud filled in under a height image of the free surface, with this noise
  // per pixel [m] (depth_observation.h).
  std::optional<double> depth_camera_noise;

  // Build as matrix type when serializing.
  Eigen::Matrix3Xd support_directions;
  Eigen::Matrix4Xi tetrahedra;

  // Separate effective Young's modulus, yield stress, and mass for the reduced
  // model.
  double youngs_modulus;
  double yield_stress;
  double mass;
  double density;  // reduced-model density [kg/m^3]

  double tip_radius() const { return ee_radius.value_or(0.0195); }
  dairlib::systems::Tool tool() const {
    if (!ee_roller.has_value()) return {tip_radius()};
    DRAKE_THROW_UNLESS(ee_roller->size() == 2);
    return {tip_radius(), ee_roller->at(0) / 2, ee_roller->at(1)};
  }
  /// The tool in each of its directions (one entry if it does not turn).
  std::vector<dairlib::systems::Tool> tools() const {
    if (!ee_roller_yaws.has_value()) return {tool()};
    DRAKE_THROW_UNLESS(ee_roller.has_value() && ee_roller->size() == 2);
    std::vector<dairlib::systems::Tool> tools;
    for (double yaw : *ee_roller_yaws) {
      tools.emplace_back(tip_radius(), ee_roller->at(0) / 2, yaw);
    }
    DRAKE_THROW_UNLESS(!tools.empty());
    return tools;
  }

  int num_nodes() const {
    return support_directions.cols() + (use_ninth_vertex ? 1 : 0);
  }

  template <typename Archive>
  void Serialize(Archive* a) {
    ENUM_DESERIALIZE(a, reduction_type);
    ENUM_DESERIALIZE(a, spring_constant_method);
    a->Visit(DRAKE_NVP(support_directions_vec));
    a->Visit(DRAKE_NVP(support_softness));
    a->Visit(DRAKE_NVP(support_min_gap));
    a->Visit(DRAKE_NVP(tetrahedra_vec));
    a->Visit(DRAKE_NVP(sim_youngs_modulus));
    a->Visit(DRAKE_NVP(sim_yield_stress));
    a->Visit(DRAKE_NVP(sim_to_control_stiffness_multiplier));
    a->Visit(DRAKE_NVP(sim_density));
    a->Visit(DRAKE_NVP(sim_to_control_density_multiplier));
    a->Visit(DRAKE_NVP(object_half_widths));
    a->Visit(DRAKE_NVP(use_ninth_vertex));
    a->Visit(DRAKE_NVP(ninth_vertex_min_volume));
    a->Visit(DRAKE_NVP(ninth_vertex_min_mass));
    a->Visit(DRAKE_NVP(ninth_vertex_dent_yield));
    a->Visit(DRAKE_NVP(ninth_vertex_contact_pressure));
    a->Visit(DRAKE_NVP(ninth_vertex_min_yield));
    a->Visit(DRAKE_NVP(elastic_joints));
    a->Visit(DRAKE_NVP(rigid_support));
    a->Visit(DRAKE_NVP(rigid_support_force_scale));
    a->Visit(DRAKE_NVP(ninth_vertex_softness));
    a->Visit(DRAKE_NVP(lcs_node_collision_radius));
    a->Visit(DRAKE_NVP(ee_radius));
    a->Visit(DRAKE_NVP(ee_roller));
    a->Visit(DRAKE_NVP(ee_roller_yaws));
    a->Visit(DRAKE_NVP(ee_effective_mass));
    a->Visit(DRAKE_NVP(ee_contacts_ninth_vertex_only));
    a->Visit(DRAKE_NVP(walls));
    a->Visit(DRAKE_NVP(depth_camera_noise));

    // Convert vectors to matrices.
    support_directions.resize(3, support_directions_vec.size());
    for (size_t i = 0; i < support_directions_vec.size(); i++) {
      support_directions.col(i) = support_directions_vec[i];
    }
    tetrahedra.resize(4, tetrahedra_vec.size());
    for (size_t i = 0; i < tetrahedra_vec.size(); i++) {
      tetrahedra.col(i) = tetrahedra_vec[i];
    }

    // Perform checking on the compatibility of the support directions and
    // tetrahedra.
    for (int i = 0; i < tetrahedra.cols(); i++) {
      for (int j = 0; j < 4; j++) {
        int idx = tetrahedra(j, i);
        if (idx < 0 || idx >= support_directions.cols()) {
          throw std::runtime_error(
              "Tetrahedra indices are out of bounds of support directions.");
        }
      }
    }

    // Set the Young's modulus, yield stress, and mass for the reduced model.
    youngs_modulus = sim_youngs_modulus * sim_to_control_stiffness_multiplier;
    yield_stress = sim_yield_stress * sim_to_control_stiffness_multiplier;
    density = sim_density * sim_to_control_density_multiplier;
    mass = density * (2.0 * object_half_widths).prod();
  }
};
