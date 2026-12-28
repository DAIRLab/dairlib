#include "generate_samples.h"

#include <math.h>

#include <algorithm>
#include <iostream>

#include "common/math_utils.h"
#include "multibody/geom_geom_collider.h"

namespace dairlib {

using drake::AutoDiffVecXd;
using drake::AutoDiffXd;
using drake::SortedPair;
using drake::geometry::FrameId;
using drake::geometry::GeometryId;
using drake::geometry::QueryObject;
using drake::geometry::Shape;
using drake::geometry::SignedDistancePair;
using drake::geometry::Sphere;
using drake::math::RigidTransform;
using drake::multibody::Body;
using drake::multibody::MultibodyPlant;
using drake::systems::Context;
using Eigen::Matrix3d;
using Eigen::Quaterniond;
using Eigen::Vector3d;
using Eigen::VectorXd;
using multibody::GeomGeomCollider;
using std::vector;

namespace systems {

namespace {
// The rejection loops in GenerateSampleStates would spin forever when no
// candidate is acceptable, e.g. when every candidate lies outside the
// workspace or within unsuccessful_radius of a past unsuccessful sample.  That
// hung the deform controller in a Dec 20 lockstep run (seed 7, t = 37 s).
// Returns true (stop retrying) once the sample is acceptable; after
// max_attempts rejections, also when it passes the workspace check alone;
// after 2 * max_attempts rejections, it replaces the sample with the current
// EE location (always a valid, if uninformative, sample).
bool SampleAcceptedOrGiveUp(VectorXd* candidate_state, const VectorXd& x_lcs,
                            int* rejections,
                            const SamplingParams& sampling_params,
                            const SamplingC3Options& sampling_c3_options,
                            const Eigen::MatrixXd& unsuccessful_samples) {
  if (SampleIsAcceptable(*candidate_state, sampling_params,
                         sampling_c3_options, unsuccessful_samples)) {
    return true;
  }
  static int n_warnings = 0;
  const int limit = std::max(sampling_params.max_attempts, 1);
  ++*rejections;
  if (*rejections >= limit &&
      (!sampling_params.filter_samples_for_safety ||
       IsSampleInWorkspace(*candidate_state, sampling_c3_options))) {
    if (n_warnings++ < 20) {
      std::cerr << "Warning: no sample avoids past unsuccessful samples after "
                << *rejections << " tries; keeping one near them."
                << std::endl;
    }
    return true;
  }
  if (*rejections >= 2 * limit) {
    candidate_state->head(3) = x_lcs.head(3);
    if (n_warnings++ < 20) {
      std::cerr << "Warning: no acceptable sample after " << *rejections
                << " tries; using the current EE location." << std::endl;
    }
    return true;
  }
  return false;
}
}  // namespace

// Public call for generating samples.
vector<VectorXd> GenerateSampleStates(
    const int& n_q, const int& n_v, const int& n_u, const VectorXd& x_lcs,
    const bool& is_doing_c3, const SamplingParams& sampling_params,
    const SamplingC3Options& sampling_c3_options, MultibodyPlant<double>& plant,
    Context<double>* context, MultibodyPlant<AutoDiffXd>& plant_ad,
    Context<AutoDiffXd>* context_ad,
    const vector<vector<SortedPair<GeometryId>>>& contact_geoms,
    vector<Face> faces, vector<double> face_bins,
    vector<vector<Face>> faces_per_object,
    vector<vector<double>> face_bins_per_object,
    vector<double> total_area_per_object, vector<bool> object_on_target,
    const MatrixXd& unsuccessful_sample_buffer,
    const vector<GeometryId>& internal_contact_geoms) {
  // Determine number of samples based on mode.
  int num_samples;
  if (is_doing_c3) {
    num_samples = sampling_params.num_additional_samples_c3;
  } else {
    num_samples = sampling_params.num_additional_samples_repos;
  }
  vector<VectorXd> candidate_states(num_samples);
  // Initialize all candidate states to be the same as the current LCS state.
  // NOTE:  A naive step might be to set the sample EE velocities to zero, but
  // in practice this can cause undesired cost differences between the current
  // location and the candidate states.  Keeping the current EE velocity the
  // same across all samples is an equalizer.
  for (int i = 0; i < num_samples; i++) {
    candidate_states[i] = x_lcs;
  }
  const auto& query_port = plant.get_geometry_query_input_port();
  const auto& query_object =
      query_port.template Eval<QueryObject<double>>(*context);

  // Split function calls based on sampling strategy.
  SamplingStrategy strategy = sampling_params.sampling_strategy;
  if (strategy == SamplingStrategy::kRadiallySymmetric) {
    for (int i = 0; i < num_samples; i++) {
      candidate_states[i].head(3) = RadiallySymmetricSampling(
          n_q, n_v, x_lcs, num_samples, i, sampling_params.sampling_radius,
          sampling_params.sampling_height);
      if (!SampleIsAcceptable(candidate_states[i], sampling_params,
                              sampling_c3_options,
                              unsuccessful_sample_buffer)) {
        throw std::runtime_error(
            "Error:  Radially symmetric sample location is outside workspace.");
      }
    }
  } else if (strategy == SamplingStrategy::kRandomOnCircle) {
    for (int i = 0; i < num_samples; i++) {
      int rejections = 0;
      do {
        candidate_states[i].head(3) = RandomOnCircleSampling(
            n_q, n_v, x_lcs, sampling_params.sampling_radius,
            sampling_params.sampling_height);
      } while (!SampleAcceptedOrGiveUp(
                   &candidate_states[i], x_lcs, &rejections, sampling_params,
                   sampling_c3_options, unsuccessful_sample_buffer));
    }
  } else if (strategy == SamplingStrategy::kRandomOnSphere) {
    for (int i = 0; i < num_samples; i++) {
      int rejections = 0;
      do {
        candidate_states[i].head(3) = RandomOnSphereSampling(
            n_q, n_v, x_lcs, sampling_params.sampling_radius,
            sampling_params.min_angle_from_vertical,
            sampling_params.max_angle_from_vertical);
      } while (!SampleAcceptedOrGiveUp(
                   &candidate_states[i], x_lcs, &rejections, sampling_params,
                   sampling_c3_options, unsuccessful_sample_buffer));
    }
  } else if (strategy == SamplingStrategy::kRandomOnSphereAroundDeformable) {
    DRAKE_DEMAND(internal_contact_geoms.size() > 0);
    DRAKE_DEMAND(object_on_target.size() == internal_contact_geoms.size());
    double ee_radius = GetEERadius(query_object, contact_geoms);
    double node_radius = GetNodeRadius(query_object, internal_contact_geoms);
    for (int i = 0; i < num_samples; i++) {
      int rejections = 0;
      do {
        candidate_states[i].head(3) = RandomOnSphereAroundDeformableSampling(
            n_q, n_v, x_lcs, internal_contact_geoms.size(), ee_radius,
            node_radius, sampling_params.sample_projection_clearance,
            sampling_params.min_angle_from_vertical,
            sampling_params.max_angle_from_vertical, object_on_target,
            sampling_params.avoid_sampling_by_nodes_near_their_goal,
            sampling_params.max_attempts);
      } while (!SampleAcceptedOrGiveUp(
                   &candidate_states[i], x_lcs, &rejections, sampling_params,
                   sampling_c3_options, unsuccessful_sample_buffer));
    }
  } else if (strategy ==
             SamplingStrategy::kRandomAroundDeformableFixedDistance) {
    DRAKE_DEMAND(internal_contact_geoms.size() > 0);
    DRAKE_DEMAND(object_on_target.size() == internal_contact_geoms.size());
    double ee_radius = GetEERadius(query_object, contact_geoms);
    double node_radius = GetNodeRadius(query_object, internal_contact_geoms);
    for (int i = 0; i < num_samples; i++) {
      int rejections = 0;
      do {
        candidate_states[i].head(3) =
            RandomAroundDeformableFixedDistanceSampling(
                n_q, n_v, x_lcs, internal_contact_geoms.size(), ee_radius,
                node_radius, sampling_params.sample_projection_clearance,
                sampling_params.min_angle_from_vertical,
                sampling_params.max_angle_from_vertical, object_on_target,
                sampling_params.avoid_sampling_by_nodes_near_their_goal,
                sampling_params.max_attempts);
      } while (!SampleAcceptedOrGiveUp(
                   &candidate_states[i], x_lcs, &rejections, sampling_params,
                   sampling_c3_options, unsuccessful_sample_buffer));
    }
  } else if (strategy == SamplingStrategy::kFixed) {
    if (num_samples > sampling_params.fixed_sample_locations.size()) {
      throw std::runtime_error(
          "Error:  More fixed samples requested than provided.");
    }
    for (int i = 0; i < num_samples; i++) {
      if (sampling_params.fixed_sample_locations.cols() != 3) {
        throw std::runtime_error("Error:  Fixed sample locations must be 3D.");
      }
      candidate_states[i].head(3) =
          FixedSample(sampling_params.fixed_sample_locations.row(i));
      if (!SampleIsAcceptable(candidate_states[i], sampling_params,
                              sampling_c3_options,
                              unsuccessful_sample_buffer)) {
        throw std::runtime_error(
            "Error:  Fixed sample location is outside workspace.");
      }
    }
  } else if (strategy == SamplingStrategy::kRandomOnPerimeter) {
    for (int i = 0; i < num_samples; i++) {
      int rejections = 0;
      do {
        candidate_states[i].head(3) = PerimeterSampling(
            n_q, n_v, n_u, x_lcs, plant, context, plant_ad, context_ad,
            query_object, contact_geoms, sampling_params, sampling_c3_options);
      } while (!SampleAcceptedOrGiveUp(
                   &candidate_states[i], x_lcs, &rejections, sampling_params,
                   sampling_c3_options, unsuccessful_sample_buffer));
    }
  } else if (strategy == SamplingStrategy::kRandomOnShell) {
    for (int i = 0; i < num_samples; i++) {
      int rejections = 0;
      do {
        candidate_states[i].head(3) = ShellSampling(
            n_q, n_v, n_u, x_lcs, plant, context, plant_ad, context_ad,
            query_object, contact_geoms, sampling_params, sampling_c3_options);
      } while (!SampleAcceptedOrGiveUp(
                   &candidate_states[i], x_lcs, &rejections, sampling_params,
                   sampling_c3_options, unsuccessful_sample_buffer));
    }
  } else if (strategy == SamplingStrategy::kMeshNormal) {
    for (int i = 0; i < num_samples; i++) {
      int rejections = 0;
      do {
        candidate_states[i] = MeshNormalSampling(
            n_q, n_v, n_u, x_lcs, plant, context, plant_ad, context_ad,
            sampling_params, query_object, faces, face_bins);
      } while (!SampleAcceptedOrGiveUp(
                   &candidate_states[i], x_lcs, &rejections, sampling_params,
                   sampling_c3_options, unsuccessful_sample_buffer));
    }
  } else if (strategy == SamplingStrategy::kMeshNormalMultiObject) {
    for (int i = 0; i < num_samples; i++) {
      int rejections = 0;
      do {
        candidate_states[i] = MeshNormalSamplingMultiObject(
            n_q, n_v, n_u, x_lcs, plant, context, plant_ad, context_ad,
            contact_geoms, sampling_params, sampling_c3_options, query_object,
            faces_per_object, face_bins_per_object, total_area_per_object,
            object_on_target);
      } while (!SampleAcceptedOrGiveUp(
                   &candidate_states[i], x_lcs, &rejections, sampling_params,
                   sampling_c3_options, unsuccessful_sample_buffer));
    }
  }

  else {
    throw std::runtime_error("Error:  Sampling strategy not recognized.");
  }
  return candidate_states;
}

bool SampleIsAcceptable(const VectorXd& candidate_state,
                        const SamplingParams& sampling_params,
                        const SamplingC3Options& sampling_c3_options,
                        const MatrixXd& unsuccessful_samples) {
  // Condition 1:  Sample is within the workspace.
  bool is_in_workspace =
      IsSampleInWorkspace(candidate_state, sampling_c3_options);
  bool condition_1 =
      sampling_params.filter_samples_for_safety ? is_in_workspace : true;

  // Condition 2:  Sample avoids being near any unsuccessful samples.
  bool avoids_bad_spots = SampleAvoidsBadSpots(candidate_state, sampling_params,
                                               unsuccessful_samples);
  bool condition_2 = sampling_params.avoid_choosing_unsuccessful_samples
                         ? avoids_bad_spots
                         : true;

  return condition_1 && condition_2;
}

bool SampleAvoidsBadSpots(const VectorXd& candidate_state,
                          const SamplingParams& sampling_params,
                          const MatrixXd& unsuccessful_samples) {
  Vector3d ee_candidate = candidate_state.head(3);
  for (int i = 0; i < unsuccessful_samples.rows(); i++) {
    // If made it through all unsuccessful samples without detecting the
    // candidate sample is too close, the unsuccessful samples are avoided.
    if (unsuccessful_samples.row(i).sum() == 0) {
      break;
    }

    // Detect if the candidate sample is too close to the unsuccessful sample.
    Vector3d ee_bad = unsuccessful_samples.row(i).head(3);
    if ((ee_candidate - ee_bad).norm() < sampling_params.unsuccessful_radius) {
      return false;
    }
  }
  return true;
}

// kRadiallySymmetric:  Equally spaced on perimeter of circle of fixed radius
// and height. This generates angle offsets from world frame.
Vector3d RadiallySymmetricSampling(const int& n_q, const int& n_v,
                                   const VectorXd& x_lcs,
                                   const int& num_samples, const int& i,
                                   const double& sampling_radius,
                                   const double& sampling_height) {
  // Center the sampling circle on the current object location.
  Vector3d object_xyz = x_lcs.segment(n_q - 3, 3);
  double theta = (360 / static_cast<double>(num_samples)) * (M_PI / 180);

  // Update the hypothetical state's EE location.
  Vector3d sample = Vector3d::Zero();
  sample[0] = object_xyz[0] + sampling_radius * cos((double)i * theta);
  sample[1] = object_xyz[1] + sampling_radius * sin((double)i * theta);
  sample[2] = sampling_height;
  return sample;
}

// kRandomOnCircle:  Random on perimeter of circle of fixed radius and height.
Vector3d RandomOnCircleSampling(const int& n_q, const int& n_v,
                                const VectorXd& x_lcs,
                                const double& sampling_radius,
                                const double& sampling_height) {
  // Center the sampling circle on the current object location.
  Vector3d object_xyz = x_lcs.segment(n_q - 3, 3);

  // Generate a random theta.
  double theta = RandomUniform(0, 2 * M_PI);

  // Update the hypothetical state's EE location.
  Vector3d sample = Vector3d::Zero();
  sample[0] = object_xyz[0] + sampling_radius * cos(theta);
  sample[1] = object_xyz[1] + sampling_radius * sin(theta);
  sample[2] = sampling_height;
  return sample;
}

// kRandomOnSphere:  Random on surface of sphere of fixed radius within
// elevation angles.
Vector3d RandomOnSphereSampling(const int& n_q, const int& n_v,
                                const VectorXd& x_lcs,
                                const double& sampling_radius,
                                const double& min_angle_from_vertical,
                                const double& max_angle_from_vertical) {
  // Center the sampling circle on the current object location.
  Vector3d object_xyz = x_lcs.segment(n_q - 3, 3);

  // Generate a random theta about and elevation angle from the vertical axis.
  double theta = RandomUniform(0, 2 * M_PI);
  double elevation_theta =
      RandomUniform(min_angle_from_vertical, max_angle_from_vertical);

  // Update the hypothetical state's EE location.
  Vector3d sample = Vector3d::Zero();
  sample[0] =
      object_xyz[0] + sampling_radius * cos(theta) * sin(elevation_theta);
  sample[1] =
      object_xyz[1] + sampling_radius * sin(theta) * sin(elevation_theta);
  sample[2] = object_xyz[2] + sampling_radius * cos(elevation_theta);
  return sample;
}

// Returns a list of all deformable node indices that are eligible to sample
// around.
vector<int> SelectActiveDeformableNodeIndices(
    const vector<bool>& node_on_target,
    const bool& avoid_sampling_by_nodes_near_their_goal) {
  vector<int> active_indices;
  for (int i = 0; i < node_on_target.size(); i++) {
    if (!node_on_target[i] || !avoid_sampling_by_nodes_near_their_goal) {
      active_indices.push_back(i);
    }
  }
  return active_indices;
}

// Return the deformable node index in candidate_node_indices that is closest to
// point.
int FindNearestNodeIndex(const Vector3d& point, const VectorXd& x_lcs,
                         const vector<int>& candidate_node_indices) {
  int nearest_idx = candidate_node_indices.front();
  double nearest_distance =
      (point - Vector3d(x_lcs.segment(3 + 3 * nearest_idx, 3))).norm();
  for (int idx : candidate_node_indices) {
    double distance_to_node =
        (point - Vector3d(x_lcs.segment(3 + 3 * idx, 3))).norm();
    if (distance_to_node < nearest_distance) {
      nearest_distance = distance_to_node;
      nearest_idx = idx;
    }
  }
  return nearest_idx;
}

// kRandomOnSphereAroundDeformable:  Random on surface of sphere of adaptable
// radius that guarantees a minimum clearance around a set of deformable network
// nodes, within elevation angles.  If avoid_sampling_by_nodes_near_their_goal
// is set, nodes already on target are excluded both from the sphere's
// centroid/radius computation and (via rejection sampling) from being the
// nearest node to the generated sample.
Vector3d RandomOnSphereAroundDeformableSampling(
    const int& n_q, const int& n_v, const VectorXd& x_lcs,
    const int& n_deformable_nodes, const double& ee_radius,
    const double& node_radius, const double& sample_projection_clearance,
    const double& min_angle_from_vertical,
    const double& max_angle_from_vertical, const vector<bool>& node_on_target,
    const bool& avoid_sampling_by_nodes_near_their_goal,
    const int& max_attempts) {
  vector<int> active_indices = SelectActiveDeformableNodeIndices(
      node_on_target, avoid_sampling_by_nodes_near_their_goal);
  vector<int> all_indices;
  for (int i = 0; i < n_deformable_nodes; i++) {
    all_indices.push_back(i);
  }

  // Get the centroid of the active deformable network nodes.
  Vector3d deformable_centroid = Vector3d::Zero();
  for (int i : active_indices) {
    Vector3d node_location = x_lcs.segment(3 + 3 * i, 3);
    deformable_centroid += node_location / active_indices.size();
  }
  // Set the sampling radius to be the maximum distance from the average
  // active node location to any active node, plus the desired clearance.
  double sampling_radius =
      sample_projection_clearance + ee_radius + node_radius;
  for (int i : active_indices) {
    Vector3d node_location = x_lcs.segment(3 + 3 * i, 3);
    double distance_to_node = (node_location - deformable_centroid).norm();
    sampling_radius = std::max(sampling_radius,
                               distance_to_node + sample_projection_clearance +
                                   ee_radius + node_radius);
  }

  Vector3d sample = Vector3d::Zero();
  int attempts = 0;
  do {
    // Generate a random theta about and elevation angle from the vertical
    // axis.
    double theta = RandomUniform(0, 2 * M_PI);
    double elevation_theta =
        RandomUniform(min_angle_from_vertical, max_angle_from_vertical);

    // Update the hypothetical state's EE location.
    sample[0] = deformable_centroid[0] +
                sampling_radius * cos(theta) * sin(elevation_theta);
    sample[1] = deformable_centroid[1] +
                sampling_radius * sin(theta) * sin(elevation_theta);
    sample[2] = deformable_centroid[2] + sampling_radius * cos(elevation_theta);

    // Only accept the sample if its nearest deformable node is not yet on
    // target.
    int nearest_idx = FindNearestNodeIndex(sample, x_lcs, all_indices);
    if (std::find(active_indices.begin(), active_indices.end(), nearest_idx) !=
        active_indices.end()) {
      return sample;
    }
    ++attempts;
  } while (attempts < max_attempts);
  throw std::runtime_error(
      "Failed to generate a deformable sample whose nearest node is not "
      "on-target after " +
      std::to_string(max_attempts) + " attempts.");
}

// kRandomAroundDeformableFixedDistance:  Starts as
// kRandomOnSphereAroundDeformable to get a candidate direction/point that is
// clear of all deformable network nodes, then project it to a fixed distance
// from the nearest active (not-yet-on-target) node.
Vector3d RandomAroundDeformableFixedDistanceSampling(
    const int& n_q, const int& n_v, const VectorXd& x_lcs,
    const int& n_deformable_nodes, const double& ee_radius,
    const double& node_radius, const double& sample_projection_clearance,
    const double& min_angle_from_vertical,
    const double& max_angle_from_vertical, const vector<bool>& node_on_target,
    const bool& avoid_sampling_by_nodes_near_their_goal,
    const int& max_attempts) {
  Vector3d sample = RandomOnSphereAroundDeformableSampling(
      n_q, n_v, x_lcs, n_deformable_nodes, ee_radius, node_radius,
      sample_projection_clearance, min_angle_from_vertical,
      max_angle_from_vertical, node_on_target,
      avoid_sampling_by_nodes_near_their_goal, max_attempts);

  vector<int> active_indices = SelectActiveDeformableNodeIndices(
      node_on_target, avoid_sampling_by_nodes_near_their_goal);

  // Find the nearest active deformable node to the candidate sample.
  int nearest_idx = FindNearestNodeIndex(sample, x_lcs, active_indices);
  Vector3d nearest_node_location = x_lcs.segment(3 + 3 * nearest_idx, 3);
  double nearest_distance = (sample - nearest_node_location).norm();

  // Project the sample along the same direction from the nearest node so
  // that it lands exactly at the target center-to-center distance (a gap of
  // sample_projection_clearance once the EE and node radii are removed).
  // RandomOnSphereAroundDeformableSampling guarantees nearest_distance > 0.
  double target_distance =
      sample_projection_clearance + ee_radius + node_radius;
  Vector3d direction = (sample - nearest_node_location) / nearest_distance;
  return nearest_node_location + target_distance * direction;
}

// kFixed
Vector3d FixedSample(const Vector3d& fixed_sample_location) {
  return fixed_sample_location;
}

// kRandomOnPerimeter:  Random on (roughly) inflated perimeter of 2D slice of
// object on its z=0 body plane, (roughly) projected vertically to pre-specified
// sample height.  The precise steps are:
//  1) Sample points in the body frame's (x, y, z=0) plane.  These may not be
//     flat in the world frame.
//  2) Project the sampled points vertically to a fixed world height.
//  3) Reject any that are not in collision with the object.
//  4) Project the colliding samples outward to a fixed clearance distance.
//     These may not be flat in the world frame (especially for curved objects).
//  5) Reject any that are too close to the object (i.e. if the witness point on
//     the object changes during the projection such that it was insufficient).
//  6) Reject any that are too far away from the desired sampling height.
//
// This procedure works best if:
//  1) The body z-axis is aligned (or nearly aligned) with the world z-axis.
//  2) The body origin lies roughly at the mid-height of the object, so a
//     vertical projection results in an even perimeter around the geometry.
//  3) The side walls of the object are vertical.
//
// TODO:  implement a more general perimeter strategy without requiring the
// above assumptions.
Vector3d PerimeterSampling(
    const int& n_q, const int& n_v, const int& n_u, const VectorXd& x_lcs,
    MultibodyPlant<double>& plant, Context<double>* context,
    MultibodyPlant<AutoDiffXd>& plant_ad, Context<AutoDiffXd>* context_ad,
    const QueryObject<double>& query_object,
    const vector<vector<SortedPair<GeometryId>>>& contact_geoms,
    const SamplingParams& sampling_params,
    const SamplingC3Options sampling_c3_options) {
  VectorXd candidate_state = VectorXd::Zero(n_q + n_v);
  int min_distance_index = -1;

  // Try projecting colliding samples until one is near desired sampling height
  // and maintains the desired clearance.
  while (true) {
    do {
      // These are in body frame.
      double x_sample = RandomUniform(sampling_params.grid_x_limits[0],
                                      sampling_params.grid_x_limits[1]);
      double y_sample = RandomUniform(sampling_params.grid_y_limits[0],
                                      sampling_params.grid_y_limits[1]);
      // WARNING:  This assumes 1) the body's z-axis is roughly aligned with the
      // world z-axis, and 2) the body origin is roughly at the mid-height of
      // the object.
      double z_sample = 0;

      // Convert to world frame using the current object state.
      Quaterniond quat_object(x_lcs(3), x_lcs(4), x_lcs(5), x_lcs(6));
      Vector3d object_position = x_lcs.segment(7, 3);
      candidate_state = x_lcs;
      candidate_state.head(3) =
          quat_object * Vector3d(x_sample, y_sample, z_sample) +
          object_position;

      // Project samples to specified sampling height in world frame.
      candidate_state[2] = sampling_params.sampling_height;
    } while (!IsSampleWithinDistanceOfSurface(
        n_q, n_v, n_u, 0.0, candidate_state, plant, context, plant_ad,
        context_ad, contact_geoms, sampling_c3_options, min_distance_index));

    // Project the sample past the surface of the object with clearance.
    VectorXd projected_state = ProjectSampleOutsideObject(
        candidate_state, min_distance_index, sampling_params, plant, *context,
        query_object, contact_geoms);

    // Check the desired clearance is satisfied; otherwise try again.
    UpdateContext(n_q, n_v, n_u, plant, context, plant_ad, context_ad,
                  projected_state);
    if (IsSampleWithinDistanceOfSurface(
            n_q, n_v, n_u, sampling_params.sample_projection_clearance,
            projected_state, plant, context, plant_ad, context_ad,
            contact_geoms, sampling_c3_options, min_distance_index)) {
      continue;
    }
    // Check the projection is within a small epsilon of the sampling height;
    // otherwise try again.
    // WARNING:  This assumes the walls of the object are roughly vertical.
    double epsilon = 0.001;
    if (projected_state[2] < sampling_params.sampling_height - epsilon ||
        projected_state[2] > sampling_params.sampling_height + epsilon) {
      continue;
    }

    // Undo the update context.
    UpdateContext(n_q, n_v, n_u, plant, context, plant_ad, context_ad, x_lcs);
    Vector3d sample = projected_state.head(3);
    return sample;
  }
}

// kRandomOnShell:  Random on inflated 3D shell surrounding the object.  Makes a
// light assumption that the body origin is roughly centered on its geometry.
//
// TODO:  this strategy is largely untested.
Vector3d ShellSampling(
    const int& n_q, const int& n_v, const int& n_u, const VectorXd& x_lcs,
    MultibodyPlant<double>& plant, Context<double>* context,
    MultibodyPlant<AutoDiffXd>& plant_ad, Context<AutoDiffXd>* context_ad,
    const QueryObject<double>& query_object,
    const vector<vector<SortedPair<GeometryId>>>& contact_geoms,
    const SamplingParams& sampling_params,
    const SamplingC3Options sampling_c3_options) {
  VectorXd candidate_state = VectorXd::Zero(n_q + n_v);
  int min_distance_index = -1;

  // Try projecting colliding samples until one is above minimum EE height and
  // maintains the desired clearance.
  while (true) {
    do {
      // Center the sampling sphere on the current object location.
      Vector3d object_xyz = x_lcs.segment(7, 3);
      double x_samplec = object_xyz[0];
      double y_samplec = object_xyz[1];
      double z_samplec = object_xyz[2];

      // Generate a random theta about and elevation angle from vertical axis.
      double theta = RandomUniform(0, 2 * M_PI);
      double elevation_theta =
          RandomUniform(sampling_params.min_angle_from_vertical,
                        sampling_params.max_angle_from_vertical);

      // Generate random sampling radius.
      double sampling_radius =
          RandomUniform(sampling_params.min_sampling_radius,
                        sampling_params.max_sampling_radius);

      // Update the hypothetical state's end effector location to the tested
      // sample location.
      candidate_state = x_lcs;
      candidate_state[0] =
          x_samplec + sampling_radius * cos(theta) * sin(elevation_theta);
      candidate_state[1] =
          y_samplec + sampling_radius * sin(theta) * sin(elevation_theta);
      candidate_state[2] = z_samplec + sampling_radius * cos(elevation_theta);
    } while (!IsSampleWithinDistanceOfSurface(
        n_q, n_v, n_u, 0.0, candidate_state, plant, context, plant_ad,
        context_ad, contact_geoms, sampling_c3_options, min_distance_index));

    // Project the sample past the surface of the object with clearance.
    VectorXd projected_state = ProjectSampleOutsideObject(
        candidate_state, min_distance_index, sampling_params, plant, *context,
        query_object, contact_geoms);

    // Check the desired clearance is satisfied; otherwise try again.
    UpdateContext(n_q, n_v, n_u, plant, context, plant_ad, context_ad,
                  projected_state);
    if (IsSampleWithinDistanceOfSurface(
            n_q, n_v, n_u, sampling_params.sample_projection_clearance,
            projected_state, plant, context, plant_ad, context_ad,
            contact_geoms, sampling_c3_options, min_distance_index)) {
      continue;
    }
    // Check the projection is above the minimum EE height; otherwise try again.
    if (projected_state[2] < sampling_c3_options.workspace_limits[2][3]) {
      continue;
    }

    // Undo the update context.
    UpdateContext(n_q, n_v, n_u, plant, context, plant_ad, context_ad, x_lcs);
    Vector3d sample = projected_state.head(3);
    return sample;
  }
}

VectorXd MeshNormalSampling(const int& n_q, const int& n_v, const int& n_u,
                            const VectorXd& x_lcs,
                            MultibodyPlant<double>& plant,
                            Context<double>* context,
                            MultibodyPlant<AutoDiffXd>& plant_ad,
                            Context<AutoDiffXd>* context_ad,
                            const SamplingParams& sampling_params,
                            const QueryObject<double>& query_object,
                            vector<Face> faces, vector<double> face_bins) {
  const double buffer_distance = sampling_params.buffer_distance;
  const double z_height = sampling_params.z_height;
  const int max_attempts = sampling_params.max_attempts;
  const double barycentric_bias = sampling_params.barycentric_bias;
  int attempts = 0;
  double distance = 0;

  VectorXd q_vec = x_lcs.head(n_q);
  Vector3d object_xyz = q_vec.tail(3);
  double trans_x = object_xyz[0];
  double trans_y = object_xyz[1];
  double trans_z = object_xyz[2];
  Quaterniond quat_object(q_vec[n_q - 7], q_vec[n_q - 6], q_vec[n_q - 5],
                          q_vec[n_q - 4]);
  Matrix3d R = quat_object.toRotationMatrix();
  Vector3d t(trans_x, trans_y, trans_z);

  double total_area = 0;
  vector<Face> faces_world;  // face vector in world frame
  faces_world.reserve(faces.size());

  for (int i = 0; i < faces.size(); i++) {
    Face transformed_face;
    transformed_face.v[0] = R * faces[i].v[0] + t;
    transformed_face.v[1] = R * faces[i].v[1] + t;
    transformed_face.v[2] = R * faces[i].v[2] + t;
    transformed_face.normal = R * faces[i].normal;
    transformed_face.area = faces[i].area;

    total_area += transformed_face.area;
    faces_world.emplace_back(transformed_face);
  }

  do {
    // Sample value from total selected area
    std::mt19937& gen = RandomEngine();
    std::uniform_real_distribution<double> dis(0.0, total_area);
    double target = dis(gen);
    const Face* selected_face = nullptr;

    // Binary search to find index of selected face (weighted by area)
    int face_idx = FindBin(face_bins.data(), face_bins.size(), target);
    selected_face = &faces_world[face_idx];

    // Sample point on selected face
    std::uniform_real_distribution<double> dis_u(0.0, 1.0);
    double a = std::pow(dis_u(gen), barycentric_bias);
    double b = std::pow(dis_u(gen), barycentric_bias);
    if (a + b > 1.0) {
      a = 1.0 - a;
      b = 1.0 - b;
    }
    const auto& point_vector = selected_face->v;
    Vector3d sample_point = (1.0 - a - b) * point_vector[0] +
                            a * point_vector[1] + b * point_vector[2];
    Vector3d projected_sample_point =
        sample_point + buffer_distance * selected_face->normal;
    projected_sample_point[2] = z_height;

    VectorXd candidate_state = VectorXd::Zero(n_q + n_v);
    candidate_state.segment(0, 3) = projected_sample_point;  // ee position
    candidate_state.segment(3, 7) =
        x_lcs.segment(3, 7);  // object orientation/position

    UpdateContext(n_q, n_v, n_u, plant, context, plant_ad, context_ad,
                  candidate_state);

    auto start = std::chrono::high_resolution_clock::now();

    // Check distance from mesh
    const auto& results = query_object.ComputeSignedDistanceToPoint(
        candidate_state.segment(0, 3));
    distance = results[2].distance;  // 2 = body_volume (0 = EE, 1 = ground)

    bool in_collision =
        (distance <= sampling_params.sample_projection_clearance);

    auto end = std::chrono::high_resolution_clock::now();
    auto duration =
        std::chrono::duration_cast<std::chrono::microseconds>(end - start);
    // std::cout << "Elapsed time: " << duration.count() << " µs" << std::endl;

    // int min_distance_index = 0;
    // in_collision = IsSampleWithinDistanceOfSurface(
    //     n_q, n_v, n_u,
    //     sampling_params.sample_projection_clearance,
    //     candidate_state,
    //     plant, context,
    //     plant_ad, context_ad,
    //     contact_geoms,
    //     sampling_c3_options,
    //     min_distance_index
    // );

    if (!in_collision) {
      UpdateContext(n_q, n_v, n_u, plant, context, plant_ad, context_ad,
                    candidate_state);
      return candidate_state;
    }
    ++attempts;
  } while (attempts < max_attempts);
  throw std::runtime_error("Failed to generate a valid sample after " +
                           std::to_string(max_attempts) + " attempts.");
}

VectorXd MeshNormalSamplingMultiObject(
    const int& n_q, const int& n_v, const int& n_u, const VectorXd& x_lcs,
    MultibodyPlant<double>& plant, Context<double>* context,
    MultibodyPlant<AutoDiffXd>& plant_ad, Context<AutoDiffXd>* context_ad,
    const vector<vector<SortedPair<GeometryId>>>& contact_geoms,
    const SamplingParams& sampling_params,
    const SamplingC3Options& sampling_c3_options,
    const QueryObject<double>& query_object,
    vector<vector<Face>> faces_per_object,
    vector<vector<double>> face_bins_per_object,
    vector<double> total_area_per_object, vector<bool> object_on_target) {
  const double buffer_distance = sampling_params.buffer_distance;
  const double z_height = sampling_params.z_height;
  const int max_attempts = sampling_params.max_attempts;
  int attempts = 0;
  double distance = 0;

  int num_objects = object_on_target.size();
  // std::cout << "num_objects: " << num_objects << std::endl;

  // Parse x_lcs into EE position and object poses
  Vector3d ee_position = x_lcs.head(3);
  vector<Quaterniond> object_quats;
  vector<Vector3d> object_positions;

  for (int obj_idx = 0; obj_idx < num_objects; ++obj_idx) {
    int base_idx = 3 + obj_idx * 7;
    Quaterniond quat_object(x_lcs[base_idx], x_lcs[base_idx + 1],
                            x_lcs[base_idx + 2], x_lcs[base_idx + 3]);
    Vector3d pos_object(x_lcs[base_idx + 4], x_lcs[base_idx + 5],
                        x_lcs[base_idx + 6]);
    object_quats.push_back(quat_object);
    object_positions.push_back(pos_object);
  }

  int num_objects_selected = 0;
  double total_area_all_objects = 0.0;
  vector<vector<Face>> faces_per_object_selected;
  vector<vector<double>> face_bins_per_object_selected;
  vector<double> total_area_per_object_selected;
  vector<Quaterniond> object_quats_selected;
  vector<Vector3d> object_positions_selected;

  // Only consider objects not already on target
  for (int i = 0; i < object_on_target.size(); i++) {
    if (!object_on_target.at(i)) {
      num_objects_selected++;
      total_area_all_objects += total_area_per_object.at(i);
      faces_per_object_selected.push_back(faces_per_object.at(i));
      face_bins_per_object_selected.push_back(face_bins_per_object.at(i));
      total_area_per_object_selected.push_back(total_area_per_object.at(i));
      object_quats_selected.push_back(object_quats.at(i));
      object_positions_selected.push_back(object_positions.at(i));
    }
  }

  // RNG setup
  std::mt19937& gen = RandomEngine();
  std::uniform_real_distribution<double> dis_obj(0.0, total_area_all_objects);

  do {
    // Select object weighted by total area
    std::mt19937& gen = RandomEngine();
    std::uniform_int_distribution<int> dist(0, num_objects_selected - 1);
    int selected_object_idx = dist(gen);

    const auto& faces = faces_per_object_selected[selected_object_idx];
    const auto& bins = face_bins_per_object_selected[selected_object_idx];

    // Transform faces for selected object
    vector<Face> faces_world;
    Matrix3d R = object_quats_selected[selected_object_idx].toRotationMatrix();
    Vector3d t = object_positions_selected[selected_object_idx];

    // Select face weighted by area (area is rotation-invariant)
    std::uniform_real_distribution<double> dis_face(0.0, bins.back());
    double target_face_area = dis_face(gen);
    int face_idx = FindBin(bins.data(), bins.size(), target_face_area);
    const Face& selected_face = faces[face_idx];

    Face transformed_face;
    transformed_face.v[0] = R * selected_face.v[0] + t;
    transformed_face.v[1] = R * selected_face.v[1] + t;
    transformed_face.v[2] = R * selected_face.v[2] + t;
    transformed_face.normal = R * selected_face.normal;

    // Sample point on selected face
    std::uniform_real_distribution<double> dis_u(0.0, 1.0);
    double a = dis_u(gen);
    double b = dis_u(gen);
    if (a + b > 1.0) {
      a = 1.0 - a;
      b = 1.0 - b;
    }
    Vector3d sample_point = (1.0 - a - b) * transformed_face.v[0] +
                            a * transformed_face.v[1] +
                            b * transformed_face.v[2];

    Vector3d projected_sample_point =
        sample_point + buffer_distance * transformed_face.normal;

    if (sampling_params.gen_planar_samples) {
      if (sampling_c3_options.include_walls &&
          sampling_params.sample_on_wall) {  // set z_height of sample to be
                                             // higher, float above wall
        double x_min = sampling_c3_options.workspace_limits[0][3];
        double x_max = sampling_c3_options.workspace_limits[0][4];
        double y_min = sampling_c3_options.workspace_limits[1][3];
        double y_max = sampling_c3_options.workspace_limits[1][4];

        // if ee is close to wall, raise z_height
        if ((projected_sample_point[0] <= x_min + 0.03 &&
             projected_sample_point[0] >=
                 x_min - sampling_c3_options.workspace_margins) ||
            (projected_sample_point[0] >= x_max - 0.03 &&
             projected_sample_point[0] <=
                 x_max + sampling_c3_options.workspace_margins) ||
            (projected_sample_point[1] <= y_min + 0.03 &&
             projected_sample_point[1] >=
                 y_min - sampling_c3_options.workspace_margins) ||
            (projected_sample_point[1] >= y_max - 0.03 &&
             projected_sample_point[1] <=
                 y_max + sampling_c3_options.workspace_margins)) {
          projected_sample_point[2] = z_height + 0.01;
        } else {
          projected_sample_point[2] = z_height;
        }
      } else {
        projected_sample_point[2] = z_height;
      }

    } else {
      if (projected_sample_point[2] < -0.008) {  // require ee radius clearance
        projected_sample_point[2] = -0.008;
      }
    }

    VectorXd candidate_state = VectorXd::Zero(n_q + n_v);
    candidate_state.segment(0, 3) = projected_sample_point;  // EE position
    candidate_state.segment(3, 7 * num_objects + 3 + 6 * num_objects) =
        x_lcs.segment(3, 7 * num_objects + 3 + 6 * num_objects);

    UpdateContext(n_q, n_v, n_u, plant, context, plant_ad, context_ad,
                  candidate_state);

    // Check collision with all objects
    // Query results in order of:  0) EE, 1) ground, 2-N) objects, N+1-M)
    // walls (if included).
    bool in_collision = false;
    const auto& results =
        query_object.ComputeSignedDistanceToPoint(projected_sample_point);

    // Detect samples too close to wall
    int offset = 0;
    if (sampling_c3_options.include_walls) {
      offset = (sampling_c3_options.include_back_wall) ? 4 : 3;
      if (!sampling_params.sample_on_wall) {
        for (int i = results.size() - offset; i < results.size(); i++) {
          if (results[i].distance <=
              sampling_params.sample_projection_clearance) {
            in_collision = true;
            break;
          }
        }
      }
    }

    // Detect samples too close to object(s)
    for (int i = 2; i < results.size() - offset; i++) {
      if (results[i].distance <= sampling_params.sample_projection_clearance) {
        in_collision = true;
        break;
      }
    }

    if (!in_collision) {
      return candidate_state;
    }
    ++attempts;
  } while (attempts < max_attempts);

  throw std::runtime_error("Failed to generate a valid sample after " +
                           std::to_string(max_attempts) + " attempts.");
}

// Helper function to binary search over bin edges
int FindBin(const double* bins, int n, double x) {
  int low = 0;
  int high = n - 1;

  while (low < high - 1) {
    int mid = (high + low) / 2;
    if (bins[mid] <= x) {
      low = mid;
    } else {
      high = mid;
    }
  }
  return low;
}

bool IsSampleInWorkspace(const VectorXd& candidate_state,
                         const SamplingC3Options& sampling_c3_options) {
  double candidate_radius =
      sqrt(std::pow(candidate_state[0], 2) + std::pow(candidate_state[1], 2));
  if (candidate_state[0] < sampling_c3_options.workspace_limits[0][3] +
                               sampling_c3_options.workspace_margins  // x min
      ||
      candidate_state[0] > sampling_c3_options.workspace_limits[0][4] -
                               sampling_c3_options.workspace_margins  // x max
      ||
      candidate_state[1] < sampling_c3_options.workspace_limits[1][3] +
                               sampling_c3_options.workspace_margins  // y min
      ||
      candidate_state[1] > sampling_c3_options.workspace_limits[1][4] -
                               sampling_c3_options.workspace_margins  // y max
      ||
      candidate_state[2] < sampling_c3_options.workspace_limits[2][3] +
                               sampling_c3_options.workspace_margins  // z min
      ||
      candidate_state[2] > sampling_c3_options.workspace_limits[2][4] -
                               sampling_c3_options.workspace_margins  // z max
      || candidate_radius > sampling_c3_options.robot_radius_limits[1] -
                                sampling_c3_options.workspace_margins  // r max
      || candidate_radius < sampling_c3_options.robot_radius_limits[0] +
                                sampling_c3_options.workspace_margins)  // r min
  {
    return false;
  }
  return true;
}

double GetEERadius(
    const QueryObject<double>& query_object,
    const vector<vector<SortedPair<GeometryId>>>& contact_geoms) {
  const auto& inspector = query_object.inspector();

  // Locate the EE and obtain its radius.  The first set of contact geoms has
  // the EE and ground.
  GeometryId ee_geom_id = contact_geoms.at(0).at(0).first();
  const Shape& shape = inspector.GetShape(ee_geom_id);
  const auto* sphere = dynamic_cast<const Sphere*>(&shape);
  if (sphere) {
    return sphere->radius();
  }
  // T-090: a roller; the callers then see only its middle.
  const auto* capsule = dynamic_cast<const drake::geometry::Capsule*>(&shape);
  if (capsule) {
    return capsule->radius();
  }
  throw std::runtime_error(
      "End effector geometry is not a sphere or a capsule!");
}

double GetNodeRadius(const QueryObject<double>& query_object,
                     const vector<GeometryId>& internal_contact_geoms) {
  const auto& inspector = query_object.inspector();

  // Locate one deformable node and obtain its radius.  This assumes that all
  // deformable nodes are the same size.
  GeometryId node_geom_id = internal_contact_geoms.at(0);
  const Shape& shape = inspector.GetShape(node_geom_id);
  const auto* sphere = dynamic_cast<const Sphere*>(&shape);
  if (sphere) {
    return sphere->radius();
  }
  throw std::runtime_error("Deformable node geometry is not a sphere!");
}

bool IsSampleWithinDistanceOfSurface(
    const int& n_q, const int& n_v, const int& n_u,
    const double& clearance_distance, const VectorXd& candidate_state,
    MultibodyPlant<double>& plant, Context<double>* context,
    MultibodyPlant<AutoDiffXd>& plant_ad, Context<AutoDiffXd>* context_ad,
    const vector<vector<SortedPair<GeometryId>>>& contact_geoms,
    SamplingC3Options sampling_c3_options, int& min_distance_index) {
  // Update the context of the plant with the candidate state.
  UpdateContext(n_q, n_v, n_u, plant, context, plant_ad, context_ad,
                candidate_state);

  // Find the closest pair if there are multiple pairs
  vector<double> distances;
  for (int i = 0; i < contact_geoms.at(1).size(); i++) {
    SortedPair<GeometryId> pair{(contact_geoms.at(1)).at(i)};
    GeomGeomCollider collider(plant, pair);

    auto [phi_i, J_i] = collider.EvalPolytope(
        *context, sampling_c3_options.num_friction_directions.value());
    distances.push_back(phi_i);
  }

  // Find the minimum distance.
  auto min_distance_it = std::min_element(distances.begin(), distances.end());
  // Modify a reference to the index of the closest pair of contact geoms so
  // that the projection function need not recompute the closest pair.
  min_distance_index = std::distance(distances.begin(), min_distance_it);
  double min_distance = *min_distance_it;

  // Require that min_distance be at least 1 mm within the clearance distance.
  return min_distance <= clearance_distance - 1e-3;
}

VectorXd ProjectSampleOutsideObject(
    VectorXd& candidate_state, int min_distance_index,
    const SamplingParams& sampling_params, const MultibodyPlant<double>& plant,
    const Context<double>& context, const QueryObject<double>& query_object,
    const vector<vector<SortedPair<GeometryId>>>& contact_geoms) {
  // Compute the witness points between the penetrating sample and the object
  // surface.
  GeomGeomCollider collider(plant, contact_geoms.at(1).at(min_distance_index));
  auto [p_world_contact_ee, p_world_contact_obj] =
      collider.CalcWitnessPoints(context);

  // Get the EE radius to factor into the projection.
  double ee_radius = GetEERadius(query_object, contact_geoms);

  // Find vector in direction from EE to object witness points.
  Vector3d ee_to_obj = p_world_contact_obj - p_world_contact_ee;
  Vector3d ee_to_obj_normalized = ee_to_obj.normalized();
  // Add clearance to the object in the same direction.
  Vector3d p_world_contact_obj_clearance =
      p_world_contact_obj +
      (ee_radius + sampling_params.sample_projection_clearance) *
          ee_to_obj_normalized;
  candidate_state.head(3) = p_world_contact_obj_clearance;
  return candidate_state;
}

}  // namespace systems
}  // namespace dairlib
