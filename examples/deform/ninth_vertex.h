#pragma once

#include <array>
#include <vector>

#include <Eigen/Dense>

#include "examples/deform/tool.h"
#include "examples/deform/parameter_headers/reduced_model_params.h"

namespace dairlib {
namespace systems {

/// T-006: a 9th reduced-model node p, the dough point closest to the end
/// effector (its current position or a sample), attached to the hexahedron of
/// the 8 support-point nodes.  Design in the Research journal, T-005:
///  - Geometry: p sits over one hex face, which the fixed tetrahedra split by a
///    diagonal into boundary triangles T1, T2.  The shape is the hexahedron
///    plus the two tetrahedra (p, T1), (p, T2) with SIGNED volume: positive
///    when p is outside the face (a bulge), negative inside it (a dent).  This
///    equals the volume enclosed by the surface with that face replaced by the
///    4-triangle tent through p.
///  - Dynamics: negative volumes give negative spring constants and masses, so
///    p is connected to the face's 4 corners with springs, yield forces and a
///    mass computed from |V| with a floor.  The 8-node network is unchanged.

/// Boundary triangles of the fixed tetrahedra and how they pair into hex
/// faces.  Built once, from reference node positions (e.g. the support
/// directions, which are the corners of a cube).
struct NinthVertexTopology {
  /// Triangles that belong to exactly one tetrahedron, ordered so that
  /// (b - a) x (c - a) points out of the reference shape.
  std::vector<std::array<int, 3>> boundary_triangles;
  /// partner[i]: the other boundary triangle of the same hex face (coplanar
  /// with i in the reference configuration and sharing its diagonal).
  std::vector<int> partner;

  static NinthVertexTopology FromTetrahedra(
      const Eigen::Matrix3Xd& reference_nodes,
      const Eigen::Matrix4Xi& tetrahedra);
};

/// Where p is and how it attaches to the hexahedron.
struct NinthVertexAttachment {
  int particle_index{-1};  ///< column of the particle matrix chosen as p
  Eigen::Vector3d p{Eigen::Vector3d::Zero()};
  int triangle{-1};  ///< boundary triangle hit by the ray centroid -> p
  /// T1 (the hit triangle) and T2 (its partner), outward oriented.
  std::array<std::array<int, 3>, 2> face_triangles{};
  /// The 4 distinct nodes of the face.
  std::array<int, 4> face_nodes{};
  /// Signed volumes of (p, T1) and (p, T2) [m^3]: + outside, - inside.
  std::array<double, 2> signed_volumes{};
  /// T-090: the point of the tool's axis that p is closest to (world frame).
  Eigen::Vector3d tool_point{Eigen::Vector3d::Zero()};
};

/// Picks p = the particle closest to `query` and attaches it to the face of
/// the hexahedron (current `nodes`, 3 x 8) that the ray from the nodes'
/// centroid through p crosses.  `particles` is 3 x N, N >= 1.  With
/// softness > 0 [m] (T-060), p lies in the mean direction of the particles
/// near `query`, weighted by exp(-(distance - closest) / softness), at the
/// distance of the closest one.
/// T-090: `query` is the tool's center; distances are to the tool's axis.  For a
/// roller, the axis point they are measured from (`tool_point` of the result) is
/// the center of the contact: the mean of the particles' closest axis points,
/// with the same weights (without softness, that of the closest particle).
NinthVertexAttachment AttachNinthVertex(const NinthVertexTopology& topology,
                                        const Eigen::Matrix3Xd& nodes,
                                        const Eigen::Matrix3Xd& particles,
                                        const Eigen::Vector3d& query,
                                        double softness = 0,
                                        const Tool& tool = Tool(1));

/// T-060: area [m^2], projected along the unit vector `dir`, of the front of a
/// tool moving along `dir` that has reached the dough and still has dough
/// ahead.  Python twin: contact_area in analysis/node_motion_study.py.
double ToolContactArea(const Eigen::Matrix3Xd& particles,
                       const Eigen::Vector3d& center,
                       const Eigen::Vector3d& dir, const Tool& tool);

/// Signed volume of the shape: sum of |V| over the hex tetrahedra plus the
/// two signed volumes of the attachment.
double ShapeVolumeWithNinthVertex(const Eigen::Matrix3Xd& nodes,
                                  const Eigen::Matrix4Xi& tetrahedra,
                                  const NinthVertexAttachment& attachment);

/// The 4 dynamics connections p - face corner, and p's mass.
struct NinthVertexConnections {
  std::array<int, 4> nodes{};  ///< face corner indices (p is node index n)
  std::array<double, 4> spring_constants{};
  std::array<double, 4> rest_lengths{};
  std::array<double, 4> yield_forces{};
  double mass{0};
};

/// Spring constants as in TetrahedraToElastoPlasticNetwork (each tetrahedron
/// (p, Ti) adds its contribution to its 3 edges at p, so the diagonal's two
/// corners get two), but from max(|V|, min_volume) so that a thin pyramid
/// keeps a usable stiffness.  Yield force f = k l sigma_y / E, as for the hex
/// connections, with l floored at cbrt(min_volume) (p can be a corner itself,
/// which makes a zero-length connection).  Mass = max(density (|V1| + |V2|) / 4, min_mass): like the
/// other nodes' tributary mass, floored so M^-1 stays well conditioned.
NinthVertexConnections NinthVertexDynamics(
    const NinthVertexAttachment& attachment, const Eigen::Matrix3Xd& nodes,
    double youngs_modulus, double yield_stress, double density,
    double min_volume, double min_mass, SpringConstantMethods method);

/// T-031: dent joints.  p's face-corner connections lie nearly in the face
/// plane, so in the linearized LCS pushing p along the face normal costs no
/// force at all (lengths change only to second order).  This replaces them by
/// connections from p to the 4 nodes NOT on its face (the opposite face),
/// which run through the body, and sets their yield forces f_i so that the
/// summed resistance along the face normal n is `dent_yield`:
/// f_i = dent_yield / sum_j |n . e_j| (e_j: unit vector p -> node j).  The
/// MPM press tests (E-041, E-042) give a 2.1-2.4 N plateau for the EE sphere.
/// Spring constants follow from the yields, k = f E / (l sigma_y), as for the
/// other connections; the mass is unchanged.
void ApplyNinthVertexDentJoints(const NinthVertexAttachment& attachment,
                                const Eigen::Matrix3Xd& nodes,
                                double dent_yield, double youngs_modulus,
                                double yield_stress, double min_length,
                                NinthVertexConnections* connections);

/// T-007 (1): the C3 target of p.  p is the dough point closest to a query
/// point q (the EE or a sample), so its target is the point of the target
/// shape's surface closest to q.  For an axis-aligned box target [lo, hi]:
/// the clamp of q when q is outside the box, else the nearest face point.
Eigen::Vector3d ClosestPointOnBoxSurface(const Eigen::Vector3d& lo,
                                         const Eigen::Vector3d& hi,
                                         const Eigen::Vector3d& q);

}  // namespace systems
}  // namespace dairlib
