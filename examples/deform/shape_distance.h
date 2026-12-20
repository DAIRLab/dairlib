#pragma once

#include <vector>

#include <Eigen/Dense>

#include "examples/deform/ninth_vertex.h"

namespace dairlib {
namespace systems {

/// T-007/T-008: a full-shape error that stays comparable across SC3 samples.
/// The reduced shape S is the closed surface of the support-point nodes (the
/// boundary triangles of the fixed tetrahedra), optionally with the 9th node
/// p: the hex face that the ray centroid -> p crosses is replaced by the
/// 4-triangle tent through p (the signed-volume shape of T-005).  The error is
/// the two-sided L2 surface distance
///   E(S, T) = mean_{y on dT} d(y, dS)^2 + mean_{z on dS} d(z, dT)^2  [m^2]
/// with deterministic area-weighted quadrature on both surfaces, so it depends
/// on the shape only, not on node labels or on which face p is on.
/// Python twin: examples/deform/analysis/shape_distance.py.

/// Axis-aligned box target with quadrature points on its surface.
class BoxShapeTarget {
 public:
  /// The box spanned by `points` (3 x N), e.g. the fixed node targets.
  explicit BoxShapeTarget(const Eigen::Matrix3Xd& points);

  /// Two-sided L2 surface distance of a closed triangulated shape [m^2].
  double ShapeDistance(const std::vector<Eigen::Matrix3d>& triangles) const;

  const Eigen::Vector3d& lo() const { return lo_; }
  const Eigen::Vector3d& hi() const { return hi_; }

 private:
  Eigen::Vector3d lo_, hi_;
  Eigen::Matrix3Xd surface_points_;
  Eigen::VectorXd surface_weights_;
};

/// Triangles of the reduced surface (columns of each matrix are the corners,
/// outward oriented): the 12 hex boundary triangles, or 14 with p's tent.
std::vector<Eigen::Matrix3d> ReducedSurfaceTriangles(
    const NinthVertexTopology& topology, const Eigen::Matrix3Xd& hex_nodes,
    const Eigen::Vector3d* p = nullptr);

/// Area-weighted quadrature on triangles: 21 points per triangle.
void TriangleQuadrature(const std::vector<Eigen::Matrix3d>& triangles,
                        Eigen::Matrix3Xd* points, Eigen::VectorXd* weights);

/// Distance from a point to a triangle (corners as columns).
double PointTriangleDistance(const Eigen::Vector3d& x,
                             const Eigen::Matrix3d& triangle);

/// Signed distance to an axis-aligned box (negative inside).
double BoxSignedDistance(const Eigen::Vector3d& x, const Eigen::Vector3d& lo,
                         const Eigen::Vector3d& hi);

}  // namespace systems
}  // namespace dairlib
