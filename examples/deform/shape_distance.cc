#include "examples/deform/shape_distance.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <set>

namespace dairlib {
namespace systems {

using Eigen::Matrix3d;
using Eigen::Matrix3Xd;
using Eigen::Vector3d;
using Eigen::VectorXd;
using std::vector;

namespace {

constexpr int kQuadratureLevel = 6;  // 21 points per triangle

vector<Matrix3d> BoxTriangles(const Vector3d& lo, const Vector3d& hi) {
  Vector3d c[8];
  for (int i = 0; i < 8; i++) {
    c[i] = Vector3d((i & 1) ? hi(0) : lo(0), (i & 2) ? hi(1) : lo(1),
                    (i & 4) ? hi(2) : lo(2));
  }
  const int quads[6][4] = {{0, 2, 3, 1}, {4, 5, 7, 6}, {0, 1, 5, 4},
                           {2, 6, 7, 3}, {0, 4, 6, 2}, {1, 3, 7, 5}};
  vector<Matrix3d> tris;
  for (const auto& q : quads) {
    Matrix3d t1, t2;
    t1 << c[q[0]], c[q[1]], c[q[2]];
    t2 << c[q[0]], c[q[2]], c[q[3]];
    tris.push_back(t1);
    tris.push_back(t2);
  }
  return tris;
}

}  // namespace

void TriangleQuadrature(const vector<Matrix3d>& triangles, Matrix3Xd* points,
                        VectorXd* weights) {
  const int per = kQuadratureLevel * (kQuadratureLevel + 1) / 2;
  points->resize(3, per * triangles.size());
  weights->resize(per * triangles.size());
  int k = 0;
  for (const Matrix3d& t : triangles) {
    const Vector3d a = t.col(0), ab = t.col(1) - a, ac = t.col(2) - a;
    const double area = 0.5 * ab.cross(ac).norm();
    for (int i = 0; i < kQuadratureLevel; i++) {
      for (int j = 0; j < kQuadratureLevel - i; j++) {
        const double u = (i + 1.0 / 3.0) / kQuadratureLevel;
        const double v = (j + 1.0 / 3.0) / kQuadratureLevel;
        points->col(k) = a + u * ab + v * ac;
        (*weights)(k) = area / per;
        k++;
      }
    }
  }
}

double PointTriangleDistance(const Vector3d& x, const Matrix3d& triangle) {
  // Ericson, Real-Time Collision Detection, 5.1.5.
  const Vector3d a = triangle.col(0), b = triangle.col(1), c = triangle.col(2);
  const Vector3d ab = b - a, ac = c - a, ap = x - a;
  const double d1 = ab.dot(ap), d2 = ac.dot(ap);
  if (d1 <= 0 && d2 <= 0) return ap.norm();
  const Vector3d bp = x - b;
  const double d3 = ab.dot(bp), d4 = ac.dot(bp);
  if (d3 >= 0 && d4 <= d3) return bp.norm();
  const double vc = d1 * d4 - d3 * d2;
  if (vc <= 0 && d1 >= 0 && d3 <= 0) {
    return (x - (a + d1 / (d1 - d3) * ab)).norm();
  }
  const Vector3d cp = x - c;
  const double d5 = ab.dot(cp), d6 = ac.dot(cp);
  if (d6 >= 0 && d5 <= d6) return cp.norm();
  const double vb = d5 * d2 - d1 * d6;
  if (vb <= 0 && d2 >= 0 && d6 <= 0) {
    return (x - (a + d2 / (d2 - d6) * ac)).norm();
  }
  const double va = d3 * d6 - d5 * d4;
  if (va <= 0 && (d4 - d3) >= 0 && (d5 - d6) >= 0) {
    const double w = (d4 - d3) / ((d4 - d3) + (d5 - d6));
    return (x - (b + w * (c - b))).norm();
  }
  const double denom = 1.0 / (va + vb + vc);
  const double v = vb * denom, w = vc * denom;
  return (x - (a + ab * v + ac * w)).norm();
}

double BoxSignedDistance(const Vector3d& x, const Vector3d& lo,
                         const Vector3d& hi) {
  const Vector3d q = (x - 0.5 * (lo + hi)).cwiseAbs() - 0.5 * (hi - lo);
  return q.cwiseMax(0.0).norm() + std::min(q.maxCoeff(), 0.0);
}

BoxShapeTarget::BoxShapeTarget(const Matrix3Xd& points)
    : lo_(points.rowwise().minCoeff()), hi_(points.rowwise().maxCoeff()) {
  TriangleQuadrature(BoxTriangles(lo_, hi_), &surface_points_,
                     &surface_weights_);
}

double BoxShapeTarget::ShapeDistance(const vector<Matrix3d>& triangles) const {
  // Target surface -> shape surface.
  double target_term = 0;
  for (int k = 0; k < surface_points_.cols(); k++) {
    double d = std::numeric_limits<double>::infinity();
    for (const Matrix3d& t : triangles) {
      d = std::min(d, PointTriangleDistance(surface_points_.col(k), t));
    }
    target_term += surface_weights_(k) * d * d;
  }
  target_term /= surface_weights_.sum();
  // Shape surface -> target surface.
  Matrix3Xd points;
  VectorXd weights;
  TriangleQuadrature(triangles, &points, &weights);
  double shape_term = 0;
  for (int k = 0; k < points.cols(); k++) {
    const double d = BoxSignedDistance(points.col(k), lo_, hi_);
    shape_term += weights(k) * d * d;
  }
  const double total_weight = weights.sum();
  if (total_weight > 0) shape_term /= total_weight;
  return target_term + shape_term;
}

vector<Matrix3d> ReducedSurfaceTriangles(const NinthVertexTopology& topology,
                                         const Matrix3Xd& hex_nodes,
                                         const Vector3d* p) {
  const auto& tris = topology.boundary_triangles;
  auto corners = [&](int a, int b, int c) {
    Matrix3d m;
    m << hex_nodes.col(a), hex_nodes.col(b), hex_nodes.col(c);
    return m;
  };
  vector<Matrix3d> out;
  int hit = -1, partner = -1;
  NinthVertexAttachment att;
  if (p != nullptr) {
    att = AttachNinthVertex(topology, hex_nodes, Matrix3Xd(*p), *p);
    hit = att.triangle;
    partner = topology.partner.at(hit);
  }
  for (int i = 0; i < static_cast<int>(tris.size()); i++) {
    if (i == hit || i == partner) continue;
    out.push_back(corners(tris[i][0], tris[i][1], tris[i][2]));
  }
  if (p == nullptr) return out;
  // The tent: each face triangle's two boundary edges, fanned to p (the
  // shared diagonal disappears).  Edge order keeps the outward orientation.
  std::set<int> t1(tris[hit].begin(), tris[hit].end());
  std::set<int> diagonal;
  for (int v : tris[partner]) {
    if (t1.count(v)) diagonal.insert(v);
  }
  for (int i : {hit, partner}) {
    for (int k = 0; k < 3; k++) {
      const int u = tris[i][k], v = tris[i][(k + 1) % 3];
      if (diagonal.count(u) && diagonal.count(v)) continue;
      Matrix3d m;
      m << hex_nodes.col(u), hex_nodes.col(v), *p;
      out.push_back(m);
    }
  }
  return out;
}

}  // namespace systems
}  // namespace dairlib
