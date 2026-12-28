#include "examples/deform/ninth_vertex.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <map>
#include <set>
#include <stdexcept>

namespace dairlib {
namespace systems {

using Eigen::Matrix3Xd;
using Eigen::Matrix4Xi;
using Eigen::Vector3d;

namespace {

Vector3d TriangleNormal(const Matrix3Xd& x, const std::array<int, 3>& t) {
  return (x.col(t[1]) - x.col(t[0])).cross(x.col(t[2]) - x.col(t[0]));
}

// Signed volume of (p, a, b, c) with (a, b, c) outward oriented: positive when
// p is on the outer side of the triangle's plane.
double SignedPyramidVolume(const Vector3d& p, const Matrix3Xd& x,
                           const std::array<int, 3>& t) {
  return (p - x.col(t[0])).dot(TriangleNormal(x, t)) / 6.0;
}

double SignedTetVolume(const Matrix3Xd& x, const Eigen::Vector4i& t) {
  const Vector3d a = x.col(t(0));
  return (x.col(t(1)) - a).dot((x.col(t(2)) - a).cross(x.col(t(3)) - a)) / 6.0;
}

// Moller-Trumbore: distance s >= 0 along the ray origin + s dir at which it
// crosses triangle t, or -1 if it misses.  `slack` widens the triangle
// (barycentric coordinates down to -slack count as inside).
double RayTriangle(const Vector3d& origin, const Vector3d& dir,
                   const Matrix3Xd& x, const std::array<int, 3>& t,
                   double slack) {
  const Vector3d a = x.col(t[0]);
  const Vector3d e1 = x.col(t[1]) - a, e2 = x.col(t[2]) - a;
  const Vector3d h = dir.cross(e2);
  const double det = e1.dot(h);
  if (std::abs(det) < 1e-14) return -1;
  const Vector3d s = origin - a;
  const double u = s.dot(h) / det;
  const Vector3d q = s.cross(e1);
  const double v = dir.dot(q) / det;
  if (u < -slack || v < -slack || u + v > 1 + slack) return -1;
  const double dist = e2.dot(q) / det;
  return dist >= 0 ? dist : -1;
}

}  // namespace

NinthVertexTopology NinthVertexTopology::FromTetrahedra(
    const Matrix3Xd& reference_nodes, const Matrix4Xi& tetrahedra) {
  NinthVertexTopology topo;
  // Count how many tetrahedra each (sorted) triangle belongs to.
  std::map<std::array<int, 3>, int> count;
  for (int k = 0; k < tetrahedra.cols(); k++) {
    for (int skip = 0; skip < 4; skip++) {
      std::array<int, 3> f;
      int n = 0;
      for (int j = 0; j < 4; j++) {
        if (j != skip) f[n++] = tetrahedra(j, k);
      }
      std::sort(f.begin(), f.end());
      count[f]++;
    }
  }
  const Vector3d centroid = reference_nodes.rowwise().mean();
  for (const auto& [f, c] : count) {
    if (c != 1) continue;
    std::array<int, 3> t = f;
    const Vector3d n = TriangleNormal(reference_nodes, t);
    if (n.dot(reference_nodes.col(t[0]) - centroid) < 0) std::swap(t[1], t[2]);
    topo.boundary_triangles.push_back(t);
  }
  // Pair each boundary triangle with the one sharing an edge and lying in the
  // same plane (same outward normal) in the reference configuration.
  const int nb = topo.boundary_triangles.size();
  topo.partner.assign(nb, -1);
  for (int i = 0; i < nb; i++) {
    const auto& ti = topo.boundary_triangles[i];
    const Vector3d ni = TriangleNormal(reference_nodes, ti).normalized();
    for (int j = 0; j < nb; j++) {
      if (j == i) continue;
      const auto& tj = topo.boundary_triangles[j];
      int shared = 0;
      for (int a : ti) {
        shared += std::count(tj.begin(), tj.end(), a);
      }
      const Vector3d nj = TriangleNormal(reference_nodes, tj).normalized();
      if (shared == 2 && ni.dot(nj) > 1 - 1e-6) {
        if (topo.partner[i] != -1) {
          throw std::runtime_error(
              "NinthVertexTopology: a boundary triangle has two coplanar "
              "neighbors; the reference nodes must form a hexahedron with "
              "planar faces.");
        }
        topo.partner[i] = j;
      }
    }
    if (topo.partner[i] == -1) {
      throw std::runtime_error(
          "NinthVertexTopology: boundary triangle without a coplanar partner.");
    }
  }
  return topo;
}

NinthVertexAttachment AttachNinthVertex(const NinthVertexTopology& topology,
                                        const Matrix3Xd& nodes,
                                        const Matrix3Xd& particles,
                                        const Vector3d& center,
                                        double softness, const Tool& tool) {
  if (particles.cols() < 1) {
    throw std::runtime_error("AttachNinthVertex: no particles.");
  }
  NinthVertexAttachment att;
  Vector3d query = center;
  if (!tool.is_sphere()) {
    const int m = particles.cols();
    Matrix3Xd axis_points(3, m);
    Eigen::VectorXd distance(m);
    for (int j = 0; j < m; j++) {
      const Vector3d q = particles.col(j) - center;
      axis_points.col(j) = tool.AxisPoint(q);
      distance(j) = (q - axis_points.col(j)).norm();
    }
    Eigen::Index closest;
    distance.minCoeff(&closest);
    if (softness > 0) {
      const Eigen::VectorXd weights =
          (-(distance.array() - distance(closest)) / softness).exp();
      query += axis_points * weights / weights.sum();
    } else {
      query += axis_points.col(closest);
    }
  }
  att.tool_point = query;
  Eigen::Index best;
  (particles.colwise() - query).colwise().squaredNorm().minCoeff(&best);
  att.particle_index = static_cast<int>(best);
  att.p = particles.col(best);
  if (softness > 0) {
    const double closest = (att.p - query).norm();
    Vector3d mean = Vector3d::Zero();
    for (int j = 0; j < particles.cols(); j++) {
      const Vector3d r = particles.col(j) - query;
      mean += std::exp(-(r.norm() - closest) / softness) * r;
    }
    if (mean.norm() > 1e-9) att.p = query + closest * mean.normalized();
  }

  // The face crossed by the ray from the centroid through p.  If p is at the
  // centroid, or the ray slips between triangles numerically, fall back to
  // widening the triangles and finally to the best-aligned outward normal.
  const Vector3d centroid = nodes.rowwise().mean();
  Vector3d dir = att.p - centroid;
  if (dir.norm() < 1e-9) dir = query - centroid;
  const int nb = topology.boundary_triangles.size();
  for (double slack : {0.0, 1e-6, 1e-3}) {
    double nearest = std::numeric_limits<double>::infinity();
    for (int i = 0; i < nb; i++) {
      const double s = RayTriangle(centroid, dir, nodes,
                                   topology.boundary_triangles[i], slack);
      if (s >= 0 && s < nearest) {
        nearest = s;
        att.triangle = i;
      }
    }
    if (att.triangle >= 0) break;
  }
  if (att.triangle < 0) {
    double best_alignment = -std::numeric_limits<double>::infinity();
    for (int i = 0; i < nb; i++) {
      const Vector3d n =
          TriangleNormal(nodes, topology.boundary_triangles[i]).normalized();
      const double alignment = n.dot(dir.normalized());
      if (alignment > best_alignment) {
        best_alignment = alignment;
        att.triangle = i;
      }
    }
  }

  att.face_triangles = {topology.boundary_triangles[att.triangle],
                        topology.boundary_triangles[
                            topology.partner[att.triangle]]};
  std::set<int> corners;
  for (const auto& t : att.face_triangles) corners.insert(t.begin(), t.end());
  if (corners.size() != 4) {
    throw std::runtime_error("AttachNinthVertex: face does not have 4 nodes.");
  }
  std::copy(corners.begin(), corners.end(), att.face_nodes.begin());
  for (int k = 0; k < 2; k++) {
    att.signed_volumes[k] =
        SignedPyramidVolume(att.p, nodes, att.face_triangles[k]);
  }
  return att;
}

double ToolContactArea(const Matrix3Xd& particles, const Vector3d& center,
                       const Vector3d& dir, const Tool& tool) {
  constexpr double kCell = 0.004;    // [m]
  constexpr double kColumn = 0.005;  // [m]
  Vector3d a = dir.cross(std::abs(dir(2)) < 0.9 ? Vector3d(0, 0, 1)
                                                : Vector3d(1, 0, 0));
  a.normalize();
  const Vector3d b = dir.cross(a);
  const double radius = tool.radius();
  // Cells across the tool: half-extents along a and b.
  const double extent_a = radius + tool.half_length() * std::abs(tool.axis().dot(a));
  const double extent_b = radius + tool.half_length() * std::abs(tool.axis().dot(b));
  const int na = static_cast<int>(extent_a / kCell);
  const int nb = static_cast<int>(extent_b / kCell);
  const int width = 2 * nb + 1;
  constexpr double kInf = std::numeric_limits<double>::infinity();
  // Nearest and farthest particle ahead, per column along dir.
  std::vector<double> lo((2 * na + 1) * width, kInf);
  std::vector<double> hi((2 * na + 1) * width, -kInf);
  for (int j = 0; j < particles.cols(); j++) {
    const Vector3d q = particles.col(j) - center;
    const double s = q.dot(dir), u = q.dot(a), w = q.dot(b);
    if (std::abs(u) > extent_a + kColumn || std::abs(w) > extent_b + kColumn) {
      continue;
    }
    for (int i = -na; i <= na; i++) {
      for (int k = -nb; k <= nb; k++) {
        const double du = u - i * kCell, dw = w - k * kCell;
        if (du * du + dw * dw >= kColumn * kColumn) continue;
        const int cell = (i + na) * width + k + nb;
        lo[cell] = std::min(lo[cell], s);
        hi[cell] = std::max(hi[cell], s);
      }
    }
  }
  int count = 0;
  for (int i = -na; i <= na; i++) {
    for (int k = -nb; k <= nb; k++) {
      // The farthest front of the tool's spheres in this column.
      double front = -kInf;
      for (int c = 0; c < tool.centers().cols(); c++) {
        const Vector3d o = tool.centers().col(c);
        const double du = i * kCell - o.dot(a), dw = k * kCell - o.dot(b);
        const double front2 = radius * radius - (du * du + dw * dw);
        if (front2 > 0) front = std::max(front, o.dot(dir) + std::sqrt(front2));
      }
      if (front == -kInf) continue;
      const int cell = (i + na) * width + k + nb;
      if (lo[cell] < front && front < hi[cell] + kColumn) count++;
    }
  }
  return count * kCell * kCell;
}

double ShapeVolumeWithNinthVertex(const Matrix3Xd& nodes,
                                  const Matrix4Xi& tetrahedra,
                                  const NinthVertexAttachment& attachment) {
  double volume = 0;
  for (int k = 0; k < tetrahedra.cols(); k++) {
    volume += std::abs(SignedTetVolume(nodes, tetrahedra.col(k)));
  }
  return volume + attachment.signed_volumes[0] + attachment.signed_volumes[1];
}

NinthVertexConnections NinthVertexDynamics(
    const NinthVertexAttachment& attachment, const Matrix3Xd& nodes,
    double youngs_modulus, double yield_stress, double density,
    double min_volume, double min_mass, SpringConstantMethods method) {
  NinthVertexConnections conn;
  conn.nodes = attachment.face_nodes;
  for (int c = 0; c < 4; c++) {
    conn.rest_lengths[c] =
        (attachment.p - nodes.col(attachment.face_nodes[c])).norm();
  }
  double abs_volume_sum = 0;
  // p is often a support point itself (the closest particle to an EE near a
  // corner), so a connection can have zero length.  Floor the length used for
  // stiffness and yield force at the edge of the floor volume, so that such
  // a connection keeps a usable yield force instead of yielding at 0 N.
  const double min_length = std::cbrt(min_volume);
  for (int k = 0; k < 2; k++) {
    const double volume =
        std::max(std::abs(attachment.signed_volumes[k]), min_volume);
    abs_volume_sum += std::abs(attachment.signed_volumes[k]);
    for (int a : attachment.face_triangles[k]) {
      const int c = std::find(conn.nodes.begin(), conn.nodes.end(), a) -
                    conn.nodes.begin();
      const double length = std::max(conn.rest_lengths[c], min_length);
      double k_contrib = 0;
      if (method == SpringConstantMethods::kVanGelder) {
        k_contrib = youngs_modulus * volume / (length * length);
      } else if (method == SpringConstantMethods::kLloydEtAl) {
        const double l_equiv =
            std::pow(12.0 / std::sqrt(2.0) * volume, 1.0 / 3.0);
        k_contrib = (2.0 * std::sqrt(2.0) / 25.0) * youngs_modulus * l_equiv;
      } else {
        throw std::runtime_error("Unknown spring constant computation method.");
      }
      conn.spring_constants[c] += k_contrib;
    }
  }
  for (int c = 0; c < 4; c++) {
    conn.yield_forces[c] = conn.spring_constants[c] *
                           std::max(conn.rest_lengths[c], min_length) *
                           yield_stress / youngs_modulus;
  }
  conn.mass = std::max(density * abs_volume_sum / 4.0, min_mass);
  return conn;
}

void ApplyNinthVertexDentJoints(const NinthVertexAttachment& attachment,
                                const Matrix3Xd& nodes, double dent_yield,
                                double youngs_modulus, double yield_stress,
                                double min_length,
                                NinthVertexConnections* conn) {
  const auto& t = attachment.face_triangles[0];
  Eigen::Vector3d n = (nodes.col(t[1]) - nodes.col(t[0]))
                          .cross(nodes.col(t[2]) - nodes.col(t[0]));
  if (n.norm() < 1e-12) return;  // degenerate face: keep the face joints
  n.normalize();
  std::array<int, 4> others{};
  int m = 0;
  for (int i = 0; i < nodes.cols() && m < 4; i++) {
    if (std::find(attachment.face_nodes.begin(), attachment.face_nodes.end(),
                  i) == attachment.face_nodes.end()) {
      others[m++] = i;
    }
  }
  if (m != 4) return;
  std::array<double, 4> lengths{};
  double normal_sum = 0;
  for (int c = 0; c < 4; c++) {
    const Eigen::Vector3d e = nodes.col(others[c]) - attachment.p;
    lengths[c] = std::max(e.norm(), min_length);
    normal_sum += std::abs(n.dot(e)) / lengths[c];
  }
  if (normal_sum < 1e-6) return;
  conn->nodes = others;
  for (int c = 0; c < 4; c++) {
    conn->rest_lengths[c] = lengths[c];
    conn->yield_forces[c] = dent_yield / normal_sum;
    conn->spring_constants[c] = conn->yield_forces[c] * youngs_modulus /
                                (lengths[c] * yield_stress);
  }
}

Eigen::Vector3d ClosestPointOnBoxSurface(const Eigen::Vector3d& lo,
                                         const Eigen::Vector3d& hi,
                                         const Eigen::Vector3d& q) {
  const Eigen::Vector3d clamped = q.cwiseMax(lo).cwiseMin(hi);
  if ((clamped - q).norm() > 0) return clamped;
  // q is inside (or on) the box: move it to the nearest face.
  Eigen::Vector3d result = q;
  double best = std::numeric_limits<double>::infinity();
  int best_axis = 0;
  double best_value = q(0);
  for (int axis = 0; axis < 3; axis++) {
    for (double face : {lo(axis), hi(axis)}) {
      const double distance = std::abs(q(axis) - face);
      if (distance < best) {
        best = distance;
        best_axis = axis;
        best_value = face;
      }
    }
  }
  result(best_axis) = best_value;
  return result;
}

}  // namespace systems
}  // namespace dairlib
