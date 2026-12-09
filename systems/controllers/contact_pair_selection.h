#pragma once

#include <algorithm>
#include <limits>
#include <utility>
#include <vector>

#include <drake/common/sorted_pair.h>
#include <drake/geometry/query_object.h>
#include <drake/multibody/plant/multibody_plant.h>

#include "c3/multibody/lcs_factory.h"

namespace dairlib::systems {

/// Selects the num_to_select closest pairs, using each object geometry (the
/// pair's geometry on an unanchored body) at most once. Pairs with zero or two
/// such geometries are never treated as duplicates. If there are fewer distinct
/// object geometries than contacts, the closest remaining pairs fill the rest
/// so the LCS keeps its size. Shared by LLMC3Controller and SamplingC3Controller.
inline std::vector<drake::SortedPair<drake::geometry::GeometryId>>
ClosestContactPairsOnePerObjectGeometry(
    const drake::multibody::MultibodyPlant<double>& plant,
    const drake::systems::Context<double>& context,
    const std::vector<drake::SortedPair<drake::geometry::GeometryId>>& pairs,
    int num_to_select) {
  using drake::geometry::GeometryId;
  if (num_to_select == 0) return {};
  DRAKE_DEMAND(num_to_select <= static_cast<int>(pairs.size()));
  const auto& inspector =
      plant.get_geometry_query_input_port()
          .Eval<drake::geometry::QueryObject<double>>(context)
          .inspector();
  const auto on_free_body = [&](GeometryId id) {
    return !plant.IsAnchored(
        *plant.GetBodyFromFrameId(inspector.GetFrameId(id)));
  };
  std::vector<std::pair<double, int>> order;
  for (int k = 0; k < static_cast<int>(pairs.size()); ++k) {
    c3::multibody::GeomGeomCollider collider(plant, pairs[k]);
    order.emplace_back(collider.GetGeometryQueryResult(context).distance, k);
  }
  std::sort(order.begin(), order.end());
  std::vector<drake::SortedPair<GeometryId>> selected;
  std::vector<GeometryId> used;
  std::vector<int> skipped;
  for (const auto& [distance, k] : order) {
    if (static_cast<int>(selected.size()) == num_to_select) break;
    const bool free_first = on_free_body(pairs[k].first());
    const bool free_second = on_free_body(pairs[k].second());
    if (free_first != free_second) {
      const GeometryId object = free_first ? pairs[k].first()
                                           : pairs[k].second();
      if (std::find(used.begin(), used.end(), object) != used.end()) {
        skipped.push_back(k);
        continue;
      }
      used.push_back(object);
    }
    selected.push_back(pairs[k]);
  }
  for (int k : skipped) {
    if (static_cast<int>(selected.size()) == num_to_select) break;
    selected.push_back(pairs[k]);
  }
  return selected;
}

/// As ClosestContactPairsOnePerObjectGeometry (each object geometry
/// contributes its closest pair), but when more than num_to_select object
/// geometries lie within touch_distance (signed distance, m), the selection is
/// num_to_select of those touching geometries spread as far apart as possible:
/// greedy farthest-point selection on their world positions, starting from
/// the two farthest apart (ties: the closer pair). With at most num_to_select
/// touching geometries, or a pair without exactly one object geometry, it is
/// ClosestContactPairsOnePerObjectGeometry. For a long object resting on many
/// contact spheres (e.g. the Wuji rod on the palm), the resolved contacts then
/// support its whole length instead of bunching at one end.
inline std::vector<drake::SortedPair<drake::geometry::GeometryId>>
SpreadContactPairsOnePerObjectGeometry(
    const drake::multibody::MultibodyPlant<double>& plant,
    const drake::systems::Context<double>& context,
    const std::vector<drake::SortedPair<drake::geometry::GeometryId>>& pairs,
    int num_to_select, double touch_distance) {
  using drake::geometry::GeometryId;
  if (num_to_select == 0) return {};
  const auto& query =
      plant.get_geometry_query_input_port()
          .Eval<drake::geometry::QueryObject<double>>(context);
  const auto& inspector = query.inspector();
  const auto on_free_body = [&](GeometryId id) {
    return !plant.IsAnchored(
        *plant.GetBodyFromFrameId(inspector.GetFrameId(id)));
  };
  // Per object geometry: its closest pair (distance, index).
  std::vector<GeometryId> objects;
  std::vector<std::pair<double, int>> best;
  for (int k = 0; k < static_cast<int>(pairs.size()); ++k) {
    const bool free_first = on_free_body(pairs[k].first());
    if (free_first == on_free_body(pairs[k].second()))
      return ClosestContactPairsOnePerObjectGeometry(plant, context, pairs,
                                                     num_to_select);
    const GeometryId object = free_first ? pairs[k].first() : pairs[k].second();
    c3::multibody::GeomGeomCollider collider(plant, pairs[k]);
    const double distance = collider.GetGeometryQueryResult(context).distance;
    const auto it = std::find(objects.begin(), objects.end(), object);
    if (it == objects.end()) {
      objects.push_back(object);
      best.emplace_back(distance, k);
    } else if (distance < best[it - objects.begin()].first) {
      best[it - objects.begin()] = {distance, k};
    }
  }
  std::vector<int> touching;
  for (int i = 0; i < static_cast<int>(objects.size()); ++i)
    if (best[i].first <= touch_distance) touching.push_back(i);
  if (static_cast<int>(touching.size()) <= num_to_select)
    return ClosestContactPairsOnePerObjectGeometry(plant, context, pairs,
                                                   num_to_select);
  std::vector<Eigen::Vector3d> position;
  for (int i : touching)
    position.push_back(query.GetPoseInWorld(objects[i]).translation());
  const int n = touching.size();
  // Prefer the farther; among (nearly) equal spreads, the closer contacts.
  const auto better = [&](double spread, double distance, double best_spread,
                          double best_distance) {
    return spread > best_spread + 1e-6 ||
           (spread > best_spread - 1e-6 && distance < best_distance);
  };
  int a = 0, b = 1;
  for (int i = 0; i < n; ++i)
    for (int j = i + 1; j < n; ++j)
      if (better((position[i] - position[j]).norm(),
                 best[touching[i]].first + best[touching[j]].first,
                 (position[a] - position[b]).norm(),
                 best[touching[a]].first + best[touching[b]].first)) {
        a = i;
        b = j;
      }
  std::vector<int> chosen{a, b};
  while (static_cast<int>(chosen.size()) < num_to_select) {
    int next = -1;
    double next_spread = -1;
    for (int i = 0; i < n; ++i) {
      if (std::find(chosen.begin(), chosen.end(), i) != chosen.end()) continue;
      double spread = std::numeric_limits<double>::infinity();
      for (int c : chosen)
        spread = std::min(spread, (position[i] - position[c]).norm());
      if (next < 0 || better(spread, best[touching[i]].first, next_spread,
                             best[touching[next]].first)) {
        next = i;
        next_spread = spread;
      }
    }
    chosen.push_back(next);
  }
  if (num_to_select == 1) chosen.resize(1);
  std::vector<drake::SortedPair<GeometryId>> selected;
  for (int c : chosen) selected.push_back(pairs[best[touching[c]].second]);
  return selected;
}

}  // namespace dairlib::systems
