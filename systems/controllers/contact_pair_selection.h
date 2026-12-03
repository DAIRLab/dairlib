#pragma once

#include <algorithm>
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

}  // namespace dairlib::systems
