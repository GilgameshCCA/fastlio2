#include "local_map.hpp"
#include "local_map_test_access.hpp"
#include "mapping_fixture_support.hpp"

#include <algorithm>
#include <array>
#include <cstddef>
#include <string>
#include <vector>

namespace {

using fast_lio::core::LocalMap;
using fast_lio::core::LocalMapInitializationStatus;
using fast_lio::core::LocalMapStatistics;
using fast_lio::core::LocalMapTestAccess;
using fast_lio::core::mapping::Point;
using fast_lio::core::mapping::PointVector;
using fast_lio::test_support::requireMappingFixture;

inline constexpr std::size_t kSourcePointCap = 80000;

// Creates one fully initialized deterministic world point.
Point makePoint(float x, float y, float z, float intensity) {
  Point point;
  point.x = x;
  point.y = y;
  point.z = z;
  point.intensity = intensity;
  point.normal_x = 0.0F;
  point.normal_y = 0.0F;
  point.normal_z = 0.0F;
  point.curvature = 0.0F;
  return point;
}

// Creates the fixed bounded point distribution used by the local-map stress.
PointVector makeFixedMapPoints() {
  PointVector points;
  points.reserve(15 * 15 * 9);
  for (int x = -7; x <= 7; ++x) {
    for (int y = -7; y <= 7; ++y) {
      for (int z = -4; z <= 4; ++z) {
        points.push_back(makePoint(
            static_cast<float>(x * 80),
            static_cast<float>(y * 80),
            static_cast<float>(z * 120),
            static_cast<float>(points.size())));
      }
    }
  }
  return points;
}

// Runs one static, outbound, multi-axis, and return trajectory cycle.
void runTrajectoryCycle(LocalMap& map, std::size_t cycle) {
  for (int stationary = 0; stationary < 4; ++stationary) {
    map.updateFieldOfView({0.0, 0.0, 0.0});
  }
  map.updateFieldOfView({400.0, 0.0, 0.0});
  map.updateFieldOfView({400.0, 400.0, -400.0});
  map.updateFieldOfView({-100.0, -100.0, 100.0});

  const float offset =
      static_cast<float>(cycle % 50) * 0.51F;
  PointVector candidates{
      makePoint(offset, 0.25F, 0.25F, 10000.0F + offset)};
  const auto nearest = map.nearest(candidates.front());
  map.insert(candidates, {nearest.points}, true);
}

// Requires every prewarmed reusable capacity to remain unchanged.
void requireStableCapacities(
    const LocalMapStatistics& before,
    const LocalMapStatistics& after) {
  requireMappingFixture(
      before.deletion_box_capacity ==
          after.deletion_box_capacity,
      "local-map deletion-box capacity grew after warmup");
  requireMappingFixture(
      before.removed_point_capacity ==
          after.removed_point_capacity,
      "local-map removed-point capacity grew after warmup");
  requireMappingFixture(
      before.downsampled_insert_capacity ==
          after.downsampled_insert_capacity,
      "local-map downsampled-insert capacity grew after warmup");
  requireMappingFixture(
      before.direct_insert_capacity ==
          after.direct_insert_capacity,
      "local-map direct-insert capacity grew after warmup");
  requireMappingFixture(
      before.tree_flatten_capacity ==
          after.tree_flatten_capacity,
      "local-map flatten capacity grew after warmup");
}

// Exercises repeated construction, repeated Build, and destruction ownership.
void verifyRepeatedLifecycle(const PointVector& points) {
  for (int instance = 0; instance < 24; ++instance) {
    LocalMap map(0.5, 1000.0, 100.0);
    LocalMapTestAccess::rebuildUnchecked(map, points);
    LocalMapTestAccess::rebuildUnchecked(map, points);
    requireMappingFixture(
        map.statistics().valid_point_count == points.size(),
        "repeated local-map Build changed valid point count");
  }
}

}  // namespace

// Verifies bounded fixed-trajectory state and lifecycle under ikd rebuild work.
void verifyLocalMapLongRunContract() {
  const PointVector initial_points = makeFixedMapPoints();
  verifyRepeatedLifecycle(initial_points);

  LocalMap map(0.5, 1000.0, 100.0);
  map.reserveFrameScratch(kSourcePointCap);
  map.reserveMapScratch(initial_points.size() + 50);
  requireMappingFixture(
      map.initialize(initial_points) ==
          LocalMapInitializationStatus::kInitialized,
      "long-run local map did not initialize");
  map.updateFieldOfView({0.0, 0.0, 0.0});

  for (std::size_t cycle = 0; cycle < 4; ++cycle) {
    runTrajectoryCycle(map, cycle);
  }
  LocalMapTestAccess::copyValidPoints(map);
  const LocalMapStatistics warmed = map.statistics();
  requireMappingFixture(
      warmed.downsampled_insert_capacity == kSourcePointCap &&
      warmed.direct_insert_capacity == kSourcePointCap,
      "local-map source-point scratch was not prewarmed");

  std::size_t maximum_total = warmed.total_point_count;
  for (std::size_t cycle = 4; cycle < 1004; ++cycle) {
    runTrajectoryCycle(map, cycle);
    maximum_total = std::max(
        maximum_total,
        map.statistics().total_point_count);
  }
  LocalMapTestAccess::copyValidPoints(map);
  const LocalMapStatistics completed = map.statistics();
  requireStableCapacities(warmed, completed);
  requireMappingFixture(
      completed.valid_point_count <= initial_points.size() + 50 &&
      maximum_total <= initial_points.size() * 2,
      "fixed local-map trajectory exceeded its bounded point distribution: "
      "valid=" +
          std::to_string(completed.valid_point_count) +
          ", maximum_total=" + std::to_string(maximum_total));
}
