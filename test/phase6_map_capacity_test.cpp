#include "local_map.hpp"
#include "local_map_test_access.hpp"
#include "mapping_engine.hpp"
#include "mapping_engine_test_access.hpp"

#include <cstddef>
#include <exception>
#include <iostream>
#include <string>
#include <vector>

namespace {

using fast_lio::core::LocalMap;
using fast_lio::core::LocalMapCapacityError;
using fast_lio::core::LocalMapNeighbors;
using fast_lio::core::LocalMapStatistics;
using fast_lio::core::LocalMapTestAccess;
using fast_lio::core::MappingConfig;
using fast_lio::core::MappingEngine;
using fast_lio::core::MappingEngineTestAccess;
using fast_lio::core::MappingFaultReason;
using fast_lio::core::MappingProcessStatus;
using fast_lio::core::MeasurementGroup;
using fast_lio::core::mapping::Point;
using fast_lio::core::mapping::PointVector;

constexpr std::size_t kMinimumPublishedNodeLimit = 80000U;
constexpr std::size_t kCapacityRepetitions = 3U;

// Stops one case with a diagnostic that remains stable across implementations.
void require(const bool condition, const char* message) {
  if (!condition) {
    throw message;
  }
}

// Creates distinct points that the first-map build cannot voxel-collapse.
PointVector makeDistinctPoints(const std::size_t count) {
  PointVector points;
  points.reserve(count);
  for (std::size_t index = 0; index < count; ++index) {
    Point point;
    point.x = static_cast<float>(index) * 1.0F;
    point.y = static_cast<float>(index % 17U) * 0.01F;
    point.z = static_cast<float>(index % 29U) * 0.01F;
    points.push_back(point);
  }
  return points;
}

// Requires a two-point transaction at 79999 nodes to reject atomically.
void verifyAtomicInsertionReject() {
  LocalMap map(
      0.5,
      1000.0,
      100.0,
      kMinimumPublishedNodeLimit);
  PointVector published = makeDistinctPoints(kMinimumPublishedNodeLimit - 1U);
  LocalMapTestAccess::rebuildUnchecked(map, published);
  const LocalMapStatistics before = map.statistics();

  Point first;
  first.x = 100000.0F;
  Point second;
  second.x = 100001.0F;
  const PointVector additions{first, second};
  const std::vector<LocalMapNeighbors> neighbors(additions.size());
  bool rejection_reported = false;
  try {
    map.insert(additions, neighbors, true);
  } catch (const LocalMapCapacityError&) {
    rejection_reported = true;
  }
  const LocalMapStatistics statistics = map.statistics();
  bool subsequent_query_accepted = true;
  try {
    subsequent_query_accepted =
        !map.nearest(published.front()).capacity_rejected;
  } catch (const LocalMapCapacityError&) {
    subsequent_query_accepted = false;
  }
  std::cout << "atomic rejection_reported=" << rejection_reported
            << " total_nodes=" << statistics.total_point_count
            << " query_accepted=" << subsequent_query_accepted << '\n';
  require(rejection_reported &&
              statistics.total_point_count ==
                  kMinimumPublishedNodeLimit - 1U &&
              statistics.published_nodes ==
                  kMinimumPublishedNodeLimit - 1U &&
              statistics.live_nodes == statistics.published_nodes &&
              statistics.live_nodes_high_water <=
                  statistics.live_nodes_limit &&
              statistics.deleted_point_cache <=
                  statistics.deleted_point_cache_high_water &&
              statistics.deleted_point_cache_high_water <=
                  statistics.deleted_point_cache_limit &&
              statistics.downsampled_insert_capacity ==
                  before.downsampled_insert_capacity &&
              statistics.direct_insert_capacity ==
                  before.direct_insert_capacity,
          "over-limit insertion was not rejected without side effects");
  require(subsequent_query_accepted,
          "atomically rejected map did not remain usable");
}

// Requires a full map to accept a frame whose legacy policy inserts no nodes.
void verifyFullMapNoOpInsertion() {
  LocalMap map(
      0.5,
      1000.0,
      100.0,
      kMinimumPublishedNodeLimit);
  PointVector published = makeDistinctPoints(kMinimumPublishedNodeLimit);
  published.front().x = 0.25F;
  published.front().y = 0.25F;
  published.front().z = 0.25F;
  LocalMapTestAccess::rebuildUnchecked(map, published);

  Point input;
  input.x = 0.01F;
  input.y = 0.01F;
  input.z = 0.01F;
  const PointVector additions{input};
  const std::vector<LocalMapNeighbors> neighbors{map.nearest(input)};
  const auto insertion = map.insert(additions, neighbors, true);
  const LocalMapStatistics statistics = map.statistics();
  require(insertion.downsampled_candidate_count == 0U &&
              insertion.direct_candidate_count == 0U,
          "full-map no-op fixture unexpectedly selected an insertion");
  require(statistics.published_nodes == kMinimumPublishedNodeLimit &&
              statistics.total_point_count == kMinimumPublishedNodeLimit &&
              statistics.usable,
          "full map rejected or changed a zero-insertion frame");
}

// Requires a synthetic late insertion fault to make the map permanently unusable.
void verifyPartialCommitFailStop() {
  LocalMap map(0.5, 1000.0, 100.0);
  LocalMapTestAccess::rebuildUnchecked(
      map, makeDistinctPoints(kMinimumPublishedNodeLimit - 2U));
  const LocalMapStatistics before = map.statistics();

  Point first;
  first.x = 100000.0F;
  Point second;
  second.x = 100001.0F;
  Point third;
  third.x = 100002.0F;
  const PointVector additions{first, second, third};
  const std::vector<LocalMapNeighbors> neighbors(additions.size());
  LocalMapTestAccess::failNextInsertCapacityAfterDownsampledAdd(map);
  bool late_fault_observed = false;
  try {
    map.insert(additions, neighbors, true);
  } catch (const LocalMapCapacityError&) {
    late_fault_observed = true;
  }
  const LocalMapStatistics after = map.statistics();
  require(late_fault_observed, "synthetic late map fault did not occur");
  require(after.total_point_count > before.total_point_count,
          "late-fault fixture did not produce a partial side effect");
  require(after.published_nodes == after.total_point_count &&
              after.live_nodes == after.published_nodes &&
              after.live_nodes_high_water <= after.live_nodes_limit &&
              after.deleted_point_cache <=
                  after.deleted_point_cache_high_water &&
              after.deleted_point_cache_high_water <=
                  after.deleted_point_cache_limit &&
              !after.usable,
          "late-fault physical ownership or fail-stop state differs");

  bool subsequent_query_rejected = false;
  try {
    subsequent_query_rejected =
        map.nearest(first).capacity_rejected;
  } catch (const LocalMapCapacityError&) {
    subsequent_query_rejected = true;
  }
  std::cout << "partial before_nodes=" << before.total_point_count
            << " after_nodes=" << after.total_point_count
            << " query_rejected=" << subsequent_query_rejected << '\n';
  require(subsequent_query_rejected,
          "partially committed map remained usable instead of fail-stop");
}

// Requires a latched asynchronous fault to override the next result boundary.
void verifyLatchedEngineCapacityFault() {
  MappingEngine engine(MappingConfig{});
  MappingEngineTestAccess::faultMapCapacity(engine);
  const auto result = engine.process(MeasurementGroup{}, 0.0);
  require(
      result.status == MappingProcessStatus::kFault &&
          result.fault == MappingFaultReason::kMapCapacity &&
          !result.output_eligible &&
          result.logical_stage_count == 0U &&
          result.statistics.map_memory.rebuild_log_operations ==
              result.statistics.map_memory.rebuild_log_operations_limit,
      "latched map capacity did not override the next result boundary");
}

// Runs one case and preserves the other case's independent failure evidence.
template <typename Case>
int runCase(const char* name, Case&& test_case) {
  try {
    test_case();
  } catch (const char* message) {
    std::cerr << "phase6_map_capacity_test[" << name << "]: "
              << message << '\n';
    return 1;
  } catch (const std::exception& error) {
    std::cerr << "phase6_map_capacity_test[" << name
              << "]: unexpected exception: " << error.what() << '\n';
    return 1;
  }
  return 0;
}

}  // namespace

// Proves both D6 atomic-reject and late-fault fail-stop gaps in one direct run.
int main() {
  int failures = 0;
  for (std::size_t repetition = 0;
       repetition < kCapacityRepetitions;
       ++repetition) {
    failures += runCase("atomic", verifyAtomicInsertionReject);
    failures += runCase("full_no_op", verifyFullMapNoOpInsertion);
    failures += runCase("partial", verifyPartialCommitFailStop);
    failures += runCase("latched_engine", verifyLatchedEngineCapacityFault);
  }
  return failures == 0 ? 0 : 1;
}
