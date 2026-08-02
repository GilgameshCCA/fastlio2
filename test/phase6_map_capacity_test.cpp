#include "local_map.hpp"
#include "local_map_test_access.hpp"

#include <cstddef>
#include <exception>
#include <iostream>
#include <string>
#include <vector>

namespace {

using fast_lio::core::LocalMap;
using fast_lio::core::LocalMapNeighbors;
using fast_lio::core::LocalMapStatistics;
using fast_lio::core::LocalMapTestAccess;
using fast_lio::core::mapping::Point;
using fast_lio::core::mapping::PointVector;

constexpr std::size_t kMinimumPublishedNodeLimit = 80000U;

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
  LocalMap map(0.5, 1000.0, 100.0);
  PointVector published = makeDistinctPoints(kMinimumPublishedNodeLimit - 1U);
  LocalMapTestAccess::rebuildUnchecked(map, published);

  Point first;
  first.x = 100000.0F;
  Point second;
  second.x = 100001.0F;
  const PointVector additions{first, second};
  const std::vector<PointVector> neighbors(additions.size());
  bool rejection_reported = false;
  try {
    map.insert(additions, neighbors, true);
  } catch (const std::exception&) {
    rejection_reported = true;
  }
  const LocalMapStatistics statistics = map.statistics();
  bool subsequent_query_accepted = true;
  try {
    const LocalMapNeighbors ignored = map.nearest(published.front());
    (void)ignored;
  } catch (const std::exception&) {
    subsequent_query_accepted = false;
  }
  std::cout << "atomic rejection_reported=" << rejection_reported
            << " total_nodes=" << statistics.total_point_count
            << " query_accepted=" << subsequent_query_accepted << '\n';
  require(rejection_reported &&
              statistics.total_point_count ==
                  kMinimumPublishedNodeLimit - 1U,
          "over-limit insertion was not rejected without side effects");
  require(subsequent_query_accepted,
          "atomically rejected map did not remain usable");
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
  const std::vector<PointVector> neighbors(additions.size());
  LocalMapTestAccess::failNextInsertAfterDownsampledAdd(map);
  bool late_fault_observed = false;
  try {
    map.insert(additions, neighbors, true);
  } catch (const std::exception&) {
    late_fault_observed = true;
  }
  const LocalMapStatistics after = map.statistics();
  require(late_fault_observed, "synthetic late map fault did not occur");
  require(after.total_point_count > before.total_point_count,
          "late-fault fixture did not produce a partial side effect");

  bool subsequent_query_rejected = false;
  try {
    const LocalMapNeighbors ignored = map.nearest(first);
    (void)ignored;
  } catch (const std::exception&) {
    subsequent_query_rejected = true;
  }
  std::cout << "partial before_nodes=" << before.total_point_count
            << " after_nodes=" << after.total_point_count
            << " query_rejected=" << subsequent_query_rejected << '\n';
  require(subsequent_query_rejected,
          "partially committed map remained usable instead of fail-stop");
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
  failures += runCase("atomic", verifyAtomicInsertionReject);
  failures += runCase("partial", verifyPartialCommitFailStop);
  return failures == 0 ? 0 : 1;
}
