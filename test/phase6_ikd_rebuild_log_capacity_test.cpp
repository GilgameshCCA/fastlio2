#include "local_map.hpp"
#include "local_map_test_access.hpp"
#include "mapping_math.hpp"

#include <ikd-Tree/ikd_Tree.h>

#include <cstddef>
#include <iostream>
#include <memory>
#include <stdexcept>
#include <vector>

namespace {

using Point = fast_lio::core::mapping::Point;
using Tree = KD_TREE<Point>;
using fast_lio::core::LocalMap;
using fast_lio::core::LocalMapCapacityError;
using fast_lio::core::LocalMapNeighbors;
using fast_lio::core::LocalMapTestAccess;
using fast_lio::core::mapping::PointVector;

constexpr std::size_t kTestLogCapacity = 8U;
constexpr std::size_t kScenarioRepetitions = 3U;

// Stops the red test with one stable diagnostic when a contract is absent.
void require(const bool condition, const char* message) {
  if (!condition) {
    throw message;
  }
}

// Exercises the manifest's small test capacity plus one operation.
void verifyClosedCapacity() {
  auto logger = std::make_unique<Tree::MANUAL_Q<kTestLogCapacity>>();
  logger->clear();
  Tree::Operation_Logger_Type operation{};
  for (std::size_t index = 0; index < kTestLogCapacity; ++index) {
    operation.point.x = static_cast<float>(index);
    require(logger->try_push(operation),
            "rebuild log rejected an operation before reaching capacity");
  }
  const bool overflow_accepted = logger->try_push(operation);
  std::cout << "test_capacity=" << kTestLogCapacity
            << " observed_size=" << logger->size()
            << " high_watermark=" << logger->high_watermark()
            << " overflow_accepted=" << overflow_accepted << '\n';
  require(!overflow_accepted,
          "rebuild log accepted an operation beyond the test capacity");
  require(logger->size() == kTestLogCapacity &&
              logger->high_watermark() == kTestLogCapacity,
          "closed rebuild log changed size or high watermark");
  for (std::size_t index = 0; index < kTestLogCapacity; ++index) {
    require(logger->front().point.x == static_cast<float>(index),
            "rebuild log changed FIFO order");
    logger->pop();
  }
  require(logger->empty(), "rebuild log did not drain to empty");
  logger->clear();
  require(logger->size() == 0U &&
              logger->high_watermark() == kTestLogCapacity,
          "rebuild log clear discarded its lifetime high watermark");
}

// Verifies the production tree publishes and preflights its frozen limit.
void verifyProductionCapacityMetadata() {
  auto tree = std::make_unique<Tree>();
  const Tree::RebuildLogStatistics before =
      tree->rebuild_log_statistics();
  require(before.operations == 0 && before.high_watermark == 0 &&
              !before.capacity_faulted,
          "fresh production rebuild-log state is not empty");
  require(before.limit == Tree::kRebuildLogOperationCapacity,
          "production rebuild-log limit changed");
  require(tree->can_reserve_rebuild_log_operations(before.limit),
          "empty production rebuild log rejected its full capacity");
  require(!tree->can_reserve_rebuild_log_operations(before.limit + 1U),
          "production rebuild log accepted an oversized transaction");
  const Tree::RebuildLogStatistics after =
      tree->rebuild_log_statistics();
  require(after.operations == 0 && after.high_watermark == 0 &&
              !after.capacity_faulted,
          "rejected production preflight mutated rebuild-log state");
}

// Verifies the raw ikd writer rejects a full-log batch before tree mutation.
void verifyTreeWriterAtomicPreflight() {
  Tree tree;
  PointVector published;
  for (std::size_t index = 0; index < 6U; ++index) {
    Point point;
    point.x = static_cast<float>(index);
    published.push_back(point);
  }
  tree.Build(published);
  require(tree.fill_rebuild_log_for_testing(
              Tree::kRebuildLogOperationCapacity),
          "test seam could not fill the direct tree rebuild log");

  Point addition;
  addition.x = 100.0F;
  PointVector additions{addition};
  bool rejected = false;
  try {
    tree.Add_Points(additions, false);
  } catch (const std::length_error&) {
    rejected = true;
  }
  const Tree::NodeStatistics nodes = tree.node_statistics();
  const Tree::RebuildLogStatistics log = tree.rebuild_log_statistics();
  require(rejected && nodes.published == published.size() &&
              log.operations == Tree::kRebuildLogOperationCapacity &&
              !log.capacity_faulted,
          "direct tree preflight changed nodes, logger, or fault state");
}

// Verifies a full real logger rejects a map transaction without side effects.
void verifyLocalMapAtomicPreflight() {
  LocalMap map(0.5, 1000.0, 100.0);
  PointVector published;
  for (std::size_t index = 0; index < 6U; ++index) {
    Point point;
    point.x = static_cast<float>(index);
    published.push_back(point);
  }
  LocalMapTestAccess::rebuildUnchecked(map, published);
  require(LocalMapTestAccess::fillRebuildLog(
              map, Tree::kRebuildLogOperationCapacity),
          "test seam could not fill the production rebuild log");

  Point addition;
  addition.x = 100.0F;
  const PointVector additions{addition};
  const std::vector<LocalMapNeighbors> neighbors(1U);
  bool rejected = false;
  try {
    map.insert(additions, neighbors, true);
  } catch (const LocalMapCapacityError&) {
    rejected = true;
  }
  const auto after = map.statistics();
  require(rejected, "full rebuild log did not reject the map transaction");
  require(after.total_point_count == published.size() && after.usable,
          "rebuild-log preflight rejection changed or invalidated the map");
  const LocalMapNeighbors nearest = map.nearest(published.front());
  require(!nearest.empty(),
          "atomically rejected map no longer accepts queries");
}

// Verifies an asynchronously latched logger fault closes the LocalMap boundary.
void verifyLatchedLoggerFaultPropagation() {
  LocalMap map(0.5, 1000.0, 100.0);
  PointVector published;
  for (std::size_t index = 0; index < 6U; ++index) {
    Point point;
    point.x = static_cast<float>(index);
    published.push_back(point);
  }
  LocalMapTestAccess::rebuildUnchecked(map, published);
  LocalMapTestAccess::faultRebuildLog(map);
  require(!map.statistics().usable,
          "latched rebuild-log fault left map statistics usable");
  require(map.nearest(published.front()).capacity_rejected,
          "latched rebuild-log fault allowed a later map query");
}

}  // namespace

// Proves fixed FIFO closure and production LocalMap preflight propagation.
int main() {
  try {
    for (std::size_t repetition = 0;
         repetition < kScenarioRepetitions;
         ++repetition) {
      verifyClosedCapacity();
      verifyProductionCapacityMetadata();
      verifyTreeWriterAtomicPreflight();
      verifyLocalMapAtomicPreflight();
      verifyLatchedLoggerFaultPropagation();
    }
  } catch (const char* message) {
    std::cerr << "phase6_ikd_rebuild_log_capacity_test: " << message << '\n';
    return 1;
  }
  return 0;
}
