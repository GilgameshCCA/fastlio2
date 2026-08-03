#include <ikd-Tree/ikd_Tree.h>

#include <array>
#include <chrono>
#include <cstddef>
#include <condition_variable>
#include <iostream>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

namespace {

using Point = pcl::PointXYZINormal;
using Tree = KD_TREE<Point>;
using PointVector = Tree::PointVector;

constexpr std::size_t kInitialPointCount = 5000U;
constexpr std::size_t kSyncRebuildWarmupOperations = 1200U;
constexpr std::size_t kSyncRebuildEvaluationOperations = 1200U;
constexpr std::size_t kAsyncPressureWarmupOperations = 120000U;
constexpr std::size_t kAsyncPressureEvaluationOperations = 90001U;
constexpr std::size_t kMinimumPublishedNodeLimit = 80000U;
constexpr std::size_t kScenarioRepetitions = 3U;
constexpr auto kWaitLimit = std::chrono::seconds(5);

// Test-only start gate whose synchronization is visible to Helgrind.
struct QueryStartGate {
  std::mutex mutex;
  std::condition_variable condition;
  std::size_t ready_count = 0U;
  bool start = false;
};

// Stops one deterministic scenario with a stable diagnostic.
void require(const bool condition, const char* message) {
  if (!condition) {
    throw std::runtime_error(message);
  }
}

// Creates distinct, non-collinear points suitable for a root rebuild.
PointVector makePoints(
    const std::size_t count,
    const float x_offset = 0.0F) {
  PointVector points;
  points.reserve(count);
  for (std::size_t index = 0; index < count; ++index) {
    Point point;
    point.x = x_offset + static_cast<float>(index) * 0.11F;
    point.y = static_cast<float>(index % 97U) * 0.07F;
    point.z = static_cast<float>(index % 31U) * 0.13F;
    point.intensity = static_cast<float>(index);
    points.push_back(point);
  }
  return points;
}

// Reports exact logical-prefix equality for two fixed query results.
bool sameResult(
    const Tree::NearestNeighborResult& left,
    const Tree::NearestNeighborResult& right) {
  if (left.size != right.size) {
    return false;
  }
  for (std::size_t index = 0; index < left.size; ++index) {
    const Point& left_point = left.points[index];
    const Point& right_point = right.points[index];
    if (left_point.x != right_point.x ||
        left_point.y != right_point.y ||
        left_point.z != right_point.z ||
        left.squared_distances[index] != right.squared_distances[index]) {
      return false;
    }
  }
  return true;
}

// Waits for the background worker to finish the armed stable snapshot.
void waitForSnapshot(Tree& tree) {
  const auto deadline = std::chrono::steady_clock::now() + kWaitLimit;
  while (!tree.rebuild_snapshot_ready_for_testing()) {
    require(
        std::chrono::steady_clock::now() < deadline,
        "timed out waiting for rebuild snapshot");
    std::this_thread::yield();
  }
}

// Waits for candidate publication and old-tree retirement to complete.
void waitForRebuildCompletion(Tree& tree) {
  const auto deadline = std::chrono::steady_clock::now() + kWaitLimit;
  while (tree.rebuild_active_for_testing()) {
    require(
        std::chrono::steady_clock::now() < deadline,
        "timed out waiting for rebuild completion");
    std::this_thread::yield();
  }
}

// Requires one idle tree to have no hidden candidate or retired-node owner.
void requireIdleOwnership(
    const Tree& tree,
    const std::size_t published) {
  const Tree::NodeStatistics nodes = tree.node_statistics();
  const bool valid =
      nodes.published == published &&
          nodes.rebuild_candidate == 0U &&
          nodes.detached_old_pending_delete == 0U &&
          nodes.live == published &&
          nodes.live <= nodes.live_limit &&
          nodes.live_high_water <= nodes.live_limit &&
          nodes.deleted_point_cache <=
              nodes.deleted_point_cache_high_water &&
          nodes.deleted_point_cache_high_water <=
              nodes.deleted_point_cache_limit &&
          !nodes.capacity_faulted;
  if (!valid) {
    std::cerr << "published=" << nodes.published
              << " expected=" << published
              << " candidate=" << nodes.rebuild_candidate
              << " detached=" << nodes.detached_old_pending_delete
              << " live=" << nodes.live
              << " live_high=" << nodes.live_high_water
              << " live_limit=" << nodes.live_limit
              << " deleted=" << nodes.deleted_point_cache
              << " deleted_high=" << nodes.deleted_point_cache_high_water
              << " deleted_limit=" << nodes.deleted_point_cache_limit
              << " capacity_fault=" << nodes.capacity_faulted << '\n';
  }
  require(valid, "idle physical-node ownership counters differ");
}

// Repeats one query from private result storage while a rebuild progresses.
void queryWorker(
    Tree& tree,
    const Point& query,
    const Tree::NearestNeighborResult& expected,
    bool& matched) {
  for (std::size_t repetition = 0; repetition < 500U; ++repetition) {
    Tree::NearestNeighborResult actual;
    tree.Nearest_Search(query, actual);
    if (!sameResult(actual, expected)) {
      matched = false;
      return;
    }
  }
}

// Starts one query worker only after every peer is ready at the same boundary.
void gatedQueryWorker(
    Tree& tree,
    const Point& query,
    const Tree::NearestNeighborResult& expected,
    QueryStartGate& gate,
    bool& matched) {
  {
    std::unique_lock<std::mutex> lock(gate.mutex);
    ++gate.ready_count;
    gate.condition.notify_all();
    gate.condition.wait(lock, [&gate] { return gate.start; });
  }
  queryWorker(tree, query, expected, matched);
}

// Exercises concurrent query synchronization after deferred flags are restored.
void runQueriesAfterDeferredPropagation(
    Tree& tree,
    const Point& query,
    const Tree::NearestNeighborResult& expected) {
  BoxPointType complete_box{};
  complete_box.vertex_min[0] = -1.0F;
  complete_box.vertex_min[1] = -1.0F;
  complete_box.vertex_min[2] = -1.0F;
  complete_box.vertex_max[0] = 100000.0F;
  complete_box.vertex_max[1] = 100000.0F;
  complete_box.vertex_max[2] = 100000.0F;
  std::vector<BoxPointType> boxes{complete_box};
  require(tree.Delete_Point_Boxes(boxes) ==
              static_cast<int>(kInitialPointCount),
          "complete deletion count differs before concurrent query");
  tree.Add_Point_Boxes(boxes);

  QueryStartGate gate;
  std::array<bool, 4U> matched{{true, true, true, true}};
  std::array<std::thread, 4U> queries{
      std::thread(gatedQueryWorker, std::ref(tree), std::cref(query),
                  std::cref(expected), std::ref(gate),
                  std::ref(matched[0])),
      std::thread(gatedQueryWorker, std::ref(tree), std::cref(query),
                  std::cref(expected), std::ref(gate),
                  std::ref(matched[1])),
      std::thread(gatedQueryWorker, std::ref(tree), std::cref(query),
                  std::cref(expected), std::ref(gate),
                  std::ref(matched[2])),
      std::thread(gatedQueryWorker, std::ref(tree), std::cref(query),
                  std::cref(expected), std::ref(gate),
                  std::ref(matched[3]))};
  {
    std::unique_lock<std::mutex> lock(gate.mutex);
    gate.condition.wait(
        lock, [&gate, &queries] { return gate.ready_count == queries.size(); });
    gate.start = true;
    gate.condition.notify_all();
  }
  for (std::thread& query_thread : queries) {
    query_thread.join();
  }
  require(matched[0] && matched[1] && matched[2] && matched[3],
          "nearest results changed after deferred propagation");
}

// Exercises private fixed query scratch across snapshot, build, and publish.
void runQueryDuringRebuild() {
  Tree tree;
  PointVector points = makePoints(kInitialPointCount);
  tree.Build(points);
  const Point query = points[1703U];
  Tree::NearestNeighborResult expected;
  tree.Nearest_Search(query, expected);
  runQueriesAfterDeferredPropagation(tree, query, expected);

  tree.pause_next_rebuild_after_snapshot_for_testing();
  require(tree.request_root_rebuild_for_testing(), "root rebuild was not selected");
  waitForSnapshot(tree);
  const std::size_t logged_before_queries =
      tree.rebuild_log_statistics().operations;
  Tree::NearestNeighborResult paused_query;
  tree.Nearest_Search(query, paused_query);
  require(
      sameResult(paused_query, expected) &&
          tree.rebuild_log_statistics().operations == logged_before_queries,
      "read-only nearest query changed values or rebuild operations");

  std::array<bool, 4U> matched{{true, true, true, true}};
  std::array<std::thread, 4U> queries{
      std::thread(queryWorker, std::ref(tree), std::cref(query),
                  std::cref(expected), std::ref(matched[0])),
      std::thread(queryWorker, std::ref(tree), std::cref(query),
                  std::cref(expected), std::ref(matched[1])),
      std::thread(queryWorker, std::ref(tree), std::cref(query),
                  std::cref(expected), std::ref(matched[2])),
      std::thread(queryWorker, std::ref(tree), std::cref(query),
                  std::cref(expected), std::ref(matched[3]))};
  std::this_thread::sleep_for(std::chrono::milliseconds(1));
  tree.resume_rebuild_after_snapshot_for_testing();
  for (std::thread& query_thread : queries) {
    query_thread.join();
  }
  waitForRebuildCompletion(tree);
  require(matched[0] && matched[1] && matched[2] && matched[3],
          "nearest results changed across rebuild publication");
  requireIdleOwnership(tree, kInitialPointCount);
  require(tree.node_statistics().live_high_water >=
              2U * kInitialPointCount,
          "rebuild candidate was absent from the live-node high water");
}

// Proves foreground inserts are replayed once and in-order onto the candidate.
void runInsertDuringRebuild() {
  Tree tree;
  PointVector points = makePoints(kInitialPointCount);
  tree.Build(points);
  tree.pause_next_rebuild_after_snapshot_for_testing();
  require(tree.request_root_rebuild_for_testing(), "root rebuild was not selected");
  waitForSnapshot(tree);

  PointVector inserted = makePoints(64U, 10000.0F);
  tree.Add_Points(inserted, false);
  const Tree::RebuildLogStatistics queued = tree.rebuild_log_statistics();
  require(queued.operations == inserted.size(),
          "foreground inserts were not logged exactly once");
  tree.resume_rebuild_after_snapshot_for_testing();
  waitForRebuildCompletion(tree);

  require(tree.validnum() ==
              static_cast<int>(kInitialPointCount + inserted.size()),
          "replayed inserts changed the final valid-node count");
  Tree::NearestNeighborResult nearest;
  tree.Nearest_Search(inserted.front(), nearest);
  require(nearest.size > 0U && nearest.squared_distances[0] == 0.0F,
          "replayed inserted point is absent from the published tree");
  const Tree::RebuildLogStatistics completed = tree.rebuild_log_statistics();
  require(completed.operations == 0U &&
              completed.high_watermark >= inserted.size(),
          "rebuild logger did not drain while retaining its high watermark");
  requireIdleOwnership(tree, kInitialPointCount + inserted.size());
}

// Runs the manifest's exact 1200-build/1200-delete synchronous workload.
void runSynchronousRebuildManifest() {
  Tree tree;
  PointVector points = makePoints(kSyncRebuildWarmupOperations);
  tree.Build(points);
  tree.Delete_Points(points);
  const Tree::NodeStatistics nodes = tree.node_statistics();
  const Tree::RebuildLogStatistics log = tree.rebuild_log_statistics();
  require(
      tree.validnum() == 0 &&
          nodes.published <= kSyncRebuildWarmupOperations &&
          nodes.rebuild_candidate == 0U &&
          nodes.detached_old_pending_delete == 0U &&
          nodes.live == nodes.published &&
          nodes.live <= nodes.live_limit &&
          nodes.synchronous_rebuild_storage_points <=
              nodes.synchronous_rebuild_storage_capacity &&
          nodes.synchronous_rebuild_storage_capacity <=
              nodes.deleted_point_cache_limit &&
          log.operations == 0U && log.high_watermark <= log.limit,
      "manifest synchronous rebuild workload exceeded its bounds");
  require(
      points.size() == kSyncRebuildEvaluationOperations,
      "manifest synchronous rebuild operation count differs");
}

// Runs the manifest's exact 120000+90001 asynchronous pressure workload.
void runAsynchronousPressureManifest() {
  Tree tree;
  PointVector points = makePoints(kAsyncPressureWarmupOperations);
  tree.Build(points);
  tree.pause_next_rebuild_after_snapshot_for_testing();
  require(tree.request_root_rebuild_for_testing(),
          "manifest pressure rebuild was not selected");
  waitForSnapshot(tree);
  const Tree::NodeStatistics snapshot = tree.node_statistics();
  require(
      snapshot.asynchronous_rebuild_storage_points ==
              kAsyncPressureWarmupOperations &&
          snapshot.asynchronous_rebuild_storage_points <=
              snapshot.asynchronous_rebuild_storage_capacity &&
          snapshot.asynchronous_rebuild_storage_capacity <=
              snapshot.deleted_point_cache_limit,
      "manifest pressure snapshot storage exceeded its bound");

  PointVector inserted = makePoints(
      kAsyncPressureEvaluationOperations, 100000.0F);
  tree.Add_Points(inserted, false);
  require(
      tree.rebuild_log_statistics().operations == inserted.size(),
      "manifest pressure operations were not retained exactly once");
  tree.resume_rebuild_after_snapshot_for_testing();
  waitForRebuildCompletion(tree);
  const std::size_t published =
      kAsyncPressureWarmupOperations +
      kAsyncPressureEvaluationOperations;
  requireIdleOwnership(tree, published);
  const Tree::RebuildLogStatistics completed =
      tree.rebuild_log_statistics();
  require(
      completed.operations == 0U &&
          completed.high_watermark >=
              kAsyncPressureEvaluationOperations &&
          completed.high_watermark <= completed.limit,
      "manifest pressure logger did not drain within its bound");
}

// Proves full minimum-limit rebuild scratch does not geometrically overshoot.
void runMinimumLimitScratchBound() {
  Tree tree(0.5F, 0.6F, 0.2F, kMinimumPublishedNodeLimit);
  PointVector points = makePoints(kMinimumPublishedNodeLimit);
  tree.Build(points);
  tree.pause_next_rebuild_after_snapshot_for_testing();
  require(tree.request_root_rebuild_for_testing(),
          "minimum-limit root rebuild was not selected");
  waitForSnapshot(tree);
  const Tree::NodeStatistics snapshot = tree.node_statistics();
  require(
      snapshot.asynchronous_rebuild_storage_points ==
              kMinimumPublishedNodeLimit &&
          snapshot.asynchronous_rebuild_storage_capacity <=
              kMinimumPublishedNodeLimit,
      "minimum-limit rebuild scratch overshot its hard bound");
  tree.resume_rebuild_after_snapshot_for_testing();
  waitForRebuildCompletion(tree);
  requireIdleOwnership(tree, kMinimumPublishedNodeLimit);
}

// Stops a snapshot-paused tree after the real bounded logger latches overflow.
void runCapacityFaultDuringStop() {
  auto tree = std::make_unique<Tree>();
  PointVector points = makePoints(kInitialPointCount);
  tree->Build(points);
  tree->pause_next_rebuild_after_snapshot_for_testing();
  require(tree->request_root_rebuild_for_testing(),
          "root rebuild was not selected");
  waitForSnapshot(*tree);
  tree->fault_rebuild_log_for_testing();
  const Tree::RebuildLogStatistics faulted = tree->rebuild_log_statistics();
  require(faulted.capacity_faulted && faulted.operations == faulted.limit,
          "real rebuild logger did not latch its full-capacity fault");
  tree.reset();
}

// Proves an allocation-style worker failure latches fault without termination.
void runBackgroundFailureFailStop() {
  Tree tree;
  PointVector points = makePoints(kInitialPointCount);
  tree.Build(points);
  tree.pause_next_rebuild_after_snapshot_for_testing();
  require(tree.request_root_rebuild_for_testing(),
          "worker-failure root rebuild was not selected");
  waitForSnapshot(tree);
  tree.fail_next_rebuild_after_snapshot_for_testing();
  tree.resume_rebuild_after_snapshot_for_testing();
  waitForRebuildCompletion(tree);

  const Tree::NodeStatistics nodes = tree.node_statistics();
  require(nodes.capacity_faulted &&
              nodes.published == kInitialPointCount &&
              nodes.rebuild_candidate == 0U &&
              nodes.detached_old_pending_delete == 0U &&
              nodes.live == kInitialPointCount,
          "worker failure escaped or retained a partial candidate");
}

// Proves a foreground exception releases rebuild locks before worker teardown.
void runForegroundFailureDuringRebuild() {
  Tree tree;
  PointVector points = makePoints(kInitialPointCount);
  tree.Build(points);
  tree.pause_next_rebuild_after_snapshot_for_testing();
  require(tree.request_root_rebuild_for_testing(),
          "foreground-failure root rebuild was not selected");
  waitForSnapshot(tree);

  tree.fail_next_published_node_allocation_for_testing();
  PointVector inserted = makePoints(1U, 10000.0F);
  bool failed = false;
  try {
    tree.Add_Points(inserted, false);
  } catch (const std::length_error&) {
    failed = true;
  }
  require(failed && tree.capacity_faulted(),
          "foreground allocation failure did not latch capacity");
  tree.resume_rebuild_after_snapshot_for_testing();
  waitForRebuildCompletion(tree);
  const Tree::NodeStatistics nodes = tree.node_statistics();
  require(nodes.published == kInitialPointCount &&
              nodes.rebuild_candidate == 0U &&
              nodes.detached_old_pending_delete == 0U &&
              nodes.live == kInitialPointCount,
          "foreground failure retained candidate or detached nodes");
}

// Exercises replacement Build, empty Build, restart, and destruction repeatedly.
void runRepeatedBuildAndEmptyStop() {
  const PointVector points = makePoints(64U);
  const PointVector empty;
  for (std::size_t cycle = 0; cycle < 8U; ++cycle) {
    Tree tree;
    tree.Build(points);
    tree.Build(empty);
    require(tree.size() == 0 && tree.validnum() == 0,
            "empty Build retained published nodes");
    requireIdleOwnership(tree, 0U);
    tree.Build(points);
    require(tree.size() == static_cast<int>(points.size()),
            "Build after empty state did not restore the tree");
    requireIdleOwnership(tree, points.size());
  }
}

// Publishes an empty asynchronous candidate after deleting the complete root.
void runEmptyRebuildAndStop() {
  Tree tree;
  PointVector points = makePoints(kInitialPointCount);
  tree.Build(points);
  BoxPointType complete_box{};
  complete_box.vertex_min[0] = -1.0F;
  complete_box.vertex_min[1] = -1.0F;
  complete_box.vertex_min[2] = -1.0F;
  complete_box.vertex_max[0] = 100000.0F;
  complete_box.vertex_max[1] = 100000.0F;
  complete_box.vertex_max[2] = 100000.0F;
  std::vector<BoxPointType> boxes{complete_box};
  require(tree.Delete_Point_Boxes(boxes) ==
              static_cast<int>(kInitialPointCount),
          "complete-root deletion count differs");
  tree.pause_next_rebuild_after_snapshot_for_testing();
  require(tree.request_root_rebuild_for_testing(),
          "empty root rebuild was not selected");
  waitForSnapshot(tree);
  tree.resume_rebuild_after_snapshot_for_testing();
  waitForRebuildCompletion(tree);
  require(tree.size() == 0 && tree.validnum() == 0,
          "empty candidate publication retained physical nodes");
  requireIdleOwnership(tree, 0U);
}

// Returns the requested gtest-compatible filter value, or an empty string.
std::string parseFilter(const int argc, char** argv) {
  constexpr char prefix[] = "--gtest_filter=";
  for (int index = 1; index < argc; ++index) {
    const std::string argument(argv[index]);
    if (argument.compare(0, sizeof(prefix) - 1U, prefix) == 0) {
      return argument.substr(sizeof(prefix) - 1U);
    }
  }
  return {};
}

// Runs one exact named scenario or the complete deterministic target.
void runSelected(const std::string& filter) {
  if (filter.empty() || filter == "IkdConcurrencyTest.QueryDuringRebuild") {
    runQueryDuringRebuild();
  }
  if (filter.empty() || filter == "IkdConcurrencyTest.InsertDuringRebuild") {
    runInsertDuringRebuild();
  }
  if (filter.empty() || filter == "IkdConcurrencyTest.CapacityFaultDuringStop") {
    runCapacityFaultDuringStop();
  }
  if (filter.empty() ||
      filter == "IkdConcurrencyTest.BackgroundFailureFailStop") {
    runBackgroundFailureFailStop();
  }
  if (filter.empty() ||
      filter == "IkdConcurrencyTest.ForegroundFailureDuringRebuild") {
    runForegroundFailureDuringRebuild();
  }
  if (filter.empty()) {
    runSynchronousRebuildManifest();
    runAsynchronousPressureManifest();
    runMinimumLimitScratchBound();
    runRepeatedBuildAndEmptyStop();
    runEmptyRebuildAndStop();
  }
  require(
      filter.empty() ||
          filter == "IkdConcurrencyTest.QueryDuringRebuild" ||
          filter == "IkdConcurrencyTest.InsertDuringRebuild" ||
          filter == "IkdConcurrencyTest.CapacityFaultDuringStop" ||
          filter == "IkdConcurrencyTest.BackgroundFailureFailStop" ||
          filter == "IkdConcurrencyTest.ForegroundFailureDuringRebuild",
      "unknown --gtest_filter value");
}

}  // namespace

// Executes the phase-six ikd concurrency and lifecycle contract.
int main(int argc, char** argv) {
  try {
    const std::string filter = parseFilter(argc, argv);
    const std::size_t repetitions = filter.empty() ? kScenarioRepetitions : 1U;
    for (std::size_t repetition = 0; repetition < repetitions; ++repetition) {
      runSelected(filter);
    }
    std::cout << "phase6 ikd concurrency contract passed\n";
    return 0;
  } catch (const std::exception& error) {
    std::cerr << "phase6_ikd_concurrency_test: " << error.what() << '\n';
    return 1;
  }
}
