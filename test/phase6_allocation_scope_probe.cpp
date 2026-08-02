#include "phase6_allocation_counter.hpp"

#include "local_map.hpp"
#include "local_map_test_access.hpp"
#include "scan_to_map.hpp"

#include <ikd-Tree/ikd_Tree.h>
#include <omp.h>

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <iostream>
#include <memory>
#include <vector>

namespace {

using fast_lio::core::LocalMap;
using fast_lio::core::LocalMapTestAccess;
using fast_lio::core::ScanToMap;
using fast_lio::core::mapping::Point;
using fast_lio::core::mapping::PointVector;
using fast_lio::phase6_test::AllocationSnapshot;
using fast_lio::phase6_test::ScopedAllocationCounter;

// Throws one stable probe failure without allocating inside counted windows.
void require(const bool condition, const char* message) {
  if (!condition) {
    throw message;
  }
}

// Creates a deterministic horizontal grid for direct tree and matcher probes.
PointVector makeGrid(const std::size_t side) {
  PointVector points;
  points.reserve(side * side);
  for (std::size_t y = 0; y < side; ++y) {
    for (std::size_t x = 0; x < side; ++x) {
      Point point;
      point.x = static_cast<float>(x) * 0.2F;
      point.y = static_cast<float>(y) * 0.2F;
      point.z = 0.0F;
      points.push_back(point);
    }
  }
  return points;
}

// Counts exactly one direct Nearest_Search call after a warm query.
AllocationSnapshot probeDirectNearest() {
  PointVector points = makeGrid(12);
  auto tree = std::make_unique<KD_TREE<Point>>();
  tree->Build(points);
  Point query = points[37];
  PointVector nearest;
  std::vector<float> squared_distances;
  tree->Nearest_Search(query, 5, nearest, squared_distances);
  ScopedAllocationCounter counter;
  tree->Nearest_Search(query, 5, nearest, squared_distances);
  return counter.stop();
}

// Registers the prewarmed OpenMP team before one full evaluate window.
AllocationSnapshot probeScanToMap(int& registered_team_size) {
  const PointVector map_points = makeGrid(20);
  PointVector scan_points(map_points.begin(), map_points.begin() + 32);
  LocalMap map(0.5, 1000.0, 100.0);
  LocalMapTestAccess::rebuildUnchecked(map, map_points);
  ScanToMap matcher(map, true);
  matcher.reserve(64);
  matcher.setDownsampledPointsForTesting(scan_points);
  state_ikfom state;
  esekfom::dyn_share_datastruct<double> data;
  data.valid = true;
  data.converge = true;
  matcher.evaluate(state, data);
  matcher.setDownsampledPointsForTesting(scan_points);
  data.valid = true;
  data.converge = true;

  std::atomic<int> registered{0};
  std::atomic<int> team_size{0};
  ScopedAllocationCounter counter;
#pragma omp parallel num_threads(3)
  {
    if (counter.registerCurrentThread()) {
      registered.fetch_add(1, std::memory_order_relaxed);
    }
#pragma omp single
    team_size.store(omp_get_num_threads(), std::memory_order_relaxed);
  }
  matcher.evaluate(state, data);
  const AllocationSnapshot result = counter.stop();
  registered_team_size = team_size.load(std::memory_order_relaxed);
  require(registered.load(std::memory_order_relaxed) == registered_team_size,
          "not every OpenMP probe worker registered");
  return result;
}

// Writes one stable JSON object used by task-1 characterization evidence.
void printSnapshot(
    const AllocationSnapshot& nearest,
    const AllocationSnapshot& evaluate,
    const int evaluate_team_size) {
  std::cout
      << "{\"nearest\":{\"allocations\":" << nearest.allocations
      << ",\"allocated_bytes\":" << nearest.allocated_bytes
      << ",\"registered_threads\":" << nearest.registered_threads
      << ",\"unregistered_allocations\":" << nearest.unregistered_allocations
      << "},\"evaluate\":{\"allocations\":" << evaluate.allocations
      << ",\"allocated_bytes\":" << evaluate.allocated_bytes
      << ",\"registered_threads\":" << evaluate.registered_threads
      << ",\"unregistered_allocations\":" << evaluate.unregistered_allocations
      << ",\"team_size\":" << evaluate_team_size << "}}\n";
}

}  // namespace

// Runs both real target scopes while leaving their eventual budgets to red tests.
int main() {
  try {
    const AllocationSnapshot nearest = probeDirectNearest();
    int evaluate_team_size = 0;
    const AllocationSnapshot evaluate = probeScanToMap(evaluate_team_size);
    require(nearest.registered_threads == 1,
            "direct query registration changed");
    require(nearest.unregistered_allocations == 0,
            "direct query used an unregistered thread");
    require(evaluate.registered_threads ==
                static_cast<std::uint64_t>(evaluate_team_size),
            "evaluate registration count changed");
    require(evaluate.unregistered_allocations == 0,
            "evaluate allocated on an unregistered worker");
    printSnapshot(nearest, evaluate, evaluate_team_size);
  } catch (const char* message) {
    std::cerr << "phase6_allocation_scope_probe: " << message << '\n';
    return 1;
  }
  return 0;
}
