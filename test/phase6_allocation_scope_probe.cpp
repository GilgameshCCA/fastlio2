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

namespace {

using fast_lio::core::LocalMap;
using fast_lio::core::LocalMapTestAccess;
using fast_lio::core::ImuPointCloud;
using fast_lio::core::ScanToMap;
using fast_lio::core::mapping::Point;
using fast_lio::core::mapping::PointVector;
using fast_lio::phase6_test::AllocationSnapshot;
using fast_lio::phase6_test::ScopedAllocationCounter;

// Stock PCL VoxelGrid owns two per-call 64-entry index vectors in this probe.
constexpr std::uint64_t kVoxelGridLibraryAllocationLimit = 2U;
constexpr std::uint64_t kVoxelGridLibraryByteLimit = 1024U;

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
  KD_TREE<Point>::NearestNeighborResult nearest;
  tree->Nearest_Search(query, nearest);
  ScopedAllocationCounter counter;
  tree->Nearest_Search(query, nearest);
  return counter.stop();
}

// Counts one VoxelGrid pass after output and filter state have been warmed.
AllocationSnapshot probeDownsample() {
  ImuPointCloud input;
  input.points = makeGrid(8U);
  input.width = static_cast<std::uint32_t>(input.size());
  input.height = 1U;
  input.is_dense = true;
  LocalMap map(0.5, 1000.0, 100.0);
  ScanToMap matcher(map, true);
  matcher.reserve(input.size());
  matcher.downsample(input, 0.1);
  ScopedAllocationCounter counter;
  matcher.downsample(input, 0.1);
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
#pragma omp parallel num_threads(MP_PROC_NUM)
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
    const AllocationSnapshot& downsample,
    const AllocationSnapshot& evaluate,
    const int evaluate_team_size) {
  std::cout
      << "{\"nearest\":{\"allocations\":" << nearest.allocations
      << ",\"allocated_bytes\":" << nearest.allocated_bytes
      << ",\"registered_threads\":" << nearest.registered_threads
      << ",\"unregistered_allocations\":" << nearest.unregistered_allocations
      << "},\"downsample\":{\"allocations\":" << downsample.allocations
      << ",\"allocated_bytes\":" << downsample.allocated_bytes
      << ",\"registered_threads\":" << downsample.registered_threads
      << ",\"unregistered_allocations\":"
      << downsample.unregistered_allocations
      << "},\"evaluate\":{\"allocations\":" << evaluate.allocations
      << ",\"allocated_bytes\":" << evaluate.allocated_bytes
      << ",\"registered_threads\":" << evaluate.registered_threads
      << ",\"unregistered_allocations\":" << evaluate.unregistered_allocations
      << ",\"team_size\":" << evaluate_team_size << "}}\n";
}

}  // namespace

// Proves fixed nearest and prewarmed matcher scopes do not allocate on the heap.
int main() {
  try {
    const AllocationSnapshot nearest = probeDirectNearest();
    const AllocationSnapshot downsample = probeDownsample();
    int evaluate_team_size = 0;
    const AllocationSnapshot evaluate = probeScanToMap(evaluate_team_size);
    require(evaluate_team_size == MP_PROC_NUM,
            "evaluate OpenMP team differs from the mapping build setting");
    require(nearest.registered_threads == 1,
            "direct query registration changed");
    require(nearest.unregistered_allocations == 0,
            "direct query used an unregistered thread");
    require(nearest.allocations == 0,
            "direct query still performs heap allocations");
    require(downsample.registered_threads == 1,
            "downsample registration changed");
    require(downsample.unregistered_allocations == 0,
            "downsample used an unregistered thread");
    require(downsample.allocations <= kVoxelGridLibraryAllocationLimit,
            "downsample exceeded the frozen PCL allocation count");
    require(downsample.allocated_bytes <= kVoxelGridLibraryByteLimit,
            "downsample exceeded the frozen PCL allocation bytes");
    require(evaluate.registered_threads ==
                static_cast<std::uint64_t>(evaluate_team_size),
            "evaluate registration count changed");
    require(evaluate.unregistered_allocations == 0,
            "evaluate allocated on an unregistered worker");
    require(evaluate.allocations == 0,
            "prewarmed evaluate still performs heap allocations");
    printSnapshot(nearest, downsample, evaluate, evaluate_team_size);
  } catch (const char* message) {
    std::cerr << "phase6_allocation_scope_probe: " << message << '\n';
    return 1;
  }
  return 0;
}
