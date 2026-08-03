#include "phase6_allocation_counter.hpp"

#include "mapping_math.hpp"

#include <ikd-Tree/ikd_Tree.h>

#include <cstddef>
#include <iostream>
#include <memory>

namespace {

using fast_lio::core::mapping::Point;
using fast_lio::core::mapping::PointVector;
using fast_lio::phase6_test::AllocationSnapshot;
using fast_lio::phase6_test::ScopedAllocationCounter;

constexpr std::size_t kQueryRepetitions = 1000;
using Tree = KD_TREE<Point>;

// Stops the red test with one stable diagnostic when a contract is absent.
void require(const bool condition, const char* message) {
  if (!condition) {
    throw message;
  }
}

// Creates a deterministic planar tree with more than five query candidates.
PointVector makeGrid() {
  PointVector points;
  points.reserve(20U * 20U);
  for (std::size_t y = 0; y < 20U; ++y) {
    for (std::size_t x = 0; x < 20U; ++x) {
      Point point;
      point.x = static_cast<float>(x) * 0.2F;
      point.y = static_cast<float>(y) * 0.2F;
      point.z = static_cast<float>((x + y) % 3U) * 0.01F;
      points.push_back(point);
    }
  }
  return points;
}

// Reports exact point-value equality without allocating in the query window.
bool samePoint(const Point& left, const Point& right) noexcept {
  return left.x == right.x && left.y == right.y && left.z == right.z &&
      left.intensity == right.intensity && left.normal_x == right.normal_x &&
      left.normal_y == right.normal_y && left.normal_z == right.normal_z &&
      left.curvature == right.curvature;
}

// Runs the frozen five-neighbor query repeatedly after one uncounted prewarm.
AllocationSnapshot runQueryWindow(bool& results_match) {
  PointVector points = makeGrid();
  auto tree = std::make_unique<Tree>();
  tree->Build(points);

  Point query = points[137U];
  query.x += 0.03F;
  Tree::NearestNeighborResult nearest;
  tree->Nearest_Search(query, nearest);
  const Tree::NearestNeighborResult expected = nearest;

  results_match = true;
  ScopedAllocationCounter counter;
  for (std::size_t repetition = 0;
       repetition < kQueryRepetitions;
       ++repetition) {
    tree->Nearest_Search(query, nearest);
    if (nearest.size != expected.size) {
      results_match = false;
      continue;
    }
    for (std::size_t index = 0; index < nearest.size; ++index) {
      if (!samePoint(nearest.points[index], expected.points[index]) ||
          nearest.squared_distances[index] !=
              expected.squared_distances[index]) {
        results_match = false;
      }
    }
  }
  return counter.stop();
}

}  // namespace

// Proves repeated fixed-result queries preserve values with zero heap allocation.
int main() {
  try {
    bool results_match = false;
    const AllocationSnapshot snapshot = runQueryWindow(results_match);
    std::cout << "queries=" << kQueryRepetitions
              << " allocations=" << snapshot.allocations
              << " deallocations=" << snapshot.deallocations
              << " allocated_bytes=" << snapshot.allocated_bytes << '\n';
    require(results_match, "nearest-neighbor values changed during repetition");
    require(snapshot.unregistered_allocations == 0,
            "query window allocated on an unregistered thread");
    require(snapshot.allocations == 0,
            "prewarmed Nearest_Search still performs heap allocations");
  } catch (const char* message) {
    std::cerr << "phase6_ikd_query_allocation_test: " << message << '\n';
    return 1;
  }
  return 0;
}
