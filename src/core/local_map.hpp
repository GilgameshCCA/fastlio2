#ifndef FAST_LIO_CORE_LOCAL_MAP_HPP
#define FAST_LIO_CORE_LOCAL_MAP_HPP

#include "fast_lio/core/fast_lio_config.hpp"
#include "mapping_math.hpp"

#include <array>
#include <cstddef>
#include <memory>
#include <stdexcept>
#include <vector>

namespace fast_lio {
namespace core {

/**
 * Internal owner of the moving local cube and its incremental ikd-Tree.
 *
 * LocalMap is synchronous and noncopyable. It accepts world-frame points,
 * exposes copied statistics and neighbor results, and keeps KD_TREE nodes,
 * public PCL storage, rebuild activity, deletion scratch, and insertion
 * scratch behind this boundary. Mutation and statistics calls are serialized
 * by the owner; concurrent nearest() calls are read-only and each caller owns
 * its copied result. Callers must not retain assumptions about ikd-Tree node
 * identity or storage.
 *
 * Example:
 *   LocalMap map(0.5, 1000.0, 300.0);
 *   map.updateFieldOfView({0.0, 0.0, 0.0});
 *   if (map.initialize(world_points) ==
 *       LocalMapInitializationStatus::kInitialized) {
 *     const LocalMapNeighbors nearest = map.nearest(point);
 *   }
 *
 * This module must not access EKF, IMU, ROS, Livox, TF, publishers, files, or
 * input-cloud ownership. Coordinate transforms and match validity remain
 * MappingEngine/scan-to-map responsibilities.
 */

// Copied axis-aligned cube in the legacy float ikd-Tree representation.
struct LocalMapBox {
  // Inclusive lower bounds in x/y/z order.
  std::array<float, 3> minimum{};
  // Inclusive upper bounds in x/y/z order.
  std::array<float, 3> maximum{};
};

// Result of the guarded first-map construction.
enum class LocalMapInitializationStatus {
  // No tree exists and the supplied point count is at most five.
  kDeferred,
  // A first tree was built from more than five supplied world points.
  kInitialized,
  // A tree already existed, so the supplied points were not consumed.
  kAlreadyInitialized,
};

// Copied outcome of one local-cube update.
struct LocalMapUpdate {
  // True only when updateFieldOfView initialized the first local cube.
  bool initialized_box = false;
  // True only when at least one cube axis moved.
  bool moved = false;
  // Boxes deleted in the exact legacy x/y/z decision order.
  std::vector<LocalMapBox> deletion_boxes;
  // Valid points removed by this update.
  std::size_t deleted_point_count = 0;
  // Previously deleted points drained from ikd-Tree before this update.
  std::size_t collected_removed_point_count = 0;
  // Wall-clock time spent in the existing tree box-deletion call.
  double deletion_duration_seconds = 0.0;
};

// Five-neighbor query value with legacy squared-distance semantics.
struct LocalMapNeighbors {
  // Neighbors in the exact order returned by ikd-Tree.
  std::array<
      mapping::Point,
      static_cast<std::size_t>(mapping::kNearestNeighborCount)> points{};
  // Squared Euclidean distance corresponding to every returned point.
  std::array<
      float,
      static_cast<std::size_t>(mapping::kNearestNeighborCount)>
      squared_distances{};
  // Logical prefix populated by the guarded query.
  std::size_t size = 0;
  // True when capacity fail-stop rejected this query before returning values.
  bool capacity_rejected = false;

#ifdef FAST_LIO_MAPPING_ENGINE_TESTING
  // Preserves the pre-phase-six fixed-array call shape in legacy probes.
  LocalMapNeighbors() = default;
  // Treats the complete legacy fixed array as one five-neighbor prefix.
  LocalMapNeighbors(const std::array<
                    mapping::Point,
                    static_cast<std::size_t>(
                        mapping::kNearestNeighborCount)>& legacy_points)
      : points(legacy_points), size(legacy_points.size()) {}
#endif

  // Reports whether the logical neighbor prefix is empty.
  bool empty() const noexcept { return size == 0; }
};

// Copied counts from one incremental map insertion.
struct LocalMapInsertion {
  // Points sent through ikd-Tree voxel downsampling.
  std::size_t downsampled_candidate_count = 0;
  // Points inserted without ikd-Tree voxel downsampling.
  std::size_t direct_candidate_count = 0;
  // Wall-clock time spent only in the two legacy Add_Points calls.
  double insertion_duration_seconds = 0.0;

  // Returns the legacy reported insertion count.
  std::size_t insertedPointCount() const noexcept {
    return downsampled_candidate_count + direct_candidate_count;
  }
};

// Small copied state used by MappingEngine and bounded-lifetime tests.
struct LocalMapStatistics {
  // True after the first successful tree build.
  bool tree_initialized = false;
  // True after the first local-cube placement.
  bool box_initialized = false;
  // Current moving cube, meaningful only when box_initialized is true.
  LocalMapBox local_box;
  // Current total and last available valid ikd-Tree node counts.
  std::size_t total_point_count = 0;
  std::size_t valid_point_count = 0;
  // True when valid_point_count came from this call instead of its snapshot.
  bool valid_point_count_is_fresh = false;
  // Reusable component-owned scratch capacities.
  std::size_t deletion_box_capacity = 0;
#ifdef FAST_LIO_MAPPING_ENGINE_TESTING
  // Capacity retained only for the pre-phase-six long-run compatibility probe.
  std::size_t removed_point_capacity = 0;
#endif
  std::size_t downsampled_insert_capacity = 0;
  std::size_t direct_insert_capacity = 0;
  // Current and retained capacities of the two ikd rebuild point copies.
  std::size_t synchronous_rebuild_storage_points = 0;
  std::size_t tree_flatten_capacity = 0;
  std::size_t asynchronous_rebuild_storage_points = 0;
  std::size_t asynchronous_tree_flatten_capacity = 0;
  // Current and retained capacity of one ikd voxel-search scratch value.
  std::size_t downsample_search_points = 0;
  std::size_t downsample_search_capacity = 0;
  // Physical-node ownership counts; the synthetic root sentinel is excluded.
  std::size_t published_nodes = 0;
  std::size_t rebuild_candidate_nodes = 0;
  std::size_t detached_old_pending_delete_nodes = 0;
  std::size_t live_nodes = 0;
  std::size_t live_nodes_high_water = 0;
  std::size_t live_nodes_limit = 0;
  std::size_t deleted_point_cache = 0;
  std::size_t deleted_point_cache_high_water = 0;
  std::size_t deleted_point_cache_limit = 0;
  // Current, lifetime high-water, and fixed asynchronous rebuild-log counts.
  std::size_t rebuild_log_operations = 0;
  std::size_t rebuild_log_operations_high_water = 0;
  std::size_t rebuild_log_operations_limit = 0;
  // False after a latched capacity fault, including partial replay logging.
  bool usable = true;
};

class LocalMapTestAccess;

// Closed capacity signal used only across the LocalMap/MappingEngine boundary.
class LocalMapCapacityError : public std::runtime_error {
 public:
  // Preserves one stable stage diagnostic without exposing ikd internals.
  explicit LocalMapCapacityError(const char* message)
      : std::runtime_error(message) {}
};

// Owns one local map and every mutable ikd-Tree detail.
class LocalMap {
 public:
  // Validates and stores the existing map leaf/cube/range configuration.
  LocalMap(
      double map_voxel_leaf_size,
      double local_map_cube_length,
      double detection_range,
      std::size_t maximum_published_nodes =
          kDefaultMaximumPublishedMapNodes);
  // Stops ikd-Tree rebuild work before releasing all tree and scratch memory.
  ~LocalMap();

  // Tree ownership and worker lifetime forbid copying.
  LocalMap(const LocalMap&) = delete;
  // Mutable map state cannot be assigned across owners.
  LocalMap& operator=(const LocalMap&) = delete;

  // Builds the first tree only when more than five world points are supplied.
  LocalMapInitializationStatus initialize(
      const mapping::PointVector& world_points);

  // Moves the local cube and deletes obsolete boxes using legacy arithmetic.
  LocalMapUpdate updateFieldOfView(
      const std::array<double, 3>& lidar_world_position);

  // Returns up to five ordered neighbors and their squared distances.
  LocalMapNeighbors nearest(const mapping::Point& world_point);

  // Throws the closed capacity signal after parallel query workers rejoin.
  void throwIfCapacityFaulted() const;

  // Reserves the two per-frame insertion buckets without changing map state.
  void reserveFrameScratch(std::size_t maximum_world_points);

#ifdef FAST_LIO_MAPPING_ENGINE_TESTING
  // Prewarms only the legacy test probe's detached compatibility storage.
  void reserveMapScratch(std::size_t maximum_removed_points);
#endif

  /**
   * Applies the existing voxel-center incremental insertion policy.
   *
   * neighbors must contain at least one entry per world point. Existing-
   * neighbor eligibility and the EKF initialization gate are supplied by the
   * caller; this method does not mutate either input or any filter state.
   */
  LocalMapInsertion insert(
      const mapping::PointVector& world_points,
      const std::vector<LocalMapNeighbors>& neighbors,
      bool ekf_initialized);

  // Copies current counts, cube bounds, and reusable capacities.
  LocalMapStatistics statistics();

 private:
  class Impl;
  std::unique_ptr<Impl> impl_;

  friend class LocalMapTestAccess;
};

}  // namespace core
}  // namespace fast_lio

#endif  // FAST_LIO_CORE_LOCAL_MAP_HPP
