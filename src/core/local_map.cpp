#include "local_map.hpp"

#ifdef FAST_LIO_MAPPING_ENGINE_TESTING
#include "local_map_test_access.hpp"
#endif

#include <ikd-Tree/ikd_Tree.h>
#include <omp.h>

#include <algorithm>
#include <atomic>
#include <cmath>
#include <stdexcept>
#include <utility>

namespace fast_lio {
namespace core {
namespace {

// Converts the component's copied box into the vendored ikd-Tree type.
BoxPointType toTreeBox(const LocalMapBox& box) {
  BoxPointType result;
  for (std::size_t axis = 0; axis < 3; ++axis) {
    result.vertex_min[axis] = box.minimum[axis];
    result.vertex_max[axis] = box.maximum[axis];
  }
  return result;
}

// Reports whether the three construction values are finite and positive.
bool configIsValid(
    double map_voxel_leaf_size,
    double local_map_cube_length,
    double detection_range,
    std::size_t maximum_published_nodes) {
  return
      std::isfinite(map_voxel_leaf_size) &&
      std::isfinite(local_map_cube_length) &&
      std::isfinite(detection_range) &&
      map_voxel_leaf_size > 0.0 &&
      local_map_cube_length > 0.0 &&
      detection_range > 0.0 &&
      maximum_published_nodes >= kMinimumPublishedMapNodes &&
      maximum_published_nodes <= kMaximumPublishedMapNodes;
}

constexpr std::size_t kDownsampledPointLogOperations = 3U;
constexpr std::size_t kDirectPointLogOperations = 2U;
constexpr std::size_t kDeletionBoxLogOperations = 2U;

// Computes the transaction log bound without allowing size_t overflow.
bool insertionLogOperations(
    const std::size_t downsampled_points,
    const std::size_t direct_points,
    std::size_t& result) {
  const std::size_t limit =
      KD_TREE<mapping::Point>::kRebuildLogOperationCapacity;
  if (downsampled_points >
      limit / kDownsampledPointLogOperations) {
    return false;
  }
  result = downsampled_points * kDownsampledPointLogOperations;
  if (direct_points >
      (limit - result) / kDirectPointLogOperations) {
    return false;
  }
  result += direct_points * kDirectPointLogOperations;
  return true;
}

}  // namespace

// Hidden owner of the vendored tree and all reusable local-map scratch.
class LocalMap::Impl {
 public:
  // Constructs the tree and pre-reserves fixed box and frame scratch.
  Impl(
      double input_map_voxel_leaf_size,
      double input_local_map_cube_length,
      double input_detection_range,
      std::size_t maximum_published_nodes)
      : map_voxel_leaf_size(input_map_voxel_leaf_size),
        local_map_cube_length(input_local_map_cube_length),
        detection_range(
            static_cast<float>(input_detection_range)),
        tree(0.5F, 0.6F, 0.2F, maximum_published_nodes) {
    deletion_tree_boxes.reserve(3);
    deletion_boxes.reserve(3);
    downsampled_insert_points.reserve(kMaximumMappingSourcePoints);
    direct_insert_points.reserve(kMaximumMappingSourcePoints);
  }

  // Replaces the tree while retaining component ownership of all storage.
  void rebuildUnchecked(const mapping::PointVector& points) {
    ensureUsable();
    tree.set_downsample_param(
        static_cast<float>(map_voxel_leaf_size));
    tree.Build(points);
    last_valid_point_count = points.size();
  }

  // Samples both ikd capacity latches without exposing either implementation.
  bool capacityFaulted() const noexcept {
    return tree.capacity_faulted();
  }

  // Rejects every operation after a partially committed capacity failure.
  void ensureUsable() {
    if (!usable.load(std::memory_order_acquire) || capacityFaulted()) {
      usable.store(false, std::memory_order_release);
      throw LocalMapCapacityError("local map is in capacity fail-stop");
    }
  }

  // Checks one whole foreground transaction before any map mutation.
  void requireRebuildLogCapacity(const std::size_t operations) {
    if (!tree.can_reserve_rebuild_log_operations(operations)) {
      throw LocalMapCapacityError("rebuild log capacity preflight rejected");
    }
  }

  // Latches fail-stop if a deep ikd write could not record its replay operation.
  void throwIfRebuildLogFaulted() {
    if (capacityFaulted()) {
      usable.store(false, std::memory_order_release);
      throw LocalMapCapacityError("rebuild log exhausted after map mutation");
    }
  }

#ifdef FAST_LIO_MAPPING_ENGINE_TESTING
  // Copies valid tree points through the tree's synchronized value boundary.
  mapping::PointVector copyValidPoints() {
    mapping::PointVector points;
    tree.copy_valid_points(points);
    return points;
  }
#endif

  double map_voxel_leaf_size;
  double local_map_cube_length;
  float detection_range;
  KD_TREE<mapping::Point> tree;
  bool box_initialized = false;
  LocalMapBox local_box;
  std::vector<LocalMapBox> deletion_boxes;
  std::vector<BoxPointType> deletion_tree_boxes;
  mapping::PointVector downsampled_insert_points;
  mapping::PointVector direct_insert_points;
  std::size_t last_valid_point_count = 0;
  std::atomic<bool> usable{true};
#ifdef FAST_LIO_MAPPING_ENGINE_TESTING
  mapping::PointVector legacy_removed_point_scratch;
  bool make_next_valid_count_unavailable = false;
  LocalMapInsertFaultPoint insert_fault_point =
      LocalMapInsertFaultPoint::kNone;
#endif
};

// Validates configuration before constructing the thread-owning implementation.
LocalMap::LocalMap(
    double map_voxel_leaf_size,
    double local_map_cube_length,
    double detection_range,
    std::size_t maximum_published_nodes) {
  if (!configIsValid(
          map_voxel_leaf_size,
          local_map_cube_length,
          detection_range,
          maximum_published_nodes)) {
    throw std::invalid_argument("invalid local map configuration");
  }
  impl_ = std::make_unique<Impl>(
      map_voxel_leaf_size,
      local_map_cube_length,
      detection_range,
      maximum_published_nodes);
}

// Releases component scratch after the owned ikd-Tree stops its worker.
LocalMap::~LocalMap() = default;

// Preserves the legacy greater-than-five first-map construction gate.
LocalMapInitializationStatus LocalMap::initialize(
    const mapping::PointVector& world_points) {
  impl_->ensureUsable();
  if (impl_->tree.node_statistics().published != 0U) {
    return LocalMapInitializationStatus::kAlreadyInitialized;
  }
  if (world_points.size() <=
      static_cast<std::size_t>(mapping::kNearestNeighborCount)) {
    return LocalMapInitializationStatus::kDeferred;
  }
  if (!impl_->tree.can_reserve_published_nodes(world_points.size())) {
    throw LocalMapCapacityError(
        "initial map exceeds published node capacity");
  }
  impl_->rebuildUnchecked(world_points);
  return LocalMapInitializationStatus::kInitialized;
}

// Preserves local-cube movement thresholds, arithmetic, and axis order.
LocalMapUpdate LocalMap::updateFieldOfView(
    const std::array<double, 3>& lidar_world_position) {
  impl_->ensureUsable();
  LocalMapUpdate result;
  impl_->deletion_boxes.clear();
  impl_->deletion_tree_boxes.clear();
  if (!impl_->box_initialized) {
    for (std::size_t axis = 0; axis < 3; ++axis) {
      impl_->local_box.minimum[axis] = static_cast<float>(
          lidar_world_position[axis] -
          impl_->local_map_cube_length / 2.0);
      impl_->local_box.maximum[axis] = static_cast<float>(
          lidar_world_position[axis] +
          impl_->local_map_cube_length / 2.0);
    }
    impl_->box_initialized = true;
    result.initialized_box = true;
    return result;
  }

  float distance_to_edge[3][2]{};
  bool needs_move = false;
  for (std::size_t axis = 0; axis < 3; ++axis) {
    distance_to_edge[axis][0] = static_cast<float>(std::fabs(
        lidar_world_position[axis] -
        impl_->local_box.minimum[axis]));
    distance_to_edge[axis][1] = static_cast<float>(std::fabs(
        lidar_world_position[axis] -
        impl_->local_box.maximum[axis]));
    if (distance_to_edge[axis][0] <=
            mapping::kLocalMapMoveThreshold *
                impl_->detection_range ||
        distance_to_edge[axis][1] <=
            mapping::kLocalMapMoveThreshold *
                impl_->detection_range) {
      needs_move = true;
    }
  }
  if (!needs_move) {
    return result;
  }

  LocalMapBox next_box = impl_->local_box;
  const float move_distance = static_cast<float>(std::max(
      (impl_->local_map_cube_length -
       2.0 * mapping::kLocalMapMoveThreshold *
           impl_->detection_range) *
          0.5 * 0.9,
      static_cast<double>(
          impl_->detection_range *
          (mapping::kLocalMapMoveThreshold - 1.0F))));
  for (std::size_t axis = 0; axis < 3; ++axis) {
    LocalMapBox deletion_box = impl_->local_box;
    if (distance_to_edge[axis][0] <=
        mapping::kLocalMapMoveThreshold *
            impl_->detection_range) {
      next_box.maximum[axis] -= move_distance;
      next_box.minimum[axis] -= move_distance;
      deletion_box.minimum[axis] =
          impl_->local_box.maximum[axis] - move_distance;
      impl_->deletion_boxes.push_back(deletion_box);
    } else if (distance_to_edge[axis][1] <=
               mapping::kLocalMapMoveThreshold *
                   impl_->detection_range) {
      next_box.maximum[axis] += move_distance;
      next_box.minimum[axis] += move_distance;
      deletion_box.maximum[axis] =
          impl_->local_box.minimum[axis] + move_distance;
      impl_->deletion_boxes.push_back(deletion_box);
    }
  }
  const std::size_t deletion_log_operations =
      impl_->deletion_boxes.size() * kDeletionBoxLogOperations;
  impl_->requireRebuildLogCapacity(deletion_log_operations);
  impl_->local_box = next_box;

  result.collected_removed_point_count =
      impl_->tree.release_removed_points();
  for (const LocalMapBox& box : impl_->deletion_boxes) {
    impl_->deletion_tree_boxes.push_back(toTreeBox(box));
  }
  if (!impl_->deletion_tree_boxes.empty()) {
    const double deletion_started = omp_get_wtime();
    result.deleted_point_count = static_cast<std::size_t>(
        impl_->tree.Delete_Point_Boxes(
            impl_->deletion_tree_boxes));
    result.deletion_duration_seconds =
        omp_get_wtime() - deletion_started;
    impl_->throwIfRebuildLogFaulted();
  }
  result.moved = true;
  result.deletion_boxes = impl_->deletion_boxes;
  return result;
}

// Delegates one fixed five-neighbor query without leaking tree storage.
LocalMapNeighbors LocalMap::nearest(
    const mapping::Point& world_point) {
  LocalMapNeighbors result;
  if (!impl_->usable.load(std::memory_order_acquire)) {
    result.capacity_rejected = true;
    return result;
  }
  KD_TREE<mapping::Point>::NearestNeighborResult fixed_result;
  impl_->tree.Nearest_Search(
      world_point,
      fixed_result);
  if (impl_->capacityFaulted()) {
    impl_->usable.store(false, std::memory_order_release);
    result.capacity_rejected = true;
    return result;
  }
  result.size = fixed_result.size;
  std::copy_n(
      fixed_result.points.begin(),
      result.size,
      result.points.begin());
  std::copy_n(
      fixed_result.squared_distances.begin(),
      result.size,
      result.squared_distances.begin());
  return result;
}

// Converts a worker-latched query failure into one serialized capacity signal.
void LocalMap::throwIfCapacityFaulted() const {
  impl_->ensureUsable();
}

// Prewarms both mutually exclusive insertion buckets to the source-point cap.
void LocalMap::reserveFrameScratch(
    std::size_t maximum_world_points) {
  if (maximum_world_points > kMaximumMappingSourcePoints) {
    throw std::invalid_argument(
        "local map frame scratch exceeds source-point capacity");
  }
  impl_->downsampled_insert_points.reserve(
      maximum_world_points);
  impl_->direct_insert_points.reserve(
      maximum_world_points);
}

#ifdef FAST_LIO_MAPPING_ENGINE_TESTING
// Prewarms the legacy test-only probe without restoring production ownership.
void LocalMap::reserveMapScratch(
    const std::size_t maximum_removed_points) {
  impl_->legacy_removed_point_scratch.reserve(maximum_removed_points);
}
#endif

// Preserves the existing two-bucket incremental insertion decision.
LocalMapInsertion LocalMap::insert(
    const mapping::PointVector& world_points,
    const std::vector<LocalMapNeighbors>& neighbors,
    bool ekf_initialized) {
  impl_->ensureUsable();
  if (neighbors.size() < world_points.size()) {
    throw std::invalid_argument(
        "local map has fewer neighbors than points");
  }
  if (world_points.size() > kMaximumMappingSourcePoints) {
    throw LocalMapCapacityError(
        "map insertion exceeds source-point capacity");
  }

  impl_->downsampled_insert_points.clear();
  impl_->direct_insert_points.clear();
  impl_->downsampled_insert_points.reserve(world_points.size());
  impl_->direct_insert_points.reserve(world_points.size());
  for (std::size_t index = 0; index < world_points.size(); ++index) {
    const mapping::Point& world_point = world_points[index];
    const LocalMapNeighbors& nearest = neighbors[index];
    if (nearest.empty() || !ekf_initialized) {
      impl_->downsampled_insert_points.push_back(world_point);
      continue;
    }

    mapping::Point voxel_center;
    voxel_center.x = static_cast<float>(
        std::floor(
            world_point.x / impl_->map_voxel_leaf_size) *
            impl_->map_voxel_leaf_size +
        0.5 * impl_->map_voxel_leaf_size);
    voxel_center.y = static_cast<float>(
        std::floor(
            world_point.y / impl_->map_voxel_leaf_size) *
            impl_->map_voxel_leaf_size +
        0.5 * impl_->map_voxel_leaf_size);
    voxel_center.z = static_cast<float>(
        std::floor(
            world_point.z / impl_->map_voxel_leaf_size) *
            impl_->map_voxel_leaf_size +
        0.5 * impl_->map_voxel_leaf_size);
    const float point_distance =
        mapping::squaredDistance(world_point, voxel_center);

    const double half_voxel =
        0.5 * impl_->map_voxel_leaf_size;
    if (std::fabs(nearest.points[0].x - voxel_center.x) > half_voxel &&
        std::fabs(nearest.points[0].y - voxel_center.y) > half_voxel &&
        std::fabs(nearest.points[0].z - voxel_center.z) > half_voxel) {
      impl_->direct_insert_points.push_back(world_point);
      continue;
    }

    bool needs_add = true;
    for (int neighbor_index = 0;
         neighbor_index < mapping::kNearestNeighborCount;
         ++neighbor_index) {
      if (nearest.size <
          static_cast<std::size_t>(
              mapping::kNearestNeighborCount)) {
        break;
      }
      if (mapping::squaredDistance(
              nearest.points[
                  static_cast<std::size_t>(neighbor_index)],
              voxel_center) < point_distance) {
        needs_add = false;
        break;
      }
    }
    if (needs_add) {
      impl_->downsampled_insert_points.push_back(world_point);
    }
  }

  LocalMapInsertion result;
  result.downsampled_candidate_count =
      impl_->downsampled_insert_points.size();
  result.direct_candidate_count =
      impl_->direct_insert_points.size();
  const std::size_t insertion_node_count =
      result.downsampled_candidate_count + result.direct_candidate_count;
  if (!impl_->tree.can_reserve_published_nodes(insertion_node_count)) {
    impl_->downsampled_insert_points.clear();
    impl_->direct_insert_points.clear();
    throw LocalMapCapacityError(
        "map insertion exceeds published node capacity");
  }
  std::size_t rebuild_log_operations = 0;
  if (!insertionLogOperations(
          result.downsampled_candidate_count,
          result.direct_candidate_count,
          rebuild_log_operations)) {
    impl_->downsampled_insert_points.clear();
    impl_->direct_insert_points.clear();
    throw LocalMapCapacityError(
        "map insertion exceeds rebuild log transaction capacity");
  }
  try {
    impl_->requireRebuildLogCapacity(rebuild_log_operations);
  } catch (const LocalMapCapacityError&) {
    impl_->downsampled_insert_points.clear();
    impl_->direct_insert_points.clear();
    throw;
  }
  const double insertion_started = omp_get_wtime();
  bool mutation_started = false;
  try {
    mutation_started = !impl_->downsampled_insert_points.empty();
    impl_->tree.Add_Points(
        impl_->downsampled_insert_points,
        true);
    impl_->throwIfRebuildLogFaulted();
#ifdef FAST_LIO_MAPPING_ENGINE_TESTING
    if (impl_->insert_fault_point ==
        LocalMapInsertFaultPoint::kAfterDownsampledAdd) {
      impl_->insert_fault_point = LocalMapInsertFaultPoint::kNone;
      throw std::runtime_error(
          "synthetic failure after downsampled map insertion");
    }
    if (impl_->insert_fault_point ==
        LocalMapInsertFaultPoint::kCapacityAfterDownsampledAdd) {
      impl_->insert_fault_point = LocalMapInsertFaultPoint::kNone;
      throw LocalMapCapacityError(
          "synthetic capacity failure after downsampled insertion");
    }
#endif
    mutation_started =
        mutation_started || !impl_->direct_insert_points.empty();
    impl_->tree.Add_Points(
        impl_->direct_insert_points,
        false);
    impl_->throwIfRebuildLogFaulted();
#ifdef FAST_LIO_MAPPING_ENGINE_TESTING
    if (impl_->insert_fault_point ==
        LocalMapInsertFaultPoint::kAfterDirectAdd) {
      impl_->insert_fault_point = LocalMapInsertFaultPoint::kNone;
      throw std::runtime_error(
          "synthetic failure after direct map insertion");
    }
#endif
  } catch (const LocalMapCapacityError&) {
    if (mutation_started) {
      impl_->usable.store(false, std::memory_order_release);
    }
    impl_->downsampled_insert_points.clear();
    impl_->direct_insert_points.clear();
    throw;
  } catch (const std::length_error&) {
    if (mutation_started) {
      impl_->usable.store(false, std::memory_order_release);
    }
    impl_->downsampled_insert_points.clear();
    impl_->direct_insert_points.clear();
    throw LocalMapCapacityError(
        "ikd node capacity failed during map insertion");
  } catch (...) {
    impl_->downsampled_insert_points.clear();
    impl_->direct_insert_points.clear();
    throw;
  }
  result.insertion_duration_seconds =
      omp_get_wtime() - insertion_started;
  impl_->downsampled_insert_points.clear();
  impl_->direct_insert_points.clear();
  return result;
}

// Copies local-map state while keeping every tree pointer private.
LocalMapStatistics LocalMap::statistics() {
  LocalMapStatistics result;
  const auto nodes = impl_->tree.node_statistics();
  result.tree_initialized = nodes.published != 0U;
  result.box_initialized = impl_->box_initialized;
  result.local_box = impl_->local_box;
  result.total_point_count = nodes.published_tree_size;
  std::size_t sampled_valid_point_count =
      nodes.valid_published_points;
  bool valid_point_count_is_fresh = true;
#ifdef FAST_LIO_MAPPING_ENGINE_TESTING
  if (impl_->make_next_valid_count_unavailable) {
    impl_->make_next_valid_count_unavailable = false;
    valid_point_count_is_fresh = false;
  }
#endif
  if (valid_point_count_is_fresh) {
    impl_->last_valid_point_count = sampled_valid_point_count;
  }
  result.valid_point_count_is_fresh = valid_point_count_is_fresh;
  result.valid_point_count = impl_->last_valid_point_count;
  result.deletion_box_capacity =
      impl_->deletion_boxes.capacity();
#ifdef FAST_LIO_MAPPING_ENGINE_TESTING
  result.removed_point_capacity =
      impl_->legacy_removed_point_scratch.capacity();
#endif
  result.downsampled_insert_capacity =
      impl_->downsampled_insert_points.capacity();
  result.direct_insert_capacity =
      impl_->direct_insert_points.capacity();
  result.synchronous_rebuild_storage_points =
      nodes.synchronous_rebuild_storage_points;
  result.tree_flatten_capacity =
      nodes.synchronous_rebuild_storage_capacity;
  result.asynchronous_rebuild_storage_points =
      nodes.asynchronous_rebuild_storage_points;
  result.asynchronous_tree_flatten_capacity =
      nodes.asynchronous_rebuild_storage_capacity;
  result.downsample_search_points = nodes.downsample_search_points;
  result.downsample_search_capacity = nodes.downsample_search_capacity;
  result.published_nodes = nodes.published;
  result.rebuild_candidate_nodes = nodes.rebuild_candidate;
  result.detached_old_pending_delete_nodes =
      nodes.detached_old_pending_delete;
  result.live_nodes = nodes.live;
  result.live_nodes_high_water = nodes.live_high_water;
  result.live_nodes_limit = nodes.live_limit;
  result.deleted_point_cache = nodes.deleted_point_cache;
  result.deleted_point_cache_high_water =
      nodes.deleted_point_cache_high_water;
  result.deleted_point_cache_limit =
      nodes.deleted_point_cache_limit;
  const auto rebuild_log =
      impl_->tree.rebuild_log_statistics();
  result.rebuild_log_operations = rebuild_log.operations;
  result.rebuild_log_operations_high_water =
      rebuild_log.high_watermark;
  result.rebuild_log_operations_limit = rebuild_log.limit;
  result.usable =
      impl_->usable.load(std::memory_order_acquire) &&
      !nodes.capacity_faulted &&
      !rebuild_log.capacity_faulted;
  if (!result.usable) {
    impl_->usable.store(false, std::memory_order_release);
  }
  return result;
}

#ifdef FAST_LIO_MAPPING_ENGINE_TESTING
// Gives direct tree fixtures controlled rebuild access without production API.
void LocalMapTestAccess::rebuildUnchecked(
    LocalMap& map,
    const mapping::PointVector& points) {
  map.impl_->rebuildUnchecked(points);
}

// Copies current valid points for canonical fixture comparison.
mapping::PointVector LocalMapTestAccess::copyValidPoints(
    LocalMap& map) {
  return map.impl_->copyValidPoints();
}

// Copies the private tree's rebuild handshake for deterministic test waits.
bool LocalMapTestAccess::rebuildActive(LocalMap& map) {
  return map.impl_->tree.rebuild_active_for_testing();
}

// Makes one statistics call exercise ikd-Tree's unavailable sentinel.
void LocalMapTestAccess::makeNextValidPointCountUnavailable(
    LocalMap& map) {
  map.impl_->make_next_valid_count_unavailable = true;
}

// Arms one exception after the first real Add_Points call.
void LocalMapTestAccess::failNextInsertAfterDownsampledAdd(
    LocalMap& map) {
  map.impl_->insert_fault_point =
      LocalMapInsertFaultPoint::kAfterDownsampledAdd;
}

// Arms one exception after the second real Add_Points call.
void LocalMapTestAccess::failNextInsertAfterDirectAdd(
    LocalMap& map) {
  map.impl_->insert_fault_point =
      LocalMapInsertFaultPoint::kAfterDirectAdd;
}

// Arms one capacity failure after the first real Add_Points call.
void LocalMapTestAccess::failNextInsertCapacityAfterDownsampledAdd(
    LocalMap& map) {
  map.impl_->insert_fault_point =
      LocalMapInsertFaultPoint::kCapacityAfterDownsampledAdd;
}

// Fills exact production logger slots for an atomic preflight fixture.
bool LocalMapTestAccess::fillRebuildLog(
    LocalMap& map,
    const std::size_t operation_count) {
  return map.impl_->tree.fill_rebuild_log_for_testing(
      operation_count);
}

// Latches one real logger overflow for LocalMap fail-stop propagation tests.
void LocalMapTestAccess::faultRebuildLog(LocalMap& map) {
  map.impl_->tree.fault_rebuild_log_for_testing();
}
#endif

}  // namespace core
}  // namespace fast_lio
