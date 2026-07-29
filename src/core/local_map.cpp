#include "local_map.hpp"

#ifdef FAST_LIO_MAPPING_ENGINE_TESTING
#include "local_map_test_access.hpp"
#endif

#include <ikd-Tree/ikd_Tree.h>
#include <omp.h>

#include <algorithm>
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
    double detection_range) {
  return
      std::isfinite(map_voxel_leaf_size) &&
      std::isfinite(local_map_cube_length) &&
      std::isfinite(detection_range) &&
      map_voxel_leaf_size > 0.0 &&
      local_map_cube_length > 0.0 &&
      detection_range > 0.0;
}

}  // namespace

// Hidden owner of the vendored tree and all reusable local-map scratch.
class LocalMap::Impl {
 public:
  // Constructs the legacy tree and pre-reserves fixed-size box scratch.
  Impl(
      double input_map_voxel_leaf_size,
      double input_local_map_cube_length,
      double input_detection_range)
      : map_voxel_leaf_size(input_map_voxel_leaf_size),
        local_map_cube_length(input_local_map_cube_length),
        detection_range(
            static_cast<float>(input_detection_range)) {
    deletion_tree_boxes.reserve(3);
    deletion_boxes.reserve(3);
  }

  // Replaces the tree while retaining component ownership of all storage.
  void rebuildUnchecked(const mapping::PointVector& points) {
    tree.set_downsample_param(
        static_cast<float>(map_voxel_leaf_size));
    tree.Build(points);
    last_valid_point_count = points.size();
  }

#ifdef FAST_LIO_MAPPING_ENGINE_TESTING
  // Copies valid tree points through the only permitted PCL storage access.
  mapping::PointVector copyValidPoints() {
    tree.PCL_Storage.clear();
    if (tree.Root_Node != nullptr) {
      tree.flatten(
          tree.Root_Node,
          tree.PCL_Storage,
          NOT_RECORD);
    }
    return tree.PCL_Storage;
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
  mapping::PointVector removed_points;
  mapping::PointVector downsampled_insert_points;
  mapping::PointVector direct_insert_points;
  std::size_t last_valid_point_count = 0;
#ifdef FAST_LIO_MAPPING_ENGINE_TESTING
  bool make_next_valid_count_unavailable = false;
  LocalMapInsertFaultPoint insert_fault_point =
      LocalMapInsertFaultPoint::kNone;
#endif
};

// Validates configuration before constructing the thread-owning implementation.
LocalMap::LocalMap(
    double map_voxel_leaf_size,
    double local_map_cube_length,
    double detection_range) {
  if (!configIsValid(
          map_voxel_leaf_size,
          local_map_cube_length,
          detection_range)) {
    throw std::invalid_argument("invalid local map configuration");
  }
  impl_ = std::make_unique<Impl>(
      map_voxel_leaf_size,
      local_map_cube_length,
      detection_range);
}

// Releases component scratch after the owned ikd-Tree stops its worker.
LocalMap::~LocalMap() = default;

// Preserves the legacy greater-than-five first-map construction gate.
LocalMapInitializationStatus LocalMap::initialize(
    const mapping::PointVector& world_points) {
  if (impl_->tree.Root_Node != nullptr) {
    return LocalMapInitializationStatus::kAlreadyInitialized;
  }
  if (world_points.size() <=
      static_cast<std::size_t>(mapping::kNearestNeighborCount)) {
    return LocalMapInitializationStatus::kDeferred;
  }
  impl_->rebuildUnchecked(world_points);
  return LocalMapInitializationStatus::kInitialized;
}

// Preserves local-cube movement thresholds, arithmetic, and axis order.
LocalMapUpdate LocalMap::updateFieldOfView(
    const std::array<double, 3>& lidar_world_position) {
  LocalMapUpdate result;
  impl_->deletion_boxes.clear();
  impl_->deletion_tree_boxes.clear();
  impl_->removed_points.clear();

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
  impl_->local_box = next_box;

  impl_->tree.acquire_removed_points(impl_->removed_points);
  result.collected_removed_point_count =
      impl_->removed_points.size();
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
  }
  result.moved = true;
  result.deletion_boxes = impl_->deletion_boxes;
  return result;
}

// Delegates one fixed five-neighbor query without leaking tree storage.
LocalMapNeighbors LocalMap::nearest(
    const mapping::Point& world_point) {
  LocalMapNeighbors result;
  impl_->tree.Nearest_Search(
      world_point,
      mapping::kNearestNeighborCount,
      result.points,
      result.squared_distances);
  return result;
}

// Prewarms both mutually exclusive insertion buckets to the source-point cap.
void LocalMap::reserveFrameScratch(
    std::size_t maximum_world_points) {
  impl_->downsampled_insert_points.reserve(
      maximum_world_points);
  impl_->direct_insert_points.reserve(
      maximum_world_points);
}

// Prewarms removed-point collection for a caller-defined fixed map scenario.
void LocalMap::reserveMapScratch(
    std::size_t maximum_removed_points) {
  impl_->removed_points.reserve(maximum_removed_points);
}

// Preserves the existing two-bucket incremental insertion decision.
LocalMapInsertion LocalMap::insert(
    const mapping::PointVector& world_points,
    const std::vector<mapping::PointVector>& neighbors,
    bool ekf_initialized) {
  if (world_points.size() != neighbors.size()) {
    throw std::invalid_argument(
        "local map points and neighbors differ in size");
  }

  impl_->downsampled_insert_points.clear();
  impl_->direct_insert_points.clear();
  impl_->downsampled_insert_points.reserve(world_points.size());
  impl_->direct_insert_points.reserve(world_points.size());
  for (std::size_t index = 0; index < world_points.size(); ++index) {
    const mapping::Point& world_point = world_points[index];
    const mapping::PointVector& nearest = neighbors[index];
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
    if (std::fabs(nearest[0].x - voxel_center.x) > half_voxel &&
        std::fabs(nearest[0].y - voxel_center.y) > half_voxel &&
        std::fabs(nearest[0].z - voxel_center.z) > half_voxel) {
      impl_->direct_insert_points.push_back(world_point);
      continue;
    }

    bool needs_add = true;
    for (int neighbor_index = 0;
         neighbor_index < mapping::kNearestNeighborCount;
         ++neighbor_index) {
      if (nearest.size() <
          static_cast<std::size_t>(
              mapping::kNearestNeighborCount)) {
        break;
      }
      if (mapping::squaredDistance(
              nearest[static_cast<std::size_t>(neighbor_index)],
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
  const double insertion_started = omp_get_wtime();
  impl_->tree.Add_Points(
      impl_->downsampled_insert_points,
      true);
#ifdef FAST_LIO_MAPPING_ENGINE_TESTING
  if (impl_->insert_fault_point ==
      LocalMapInsertFaultPoint::kAfterDownsampledAdd) {
    impl_->insert_fault_point = LocalMapInsertFaultPoint::kNone;
    throw std::runtime_error(
        "synthetic failure after downsampled map insertion");
  }
#endif
  impl_->tree.Add_Points(
      impl_->direct_insert_points,
      false);
#ifdef FAST_LIO_MAPPING_ENGINE_TESTING
  if (impl_->insert_fault_point ==
      LocalMapInsertFaultPoint::kAfterDirectAdd) {
    impl_->insert_fault_point = LocalMapInsertFaultPoint::kNone;
    throw std::runtime_error(
        "synthetic failure after direct map insertion");
  }
#endif
  result.insertion_duration_seconds =
      omp_get_wtime() - insertion_started;
  impl_->downsampled_insert_points.clear();
  impl_->direct_insert_points.clear();
  return result;
}

// Copies local-map state while keeping every tree pointer private.
LocalMapStatistics LocalMap::statistics() {
  LocalMapStatistics result;
  result.tree_initialized = impl_->tree.Root_Node != nullptr;
  result.box_initialized = impl_->box_initialized;
  result.local_box = impl_->local_box;
  result.total_point_count =
      static_cast<std::size_t>(impl_->tree.size());
  int sampled_valid_point_count = impl_->tree.validnum();
#ifdef FAST_LIO_MAPPING_ENGINE_TESTING
  if (impl_->make_next_valid_count_unavailable) {
    impl_->make_next_valid_count_unavailable = false;
    sampled_valid_point_count = -1;
  }
#endif
  if (sampled_valid_point_count >= 0) {
    impl_->last_valid_point_count =
        static_cast<std::size_t>(sampled_valid_point_count);
    result.valid_point_count_is_fresh = true;
  }
  result.valid_point_count = impl_->last_valid_point_count;
  result.deletion_box_capacity =
      impl_->deletion_boxes.capacity();
  result.removed_point_capacity =
      impl_->removed_points.capacity();
  result.downsampled_insert_capacity =
      impl_->downsampled_insert_points.capacity();
  result.direct_insert_capacity =
      impl_->direct_insert_points.capacity();
  result.tree_flatten_capacity =
      impl_->tree.PCL_Storage.capacity();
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
#endif

}  // namespace core
}  // namespace fast_lio
