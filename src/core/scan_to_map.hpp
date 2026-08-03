#ifndef FAST_LIO_CORE_SCAN_TO_MAP_HPP
#define FAST_LIO_CORE_SCAN_TO_MAP_HPP

#include "imu_processor.hpp"
#include "local_map.hpp"
#include "mapping_math.hpp"

#include <Eigen/Core>
#include <pcl/filters/voxel_grid.h>

#include <array>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <vector>

namespace fast_lio {
namespace core {

/**
 * ROS-free point-to-plane measurement model and reusable frame scratch.
 *
 * ScanToMap borrows one LocalMap for synchronous queries and insertion. It
 * owns downsampled/world/effective clouds, per-point neighbor/plane/residual
 * data used by the IKFoM callable. The MappingEngine owner must call
 * downsample() before the filter invokes evaluate() and serialize every method.
 * reserve(), downsample(), and test fixture injection reject source counts
 * above kMaximumMappingSourcePoints before allocating frame scratch.
 *
 * Example:
 *   ScanToMap matcher(map, true);
 *   matcher.reserve(80000);
 *   matcher.downsample(undistorted, 0.5);
 *   matcher.evaluate(state, dynamic_measurement);
 *
 * This module must not publish, log, open files, own an EKF/IMU processor, or
 * retain ROS/coordinator types. Returned cloud references remain internal to
 * MappingEngine and must not be exposed as mutable public state.
 */

// Copied capacities used by fixed-input long-run checks.
struct ScanToMapCapacities {
  std::size_t body_point_capacity = 0;
  std::size_t world_point_capacity = 0;
  std::size_t neighbor_capacity = 0;
  std::size_t normal_capacity = 0;
  std::size_t effective_point_capacity = 0;
};

// Copied counters from the current frame's measurement callbacks.
struct ScanToMapStatistics {
  std::size_t effective_point_count = 0;
  std::size_t callback_count = 0;
  std::size_t no_effective_point_diagnostic_count = 0;
  double matching_duration_seconds = 0.0;
  double jacobian_construction_duration_seconds = 0.0;
};

#ifdef FAST_LIO_MAPPING_ENGINE_TESTING
// One copied per-point value used only by deterministic fixture tests.
struct ScanToMapPointSnapshot {
  mapping::Point world_point;
  mapping::PointVector neighbors;
  std::vector<float> squared_distances;
  bool selected = false;
  bool plane_attempted = false;
  bool plane_accepted = false;
  std::array<float, 4> plane{};
  float plane_residual = 0.0F;
  float residual_weight = 0.0F;
};
#endif

// Converts one LiDAR-frame point to world while preserving legacy fields.
mapping::Point transformLidarPointToWorld(
    const mapping::Point& point,
    const state_ikfom& state);

// Converts one LiDAR-frame point to the IMU body frame.
mapping::Point transformLidarPointToImu(
    const mapping::Point& point,
    const state_ikfom& state);

// Owns measurement scratch and applies the existing point-to-plane formulas.
class ScanToMap {
 public:
  // Binds one local map and the fixed extrinsic-Jacobian mode.
  ScanToMap(LocalMap& local_map, bool estimate_extrinsics);

  // Reserves up to the fixed source cap or rejects an oversized request.
  void reserve(std::size_t maximum_source_points);

  // Applies the existing PCL voxel filter and resets current-frame counters.
  void downsample(
      const ImuPointCloud& undistorted,
      double voxel_leaf_size);

#ifdef FAST_LIO_MAPPING_ENGINE_TESTING
  // Installs already-downsampled points for direct numeric fixture replay.
  void setDownsampledPointsForTesting(
      const mapping::PointVector& points);
#endif

  // Fills IKFoM dynamic h/h_x using current frame and borrowed local map.
  void evaluate(
      state_ikfom& state,
      esekfom::dyn_share_datastruct<double>& data);

  // Recomputes current downsampled world points from one committed state.
  const ImuPointCloud& transformDownsampledToWorld(
      const state_ikfom& state);

  // Applies the legacy incremental insertion policy after a filter update.
  LocalMapInsertion commitToMap(
      const state_ikfom& state,
      bool ekf_initialized);

  // Returns the immutable current downsampled LiDAR cloud.
  const ImuPointCloud& downsampledBody() const noexcept;

  // Returns the immutable current downsampled world cloud.
  const ImuPointCloud& downsampledWorld() const noexcept;

  // Copies current callback counters.
  ScanToMapStatistics statistics() const noexcept;

  // Copies current container capacities.
  ScanToMapCapacities capacities() const noexcept;

#ifdef FAST_LIO_MAPPING_ENGINE_TESTING
  // Copies per-point query and selection values for fixture verification.
  std::vector<ScanToMapPointSnapshot> pointSnapshots() const;

  // Copies effective body points up to the current logical count.
  mapping::PointVector effectiveBodyPoints() const;

  // Copies effective normals up to the current logical count.
  mapping::PointVector effectiveNormals() const;
#endif

 private:
  // Resizes logical frame storage without reducing prewarmed capacity.
  void resetFrameStorage(std::size_t point_count);

  LocalMap& local_map_;
  bool estimate_extrinsics_;
  ImuPointCloud downsampled_body_;
  ImuPointCloud downsampled_world_;
  mapping::PointVector normal_by_index_;
  mapping::PointVector effective_body_;
  mapping::PointVector effective_normals_;
  pcl::VoxelGrid<mapping::Point> voxel_filter_;
  ImuPointCloud::ConstPtr voxel_input_owner_;
  std::vector<LocalMapNeighbors> neighbors_;
  std::vector<std::uint8_t> selected_;
  std::vector<std::uint8_t> plane_attempted_;
  std::vector<std::uint8_t> plane_accepted_;
  std::vector<std::array<float, 4>> planes_;
  std::vector<float> plane_residuals_;
  std::vector<float> residual_weights_;
  std::vector<float> absolute_residuals_;
  std::size_t effective_point_count_ = 0;
  std::size_t callback_count_ = 0;
  std::size_t no_effective_point_diagnostic_count_ = 0;
  double matching_duration_seconds_ = 0.0;
  double jacobian_construction_duration_seconds_ = 0.0;
};

}  // namespace core
}  // namespace fast_lio

#endif  // FAST_LIO_CORE_SCAN_TO_MAP_HPP
