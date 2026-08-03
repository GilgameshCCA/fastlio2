#ifndef FAST_LIO_CORE_FAST_LIO_CONFIG_HPP
#define FAST_LIO_CORE_FAST_LIO_CONFIG_HPP

#include <array>
#include <cstddef>

#include "fast_lio/core/sensor_frontend.hpp"

namespace fast_lio {
namespace core {

/**
 * Construction-only configuration for the installed asynchronous core.
 *
 * Contract:
 * - frontend and mapping preserve the existing synchronous FAST-LIO2 units
 *   and algorithm parameters.
 * - outputs selects only materialized result products; it never changes
 *   filtering, matching, state estimation, or map updates.
 * - result_queue_capacity is the caller's maximum queued result count Q.
 *   The core owns exactly Q+2 result slots and rejects zero or overflow.
 * - Construction validates and copies all values. A running instance has no
 *   dynamic reconfiguration interface.
 *
 * Example:
 *   FastLioCoreConfig config;
 *   config.result_queue_capacity = 4;
 *   config.outputs.downsampled_world = true;
 *
 * ROS topics, frames, QoS, publication, files, runtime paths, and executors
 * do not belong in this module. Callers must not use output selection to infer
 * whether the mapping algorithm computes its required internal scratch.
 */

// Existing maximum source-point policy shared by frontend and mapping.
inline constexpr std::size_t kMaximumMappingSourcePoints = 80000;

// Accepted construction range and default for published physical map nodes.
inline constexpr std::size_t kMinimumPublishedMapNodes = 80000;
inline constexpr std::size_t kDefaultMaximumPublishedMapNodes = 500000;
inline constexpr std::size_t kMaximumPublishedMapNodes = 500000;

// Extra slots reserved for one publishing and one generating result.
inline constexpr std::size_t kResultPoolExtraSlots = 2;

/**
 * Existing mapping parameters copied into each new estimation session.
 *
 * Distances are metres, FOV is degrees, IMU covariance values retain their
 * existing formula units, and rotations are row-major. Construction rejects
 * non-finite values, nonpositive leaf/cube/range values, invalid rotations,
 * nonpositive iteration counts, and map-node limits outside the published
 * range before owned algorithm state is created.
 * This value contains no filter state, map state, ROS parameter handles, or
 * mutable reference to another module.
 */
struct MappingConfig {
  // Scan voxel leaf size used before matching.
  double scan_voxel_leaf_size = 0.5;
  // Map voxel leaf size used by incremental insertion.
  double map_voxel_leaf_size = 0.5;
  // Side length of the moving local-map cube.
  double local_map_cube_length = 1000.0;
  // Existing LiDAR detection range used by local-map movement.
  double detection_range = 300.0;
  // Existing configured FOV before the legacy +10 degree capped adjustment.
  double field_of_view_degrees = 180.0;
  // Existing IKFoM maximum iteration parameter.
  int maximum_iterations = 4;
  // Enables the existing online extrinsic Jacobian columns.
  bool estimate_extrinsics = true;
  // LiDAR-to-IMU translation in metres.
  std::array<double, 3> lidar_to_imu_translation{};
  // LiDAR-to-IMU rotation in row-major order.
  std::array<double, 9> lidar_to_imu_rotation{
      1.0, 0.0, 0.0,
      0.0, 1.0, 0.0,
      0.0, 0.0, 1.0};
  // Existing scalar gyroscope measurement covariance.
  double gyroscope_covariance = 0.1;
  // Existing scalar accelerometer measurement covariance.
  double accelerometer_covariance = 0.1;
  // Existing scalar gyroscope-bias covariance.
  double gyroscope_bias_covariance = 0.0001;
  // Existing scalar accelerometer-bias covariance.
  double accelerometer_bias_covariance = 0.0001;
  // Hard construction-time limit for published non-sentinel map nodes.
  std::size_t maximum_published_map_nodes =
      kDefaultMaximumPublishedMapNodes;
};

/**
 * Five optional point-cloud products copied into a leased frame result.
 *
 * Every product defaults off. A false field guarantees that its public result
 * storage is not reserved or materialized; it does not suppress point data
 * required internally by FAST-LIO2.
 */
struct FastLioOutputSelection {
  // Retains the motion-undistorted cloud in the LiDAR sensor frame.
  bool undistorted_lidar = false;
  // Retains the mapping-downsampled cloud in the LiDAR sensor frame.
  bool downsampled_lidar = false;
  // Retains the motion-undistorted cloud transformed to the world frame.
  bool undistorted_world = false;
  // Retains the mapping-downsampled cloud transformed to the world frame.
  bool downsampled_world = false;
  // Retains the motion-undistorted cloud transformed to the IMU body frame.
  bool undistorted_imu_body = false;
};

/**
 * Complete immutable-after-construction configuration for FastLioCore.
 *
 * The value aggregates existing frontend and mapping boundaries with only the
 * result-product selection and caller queue capacity added by the asynchronous
 * runtime. Modules consume their owned copies and must not reach across this
 * aggregate to modify another module's state.
 */
struct FastLioCoreConfig {
  // Existing preprocessing, grouping, clock, and input-capacity policies.
  SensorFrontendConfig frontend;
  // Existing IMU, filter, matching, and local-map construction parameters.
  MappingConfig mapping;
  // Public result products requested for every eligible frame.
  FastLioOutputSelection outputs;
  // Caller queue capacity Q; the core allocates exactly Q+2 result slots.
  std::size_t result_queue_capacity = 4;
};

}  // namespace core
}  // namespace fast_lio

#endif  // FAST_LIO_CORE_FAST_LIO_CONFIG_HPP
