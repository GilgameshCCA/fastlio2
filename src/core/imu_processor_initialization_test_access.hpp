#ifndef FAST_LIO_CORE_IMU_PROCESSOR_INITIALIZATION_TEST_ACCESS_HPP
#define FAST_LIO_CORE_IMU_PROCESSOR_INITIALIZATION_TEST_ACCESS_HPP

#ifndef FAST_LIO_IMU_PROCESSOR_TESTING
#error "imu_processor_initialization_test_access.hpp is test-build-only"
#endif

#include "imu_processor.hpp"

namespace fast_lio {
namespace core {

/**
 * Read-only task-4.2 view of processor initialization state.
 *
 * This build-tree-only test contract exposes the values needed to lock the
 * legacy initialization formulas and ordering. It is not installed, does not
 * mutate processor storage, and does not expose propagation buffers or their
 * capacities; those remain in task 4.4.
 */
struct ImuProcessorInitializationSnapshot {
  // Running accelerometer mean after the last successful I group.
  Eigen::Vector3d mean_acceleration;
  // Running gyroscope mean after the last successful I group.
  Eigen::Vector3d mean_angular_velocity;
  // Running accelerometer covariance before configured-noise activation.
  Eigen::Vector3d accelerometer_covariance;
  // Running gyroscope covariance before configured-noise activation.
  Eigen::Vector3d gyroscope_covariance;
  // Configured accelerometer covariance activated after initialization.
  Eigen::Vector3d configured_accelerometer_covariance;
  // Configured gyroscope covariance activated after initialization.
  Eigen::Vector3d configured_gyroscope_covariance;
  // Configured gyroscope-bias covariance.
  Eigen::Vector3d gyroscope_bias_covariance;
  // Configured accelerometer-bias covariance.
  Eigen::Vector3d accelerometer_bias_covariance;
  // Last bias-corrected angular velocity used by propagation.
  Eigen::Vector3d last_angular_velocity;
  // Last scaled global acceleration used by propagation.
  Eigen::Vector3d last_scaled_acceleration;
  // Legacy count value after the last successful sample update.
  int sample_count;
  // Whether the next valid group still executes process-first initialization.
  bool needs_initialization;
  // Coordinator-supplied process-first LiDAR reference time.
  double first_lidar_time_seconds;
  // Explicit retained previous IMU value.
  std::optional<GroupedImuSample> last_imu;
  // Explicit previous LiDAR-end anchor.
  std::optional<double> last_lidar_end_time_seconds;
};

/**
 * Grants tests a value snapshot without exposing mutable processor state.
 *
 * Public interface: snapshot() copies only task-4.2 initialization fields.
 * It must not be included by production code or used to modify the processor.
 */
class ImuProcessorInitializationTestAccess {
 public:
  // Copies the initialization fields needed by deterministic golden tests.
  static ImuProcessorInitializationSnapshot snapshot(
      const ImuProcessor& processor) {
    return {
        processor.mean_acceleration_,
        processor.mean_angular_velocity_,
        processor.accelerometer_covariance_,
        processor.gyroscope_covariance_,
        processor.configured_accelerometer_covariance_,
        processor.configured_gyroscope_covariance_,
        processor.gyroscope_bias_covariance_,
        processor.accelerometer_bias_covariance_,
        processor.last_angular_velocity_,
        processor.last_scaled_acceleration_,
        processor.initialization_sample_count_,
        processor.needs_initialization_,
        processor.first_lidar_time_seconds_,
        processor.last_imu_,
        processor.last_lidar_end_time_seconds_};
  }
};

}  // namespace core
}  // namespace fast_lio

#endif  // FAST_LIO_CORE_IMU_PROCESSOR_INITIALIZATION_TEST_ACCESS_HPP
