#ifndef FAST_LIO_CORE_IMU_PROCESSOR_STORAGE_TEST_ACCESS_HPP
#define FAST_LIO_CORE_IMU_PROCESSOR_STORAGE_TEST_ACCESS_HPP

#ifndef FAST_LIO_IMU_PROCESSOR_TESTING
#error "imu_processor_storage_test_access.hpp is test-build-only"
#endif

#include "imu_processor.hpp"

#include <cstddef>

namespace fast_lio {
namespace core {

/**
 * Read-only size/capacity copy of the planned reusable pose/point buffers.
 *
 * imu_poses_ and output_scratch_.points are the processor-owned vector/PCL
 * point buffers planned for reuse across process() calls. This test-build-only
 * snapshot does not include other PCL metadata, input groups, caller output,
 * local prediction objects, references, pointers, allocators, RSS, or
 * allocation counts.
 */
struct ImuProcessorStorageSnapshot {
  // Current number of integrated pose records.
  std::size_t imu_pose_size;
  // Retained capacity of the integrated-pose vector.
  std::size_t imu_pose_capacity;
  // Current number of points in the reusable output scratch cloud.
  std::size_t output_point_size;
  // Retained capacity of the reusable output scratch point vector.
  std::size_t output_point_capacity;
};

/**
 * Read-only value copy of processor state not covered by initialization tests.
 *
 * Together with ImuProcessorInitializationSnapshot, this structure covers
 * every private processor field. The separate storage snapshot preserves the
 * original vector capacities, which ordinary value copies do not retain.
 */
struct ImuProcessorOwnedStateSnapshot {
  // Process-noise matrix retained between propagation calls.
  Eigen::Matrix<double, 12, 12> process_noise;
  // LiDAR-to-IMU rotation used by initialization and compensation.
  Eigen::Matrix3d lidar_rotation_wrt_imu;
  // LiDAR-to-IMU translation used by initialization and compensation.
  Eigen::Vector3d lidar_translation_wrt_imu;
  // Complete retained pose-buffer values.
  std::vector<ImuPose> imu_poses;
  // Complete retained point scratch and PCL metadata.
  ImuPointCloud output_scratch;
};

/**
 * Grants tests one value snapshot without exposing mutable processor storage.
 *
 * Public interface: snapshot() copies four buffer measurements;
 * ownedStateSnapshot() copies the remaining propagation/configuration values.
 * Neither interface returns references or pointers, and this header must not
 * be included by production code.
 */
class ImuProcessorStorageTestAccess {
 public:
  // Copies logical sizes and retained capacities of both reusable containers.
  static ImuProcessorStorageSnapshot snapshot(
      const ImuProcessor& processor) {
    return {
        processor.imu_poses_.size(),
        processor.imu_poses_.capacity(),
        processor.output_scratch_.points.size(),
        processor.output_scratch_.points.capacity()};
  }

  // Copies owned configuration and propagation-cache values for fault tests.
  static ImuProcessorOwnedStateSnapshot ownedStateSnapshot(
      const ImuProcessor& processor) {
    return {
        processor.process_noise_,
        processor.lidar_rotation_wrt_imu_,
        processor.lidar_translation_wrt_imu_,
        processor.imu_poses_,
        processor.output_scratch_};
  }
};

}  // namespace core
}  // namespace fast_lio

#endif  // FAST_LIO_CORE_IMU_PROCESSOR_STORAGE_TEST_ACCESS_HPP
