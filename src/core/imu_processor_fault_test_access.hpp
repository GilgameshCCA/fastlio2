#ifndef FAST_LIO_CORE_IMU_PROCESSOR_FAULT_TEST_ACCESS_HPP
#define FAST_LIO_CORE_IMU_PROCESSOR_FAULT_TEST_ACCESS_HPP

#ifndef FAST_LIO_IMU_PROCESSOR_TESTING
#error "imu_processor_fault_test_access.hpp is test-build-only"
#endif

#include "imu_processor.hpp"

namespace fast_lio {
namespace core {

/**
 * Narrow test-only injection of the two impossible propagation-anchor states.
 *
 * These operations clear exactly one optional after initialization so tests
 * can prove process() rejects an internally inconsistent anchor pair. They do
 * not expose references, arbitrary mutation, runtime reset, recovery, or a
 * production C/I entry point, and this header is not installed.
 */
class ImuProcessorFaultTestAccess {
 public:
  // Removes only the retained IMU while preserving the LiDAR-end anchor.
  static void clearLastImu(ImuProcessor& processor) {
    processor.last_imu_.reset();
  }

  // Removes only the LiDAR-end anchor while preserving the retained IMU.
  static void clearLastLidarEndTime(ImuProcessor& processor) {
    processor.last_lidar_end_time_seconds_.reset();
  }
};

}  // namespace core
}  // namespace fast_lio

#endif  // FAST_LIO_CORE_IMU_PROCESSOR_FAULT_TEST_ACCESS_HPP
