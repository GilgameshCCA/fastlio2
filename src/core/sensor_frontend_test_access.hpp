#ifndef FAST_LIO_CORE_SENSOR_FRONTEND_TEST_ACCESS_HPP
#define FAST_LIO_CORE_SENSOR_FRONTEND_TEST_ACCESS_HPP

#ifndef FAST_LIO_SENSOR_FRONTEND_TESTING
#error "sensor_frontend_test_access.hpp is available only to test builds"
#endif

#include <cstddef>
#include <cstdint>
#include <optional>

#include "fast_lio/core/measurement_group.hpp"
#include "fast_lio/core/sensor_frontend.hpp"
#include "mid360_preprocessor_storage_test_access.hpp"

namespace fast_lio {
namespace core {

/**
 * Read-only snapshot of task-scoped private SensorFrontend state.
 *
 * Contract:
 * - Values are copies used to verify delayed preprocessing and corrected-time
 *   formulas without exposing production storage.
 * - queued_lidar_source_points counts only raw frames still awaiting their
 *   first preprocessing pass.
 * - preprocessing_calls is cumulative across frontend epochs.
 *
 * This type is declared in a non-installed source header and is compiled only
 * when FAST_LIO_SENSOR_FRONTEND_TESTING is enabled. Tests must not mutate
 * frontend storage through it or treat it as a production diagnostics API.
 */
struct SensorFrontendTestSnapshot {
  // Raw LiDAR frames waiting for their first preprocessing pass.
  std::size_t queued_lidar_frames;
  // Source points retained by the queued raw LiDAR frames.
  std::size_t queued_lidar_source_points;
  // Corrected-time IMU values retained by the frontend.
  std::size_t queued_imu_samples;
  // Whether one preprocessed LiDAR frame is waiting for grouping.
  bool has_pending_lidar;
  // Whether one raw frame is exclusively owned by preprocessing.
  bool has_in_flight_lidar;
  // Source points reserved by the in-flight raw frame.
  std::size_t in_flight_source_points;
  // Source-point count retained after the pending raw frame is released.
  std::size_t pending_source_points;
  // Preprocessed points owned by the pending frame.
  std::size_t pending_output_points;
  // Number of preprocessing calls made by this frontend instance.
  std::uint64_t preprocessing_calls;
  // Raw timestamp of the newest queued LiDAR frame, when present.
  std::optional<double> newest_lidar_raw_time_seconds;
  // Copy of the newest queued IMU value and its corrected time, when present.
  std::optional<GroupedImuSample> newest_imu;
  // Copy of the oldest queued IMU value and its corrected time, when present.
  std::optional<GroupedImuSample> oldest_imu;
  // Latest accepted raw LiDAR time retained by the current epoch.
  std::optional<double> last_raw_lidar_time_seconds;
  // Latest accepted raw IMU time retained by the current epoch.
  std::optional<double> last_raw_imu_time_seconds;
  // Latest corrected IMU time retained by the current epoch.
  std::optional<double> latest_corrected_imu_time_seconds;
  // Established automatic offset, absent while fixed-offset mode is active.
  std::optional<double> auto_offset_seconds;
};

/**
 * Read-only storage snapshot used by the task-3.4 long-run test.
 *
 * Contract:
 * - LiDAR frame and source-point counts include queued, in-flight, and pending
 *   input.
 * - High-water marks are lifetime maxima retained across frontend epochs.
 * - preprocessing covers every frontend-owned vector/PCL scratch container
 *   reused across frames.
 * - Raw frame vectors, the freshly allocated pending output, and grouped IMU
 *   results are transferred rather than reused and expose logical sizes only.
 *
 * This test-only value cannot mutate frontend state. Its capacities must not
 * be treated as process memory, RSS, or total allocation counts.
 */
struct SensorFrontendStorageSnapshot {
  // Current queued, in-flight, plus pending LiDAR frame count.
  std::size_t lidar_frames_including_pending;
  // Current queued, in-flight, plus pending source-point count.
  std::size_t lidar_source_points_including_pending;
  // Current corrected-time IMU value count.
  std::size_t imu_samples;
  // Current pending frame count, which is always zero or one.
  std::size_t pending_lidar_frames;
  // Current source and processed point counts owned by pending.
  std::size_t pending_source_points;
  std::size_t pending_output_points;
  // Lifetime maximum queued, in-flight, plus pending LiDAR frame count.
  std::size_t lidar_frames_high_water_mark;
  // Lifetime maximum queued, in-flight, plus pending source-point count.
  std::size_t lidar_source_points_high_water_mark;
  // Lifetime maximum corrected-time IMU value count.
  std::size_t imu_samples_high_water_mark;
  // Lifetime maximum pending frame count.
  std::size_t pending_lidar_frames_high_water_mark;
  // Lifetime maximum pending source and processed point counts.
  std::size_t pending_source_points_high_water_mark;
  std::size_t pending_output_points_high_water_mark;
  // Logical sizes and capacities of reusable preprocessing scratch storage.
  Mid360PreprocessorStorageSnapshot preprocessing;
};

/**
 * Test-only reader for private SensorFrontend state.
 *
 * Example:
 *   const auto snapshot = SensorFrontendTestAccess::snapshot(frontend);
 *   assert(snapshot.preprocessing_calls == 1);
 *
 * The implementation is linked only into test-enabled builds. It returns
 * copies and must not be installed, used by adapters, or used for runtime
 * coordination.
 */
class SensorFrontendTestAccess {
 public:
  // Returns one read-only value snapshot without changing frontend state.
  static SensorFrontendTestSnapshot snapshot(const SensorFrontend& frontend);

  // Returns storage sizes, high-water marks, and capacities without mutation.
  static SensorFrontendStorageSnapshot storageSnapshot(
      const SensorFrontend& frontend);
};

}  // namespace core
}  // namespace fast_lio

#endif  // FAST_LIO_CORE_SENSOR_FRONTEND_TEST_ACCESS_HPP
