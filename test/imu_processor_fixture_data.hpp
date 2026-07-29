#ifndef FAST_LIO_TEST_IMU_PROCESSOR_FIXTURE_DATA_HPP
#define FAST_LIO_TEST_IMU_PROCESSOR_FIXTURE_DATA_HPP

#include "imu_processor.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

namespace fast_lio {
namespace test_support {

/**
 * Read-only task-4.3 view of one fixed legacy IMU fixture.
 *
 * loadImuProcessorFixture() combines the existing frontend fixture loader with
 * the stable input, EKF, point, and cloud-metadata tables. The resulting value
 * records are consumed only by the internal ImuProcessor test executable.
 *
 * This module does not run SensorFrontend, reproduce prediction or
 * compensation formulas, write fixture files, restore the deleted legacy
 * protocol framework, or expose these records as a production API.
 */

// Absolute tolerance for grouped times and IMU values in case_manifest.json.
inline constexpr double kFixtureGroupTolerance = 1e-12;
// Absolute tolerance for complete IKFoM state and covariance comparisons.
inline constexpr double kFixtureEkfTolerance = 1e-9;
// Absolute tolerance for semantic point and PCL pose-metadata comparisons.
inline constexpr double kFixturePointTolerance = 1e-6;

// Fixed IKFoM covariance dimension represented by the legacy oracle.
inline constexpr std::size_t kFixtureStateDimension = 23;
// Fixed process-noise dimension represented by the legacy input.
inline constexpr std::size_t kFixtureProcessNoiseDimension = 12;

/**
 * Complete implementation-independent IKFoM state and covariance snapshot.
 *
 * Rotations and covariance use row-major order. Named vectors avoid depending
 * on generated manifold storage layout.
 */
struct ImuFixtureFilterSnapshot {
  std::size_t snapshot_index = 0;
  std::int64_t sync_index = -1;
  std::int64_t event_index = -1;
  std::array<double, 3> position{};
  std::array<double, 9> rotation_row_major{};
  std::array<double, 9> extrinsic_rotation_row_major{};
  std::array<double, 3> extrinsic_translation{};
  std::array<double, 3> velocity{};
  std::array<double, 3> gyroscope_bias{};
  std::array<double, 3> accelerometer_bias{};
  std::array<double, 3> gravity{};
  std::array<
      double,
      kFixtureStateDimension * kFixtureStateDimension>
      covariance_row_major{};
};

/**
 * One direct ImuProcessor call reconstructed from a fixed legacy sync row.
 */
struct ImuFixtureProcessorCall {
  std::size_t sync_index = 0;
  std::size_t event_index = 0;
  std::size_t processor_call_index = 0;
  std::uint64_t epoch_id = 0;
  std::string frame_id;
  double lidar_begin_time_seconds = 0.0;
  double lidar_end_time_seconds = 0.0;
  std::vector<core::GroupedImuSample> imu_samples;
  core::ImuPointCloud input_cloud;
  core::ImuProcessStatus expected_status =
      core::ImuProcessStatus::kFault;
  ImuFixtureFilterSnapshot expected_filter;
  core::ImuPointCloud expected_output;
};

/**
 * Complete setup and ordered call sequence for one legacy-equivalence case.
 */
struct ImuProcessorFixture {
  std::string case_name;
  std::array<double, 3> gyroscope_covariance{};
  std::array<double, 3> accelerometer_covariance{};
  std::array<double, 3> gyroscope_bias_covariance{};
  std::array<double, 3> accelerometer_bias_covariance{};
  std::array<double, 3> extrinsic_translation{};
  std::array<double, 9> extrinsic_rotation_row_major{};
  std::array<double, kFixtureProcessNoiseDimension>
      process_noise_diagonal{};
  ImuFixtureFilterSnapshot initial_filter;
  ImuFixtureFilterSnapshot expected_startup_filter;
  double first_lidar_time_seconds = 0.0;
  std::vector<ImuFixtureProcessorCall> calls;
};

// Loads one named fixed case from the sensor_frontend test working directory.
ImuProcessorFixture loadImuProcessorFixture(
    const std::string& case_name);

}  // namespace test_support
}  // namespace fast_lio

#endif  // FAST_LIO_TEST_IMU_PROCESSOR_FIXTURE_DATA_HPP
