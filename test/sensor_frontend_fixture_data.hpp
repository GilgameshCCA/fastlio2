#ifndef FAST_LIO_TEST_SENSOR_FRONTEND_FIXTURE_DATA_HPP
#define FAST_LIO_TEST_SENSOR_FRONTEND_FIXTURE_DATA_HPP

#include "fast_lio/core/sensor_frontend.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <string>
#include <unordered_map>
#include <vector>

namespace fast_lio {
namespace core {
namespace test {

/**
 * Parsed, test-only frontend slice of one stable legacy fixture.
 *
 * loadFrontendFixture() reads only public frontend configuration, input
 * events, sync outcomes, preprocessed source indices, and grouped IMU values.
 * The replay test consumes these value objects through SensorFrontend's public
 * API.
 *
 * This module does not parse or emulate processor, coordinator, EKF, map, or
 * output-writer state. It must not generate or rewrite fixture files, expose
 * these types to production, or become a general legacy protocol library.
 */
enum class FixtureEventKind {
  kLidar,
  kImu,
  kSync
};

struct FixtureEvent {
  FixtureEventKind kind;
  std::size_t event_index;
  std::string source_id;
  Mid360Frame lidar;
  ImuSample imu;
  std::size_t declared_source_points;
  std::vector<std::size_t> expected_preprocessed_indices;
};

struct ExpectedGroupedImu {
  std::string source_id;
  double corrected_timestamp_seconds;
  std::array<double, 3> linear_acceleration;
  std::array<double, 3> angular_velocity;
};

struct ExpectedSync {
  std::size_t event_index;
  bool ready;
  std::string frame_id;
  std::uint64_t epoch_id;
  double lidar_begin_time_seconds;
  double lidar_end_time_seconds;
  std::size_t imu_count;
  std::size_t point_count;
  std::vector<ExpectedGroupedImu> imu_samples;
};

struct FrontendFixture {
  SensorFrontendConfig config;
  std::vector<FixtureEvent> events;
  std::vector<ExpectedSync> expected_syncs;
  std::unordered_map<std::string, double> raw_imu_times;
};

// Loads one named fixture from the sensor_frontend test working directory.
FrontendFixture loadFrontendFixture(const std::string& case_name);

}  // namespace test
}  // namespace core
}  // namespace fast_lio

#endif  // FAST_LIO_TEST_SENSOR_FRONTEND_FIXTURE_DATA_HPP
