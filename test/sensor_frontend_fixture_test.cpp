#include "sensor_frontend_fixture_test.hpp"

#include "fast_lio/core/sensor_frontend.hpp"
#include "sensor_frontend_fixture_data.hpp"
#include "sensor_frontend_test_access.hpp"

#include <cmath>
#include <cstddef>
#include <deque>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace fast_lio {
namespace core {
namespace test {
namespace {

struct ExpectedPoint {
  float x;
  float y;
  float z;
  float intensity;
  float curvature;
};

struct ExpectedFrame {
  std::string source_id;
  std::vector<ExpectedPoint> points;
};

// Stops fixture replay with one case-scoped diagnostic.
void require(
    bool condition,
    const std::string& case_name,
    const std::string& message) {
  if (!condition) {
    throw std::runtime_error(case_name + ": " + message);
  }
}

// Compares fixture floating-point values using the fixed V1/V2 tolerance.
void requireNear(
    double actual,
    double expected,
    const std::string& case_name,
    const std::string& message) {
  require(
      std::isfinite(actual) && std::isfinite(expected) &&
          std::abs(actual - expected) <= 1e-12,
      case_name,
      message);
}

// Copies the expected converted points before moving a fixture input frame.
ExpectedFrame makeExpectedFrame(const FixtureEvent& event) {
  ExpectedFrame expected{event.source_id, {}};
  expected.points.reserve(event.expected_preprocessed_indices.size());
  for (const std::size_t source_index :
       event.expected_preprocessed_indices) {
    const Mid360Point& point = event.lidar.points[source_index];
    expected.points.push_back(ExpectedPoint{
        point.x,
        point.y,
        point.z,
        static_cast<float>(point.reflectivity),
        static_cast<float>(point.offset_time) / 1000000.0f});
  }
  return expected;
}

// Requires one accepted fixture push in the baseline epoch.
void requireAcceptedPush(
    const PushResult& result,
    const std::string& case_name,
    const std::string& description) {
  require(
      result.status == PushStatus::kAccepted &&
          result.epoch_id == 0 &&
          !result.reset_reason.has_value(),
      case_name,
      description + " was not accepted in epoch zero");
}

// Compares one returned IMU against its stable raw/corrected value oracle.
void compareImu(
    const GroupedImuSample& actual,
    const ExpectedGroupedImu& expected,
    const FrontendFixture& fixture,
    const std::string& case_name) {
  const auto raw_time = fixture.raw_imu_times.find(expected.source_id);
  require(
      raw_time != fixture.raw_imu_times.end(),
      case_name,
      "grouped IMU source ID is absent from input");
  requireNear(
      actual.sample.raw_timestamp_seconds,
      raw_time->second,
      case_name,
      "raw IMU timestamp changed");
  requireNear(
      actual.corrected_timestamp_seconds,
      expected.corrected_timestamp_seconds,
      case_name,
      "corrected IMU timestamp changed");
  for (std::size_t axis = 0; axis < 3; ++axis) {
    requireNear(
        actual.sample.specific_force_g[axis],
        expected.linear_acceleration[axis],
        case_name,
        "linear acceleration changed");
    requireNear(
        actual.sample.angular_velocity_rad_per_second[axis],
        expected.angular_velocity[axis],
        case_name,
        "angular velocity changed");
  }
}

// Compares one public acquisition result and advances expected frame ownership.
std::size_t compareSync(
    MeasurementResult result,
    const ExpectedSync& expected,
    const FrontendFixture& fixture,
    std::deque<ExpectedFrame>& frames,
    const std::string& case_name) {
  require(
      !frames.empty() && frames.front().source_id == expected.frame_id,
      case_name,
      "selected LiDAR frame order changed");
  require(
      result.epoch_id == expected.epoch_id,
      case_name,
      "measurement result epoch changed");
  if (!expected.ready) {
    require(
        result.status == MeasurementStatus::kNotReady &&
            !result.measurement.has_value(),
        case_name,
        "not-ready sync produced a group");
    return 0;
  }

  require(
      result.status == MeasurementStatus::kReady &&
          result.measurement.has_value(),
      case_name,
      "ready sync did not produce a group");
  MeasurementGroup& group = *result.measurement;
  require(
      group.epoch_id == expected.epoch_id,
      case_name,
      "group epoch changed");
  requireNear(
      group.lidar_begin_time_seconds,
      expected.lidar_begin_time_seconds,
      case_name,
      "LiDAR begin time changed");
  requireNear(
      group.lidar_end_time_seconds,
      expected.lidar_end_time_seconds,
      case_name,
      "LiDAR end time changed");
  require(
      group.lidar != nullptr &&
          group.lidar->size() == expected.point_count,
      case_name,
      "preprocessed group point count changed");
  require(
      frames.front().points.size() == group.lidar->size(),
      case_name,
      "preprocessed index oracle count changed");
  for (std::size_t index = 0; index < group.lidar->size(); ++index) {
    const ExpectedPoint& point = frames.front().points[index];
    const auto& actual = group.lidar->points[index];
    require(
        std::isfinite(actual.x) &&
            std::abs(actual.x - point.x) <= 1e-6f &&
            std::isfinite(actual.y) &&
            std::abs(actual.y - point.y) <= 1e-6f &&
            std::isfinite(actual.z) &&
            std::abs(actual.z - point.z) <= 1e-6f &&
            std::isfinite(actual.intensity) &&
            std::abs(actual.intensity - point.intensity) <= 1e-6f &&
            std::isfinite(actual.curvature) &&
            std::abs(actual.curvature - point.curvature) <= 1e-6f,
        case_name,
        "preprocessed point fields changed");
  }
  require(
      group.imu_samples.size() == expected.imu_count,
      case_name,
      "grouped IMU count changed");
  for (std::size_t index = 0; index < group.imu_samples.size(); ++index) {
    compareImu(
        group.imu_samples[index],
        expected.imu_samples[index],
        fixture,
        case_name);
  }
  frames.pop_front();
  return group.imu_samples.size();
}

// Replays one stable case and proves ordered, exclusive frontend consumption.
void replayFixture(const std::string& case_name) {
  FrontendFixture fixture = loadFrontendFixture(case_name);
  SensorFrontend frontend(fixture.config);
  std::deque<ExpectedFrame> frames;
  std::size_t sync_index = 0;
  std::size_t pushed_imu_count = 0;
  std::size_t grouped_imu_count = 0;

  for (FixtureEvent& event : fixture.events) {
    if (event.kind == FixtureEventKind::kLidar) {
      ExpectedFrame expected_frame = makeExpectedFrame(event);
      requireAcceptedPush(
          frontend.pushLidar(std::move(event.lidar)),
          case_name,
          "LiDAR event");
      frames.push_back(std::move(expected_frame));
      continue;
    }
    if (event.kind == FixtureEventKind::kImu) {
      requireAcceptedPush(
          frontend.pushImu(event.imu),
          case_name,
          "IMU event");
      ++pushed_imu_count;
      continue;
    }

    require(
        sync_index < fixture.expected_syncs.size(),
        case_name,
        "input contains an unexpected sync");
    const ExpectedSync& expected = fixture.expected_syncs[sync_index];
    require(
        event.event_index == expected.event_index,
        case_name,
        "sync event index changed");
    grouped_imu_count += compareSync(
        frontend.tryGetMeasurement(),
        expected,
        fixture,
        frames,
        case_name);
    ++sync_index;
  }

  require(
      sync_index == fixture.expected_syncs.size(),
      case_name,
      "not every expected sync was replayed");
  const SensorFrontendTestSnapshot snapshot =
      SensorFrontendTestAccess::snapshot(frontend);
  require(
      frames.empty() &&
          snapshot.queued_lidar_frames == 0 &&
          !snapshot.has_pending_lidar,
      case_name,
      "LiDAR frame was duplicated or omitted");
  require(
      snapshot.queued_imu_samples ==
          pushed_imu_count - grouped_imu_count,
      case_name,
      "IMU sample was duplicated or omitted");
}

}  // namespace

// Replays both fixed legacy-equivalence frontend scenarios.
void runSensorFrontendFixtureTests() {
  replayFixture("legacy_stationary_initialization");
  replayFixture("legacy_motion_nonidentity_extrinsic");
}

}  // namespace test
}  // namespace core
}  // namespace fast_lio
