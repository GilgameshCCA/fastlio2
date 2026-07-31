#include "sensor_frontend_validation_test.hpp"

#include "fast_lio/core/sensor_frontend.hpp"
#include "sensor_frontend_test_access.hpp"

#include <cstddef>
#include <cstdint>
#include <limits>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>

namespace fast_lio {
namespace core {
namespace test {
namespace {

// Stops one validation check with a precise diagnostic.
void require(bool condition, const std::string& message) {
  if (!condition) {
    throw std::runtime_error(message);
  }
}

// Returns a valid frontend configuration with deterministic preprocessing.
SensorFrontendConfig makeConfig() {
  return SensorFrontendConfig{{false, 4, 0.01, 1}};
}

// Returns a source frame whose selected point can distinguish rejected input.
Mid360Frame makeFrame(
    double timestamp_seconds,
    float selected_x = 1.0F,
    std::uint8_t reflectivity = 10,
    std::uint32_t offset_nanoseconds = 0) {
  return Mid360Frame{
      timestamp_seconds,
      {
          Mid360Point{99, 99, 99, 0, 0, 0, 0},
          Mid360Point{
              selected_x, 0, 0, reflectivity, 0, 0,
              offset_nanoseconds},
      }};
}

// Returns one finite IMU sample with recognizable payload fields.
ImuSample makeImu(double raw_timestamp_seconds) {
  return ImuSample{
      raw_timestamp_seconds, {1.0, 2.0, 3.0}, {4.0, 5.0, 6.0}};
}

// Requires an ordinary accepted push in the current epoch.
void requireAccepted(
    const PushResult& result, const std::string& description) {
  require(result.status == PushStatus::kAccepted, description + " rejected");
  require(result.epoch_id == 0, description + " changed epoch");
  require(
      !result.reset_reason.has_value(),
      description + " reported a reset");
}

// Requires two optional seconds values to be exactly unchanged.
void requireSameOptional(
    const std::optional<double>& actual,
    const std::optional<double>& expected,
    const std::string& description) {
  require(
      actual.has_value() == expected.has_value(),
      description + " changed optional engagement");
  if (actual.has_value()) {
    require(*actual == *expected, description + " changed value");
  }
}

// Requires one optional grouped IMU, including its full payload, unchanged.
void requireSameGroupedImu(
    const std::optional<GroupedImuSample>& actual,
    const std::optional<GroupedImuSample>& expected,
    const std::string& description) {
  require(
      actual.has_value() == expected.has_value(),
      description + " changed optional engagement");
  if (!actual.has_value()) {
    return;
  }
  require(
      actual->sample.raw_timestamp_seconds ==
              expected->sample.raw_timestamp_seconds &&
          actual->sample.specific_force_g ==
              expected->sample.specific_force_g &&
          actual->sample.angular_velocity_rad_per_second ==
              expected->sample.angular_velocity_rad_per_second &&
          actual->corrected_timestamp_seconds ==
              expected->corrected_timestamp_seconds,
      description + " changed value or payload");
}

// Requires all accepted storage represented by the observer to be unchanged.
void requireAcceptedStateUnchanged(
    const SensorFrontendTestSnapshot& actual,
    const SensorFrontendTestSnapshot& expected,
    const std::string& description) {
  require(
      actual.queued_lidar_frames == expected.queued_lidar_frames &&
          actual.queued_lidar_source_points ==
              expected.queued_lidar_source_points &&
          actual.queued_imu_samples == expected.queued_imu_samples &&
          actual.has_pending_lidar == expected.has_pending_lidar &&
          actual.pending_source_points == expected.pending_source_points &&
          actual.pending_output_points == expected.pending_output_points &&
          actual.preprocessing_calls == expected.preprocessing_calls,
      description + " changed accepted queue or pending storage");
  requireSameOptional(
      actual.newest_lidar_raw_time_seconds,
      expected.newest_lidar_raw_time_seconds,
      description + " newest LiDAR time");
  requireSameOptional(
      actual.last_raw_lidar_time_seconds,
      expected.last_raw_lidar_time_seconds,
      description + " last raw LiDAR time");
  requireSameOptional(
      actual.last_raw_imu_time_seconds,
      expected.last_raw_imu_time_seconds,
      description + " last raw IMU time");
  requireSameOptional(
      actual.latest_corrected_imu_time_seconds,
      expected.latest_corrected_imu_time_seconds,
      description + " latest corrected IMU time");
  requireSameOptional(
      actual.auto_offset_seconds,
      expected.auto_offset_seconds,
      description + " automatic offset");
  requireSameGroupedImu(
      actual.oldest_imu, expected.oldest_imu,
      description + " oldest IMU");
  requireSameGroupedImu(
      actual.newest_imu, expected.newest_imu,
      description + " newest IMU");
}

// Requires one rejected push with no reset and the expected counters.
void requireRejected(
    const PushResult& result,
    std::uint64_t rejected_lidar_frames,
    std::uint64_t rejected_imu_samples,
    const std::string& description) {
  require(result.status == PushStatus::kRejected, description + " accepted");
  require(result.epoch_id == 0, description + " changed epoch");
  require(
      !result.reset_reason.has_value(),
      description + " reported a reset");
  require(
      result.counters.rejected_lidar_frames == rejected_lidar_frames &&
          result.counters.rejected_imu_samples == rejected_imu_samples,
      description + " reported the wrong rejection counters");
  require(
      result.counters.evicted_lidar_frames == 0,
      description + " changed the eviction counter");
}

// Verifies non-finite LiDAR source times reject before accepted mutation.
void verifyNonFiniteLidarRejection() {
  SensorFrontendConfig config = makeConfig();
  config.max_lidar_frames_including_pending = 1;
  SensorFrontend frontend(config);
  requireAccepted(frontend.pushLidar(makeFrame(1.0)), "seed LiDAR");
  requireAccepted(frontend.pushImu(makeImu(1.0)), "seed IMU");
  const SensorFrontendTestSnapshot baseline =
      SensorFrontendTestAccess::snapshot(frontend);

  const double nan = std::numeric_limits<double>::quiet_NaN();
  requireRejected(
      frontend.pushLidar(makeFrame(nan, 2.0F, 20, 1000000U)), 1, 0,
      "NaN LiDAR timestamp");
  requireAcceptedStateUnchanged(
      SensorFrontendTestAccess::snapshot(frontend), baseline,
      "NaN LiDAR timestamp rejection");

  requireRejected(
      frontend.pushLidar(
          makeFrame(
              std::numeric_limits<double>::infinity(),
              3.0F, 30, 2000000U)),
      2, 0, "positive-infinite LiDAR timestamp");
  requireAcceptedStateUnchanged(
      SensorFrontendTestAccess::snapshot(frontend), baseline,
      "positive-infinite LiDAR timestamp rejection");

  requireRejected(
      frontend.pushLidar(
          makeFrame(
              -std::numeric_limits<double>::infinity(),
              4.0F, 40, 3000000U)),
      3, 0, "negative-infinite LiDAR timestamp");
  requireAcceptedStateUnchanged(
      SensorFrontendTestAccess::snapshot(frontend), baseline,
      "negative-infinite LiDAR timestamp rejection");

  const FrontendState state = frontend.state();
  require(
      state.epoch_id == 0 &&
          state.counters.rejected_lidar_frames == 3 &&
          state.counters.rejected_imu_samples == 0,
      "public state lost cumulative LiDAR rejections");

  MeasurementResult ready = frontend.tryGetMeasurement();
  require(
      ready.status == MeasurementStatus::kReady &&
          ready.measurement.has_value() &&
          ready.measurement->lidar != nullptr &&
          ready.measurement->lidar->size() == 1,
      "LiDAR rejection changed the accepted frame's readiness");
  const pcl::PointXYZINormal& point =
      ready.measurement->lidar->front();
  require(
      point.x == 1.0F && point.y == 0.0F && point.z == 0.0F &&
          point.intensity == 10.0F && point.curvature == 0.0F,
      "LiDAR rejection changed the accepted raw point payload");
}

// Verifies non-finite IMU time/payload rejects before accepted mutation.
void verifyNonFiniteImuRejection() {
  SensorFrontendConfig config = makeConfig();
  config.max_imu_samples = 1;
  SensorFrontend frontend(config);
  requireAccepted(frontend.pushLidar(makeFrame(2.0)), "seed LiDAR");
  requireAccepted(frontend.pushImu(makeImu(2.0)), "seed IMU");
  const SensorFrontendTestSnapshot baseline =
      SensorFrontendTestAccess::snapshot(frontend);

  const double nan = std::numeric_limits<double>::quiet_NaN();
  const double infinity = std::numeric_limits<double>::infinity();
  requireRejected(
      frontend.pushImu(makeImu(nan)), 0, 1,
      "NaN raw IMU timestamp");
  requireAcceptedStateUnchanged(
      SensorFrontendTestAccess::snapshot(frontend), baseline,
      "NaN raw IMU timestamp rejection");

  ImuSample invalid_acceleration = makeImu(2.0);
  invalid_acceleration.specific_force_g[1] = infinity;
  requireRejected(
      frontend.pushImu(invalid_acceleration), 0, 2,
      "infinite IMU acceleration");
  requireAcceptedStateUnchanged(
      SensorFrontendTestAccess::snapshot(frontend), baseline,
      "infinite IMU acceleration rejection");

  ImuSample invalid_velocity = makeImu(2.0);
  invalid_velocity.angular_velocity_rad_per_second[2] = nan;
  requireRejected(
      frontend.pushImu(invalid_velocity), 0, 3,
      "NaN IMU angular velocity");
  requireAcceptedStateUnchanged(
      SensorFrontendTestAccess::snapshot(frontend), baseline,
      "NaN IMU angular velocity rejection");

  const FrontendState state = frontend.state();
  require(
      state.epoch_id == 0 &&
          state.counters.rejected_lidar_frames == 0 &&
          state.counters.rejected_imu_samples == 3,
      "public state lost cumulative IMU rejections");
}

// Verifies finite inputs that produce a non-finite corrected time are rejected.
void verifyCorrectedTimeOverflowRejection() {
  SensorFrontendConfig config = makeConfig();
  config.fixed_lidar_to_imu_offset_seconds =
      -std::numeric_limits<double>::max();
  SensorFrontend frontend(config);

  const PushResult result =
      frontend.pushImu(makeImu(std::numeric_limits<double>::max()));
  requireRejected(result, 0, 1, "overflowed fixed corrected time");
  const SensorFrontendTestSnapshot snapshot =
      SensorFrontendTestAccess::snapshot(frontend);
  require(
      snapshot.queued_imu_samples == 0 &&
          !snapshot.last_raw_imu_time_seconds.has_value() &&
          !snapshot.latest_corrected_imu_time_seconds.has_value(),
      "overflowed fixed corrected time changed IMU state");
}

// Verifies a non-finite prospective auto offset rejects the trigger atomically.
void verifyAutomaticOffsetOverflowRejection() {
  SensorFrontendConfig config = makeConfig();
  config.self_sync_enabled = true;
  SensorFrontend frontend(config);
  requireAccepted(
      frontend.pushImu(makeImu(-std::numeric_limits<double>::max())),
      "auto-overflow seed IMU");
  const SensorFrontendTestSnapshot baseline =
      SensorFrontendTestAccess::snapshot(frontend);

  const PushResult result = frontend.pushLidar(
      makeFrame(std::numeric_limits<double>::max()));
  requireRejected(result, 1, 0, "overflowed automatic offset");
  requireAcceptedStateUnchanged(
      SensorFrontendTestAccess::snapshot(frontend), baseline,
      "overflowed automatic offset rejection");
  require(
      !SensorFrontendTestAccess::snapshot(frontend)
           .auto_offset_seconds.has_value(),
      "overflowed automatic offset was established");
}

}  // namespace

// Runs each independent task-3.3 input validation scenario.
void runSensorFrontendValidationTests() {
  verifyNonFiniteLidarRejection();
  verifyNonFiniteImuRejection();
  verifyCorrectedTimeOverflowRejection();
  verifyAutomaticOffsetOverflowRejection();
}

}  // namespace test
}  // namespace core
}  // namespace fast_lio
