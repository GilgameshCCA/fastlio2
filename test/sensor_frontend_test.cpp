#include "fast_lio/core/sensor_frontend.hpp"
#include "sensor_frontend_capacity_test.hpp"
#include "sensor_frontend_epoch_test.hpp"
#include "sensor_frontend_fixture_test.hpp"
#include "sensor_frontend_grouping_test.hpp"
#include "sensor_frontend_long_run_test.hpp"
#include "sensor_frontend_reset_test.hpp"
#include "sensor_frontend_runtime_access_test.hpp"
#include "sensor_frontend_test_access.hpp"
#include "sensor_frontend_validation_test.hpp"

#include <cmath>
#include <cstdlib>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <string>
#include <type_traits>
#include <utility>

namespace {

using fast_lio::core::FrontendState;
using fast_lio::core::GroupedImuSample;
using fast_lio::core::ImuSample;
using fast_lio::core::MeasurementStatus;
using fast_lio::core::MeasurementResult;
using fast_lio::core::Mid360Frame;
using fast_lio::core::Mid360Point;
using fast_lio::core::PushResult;
using fast_lio::core::PushStatus;
using fast_lio::core::ResetReason;
using fast_lio::core::SensorFrontend;
using fast_lio::core::SensorFrontendConfig;
using fast_lio::core::SensorFrontendTestAccess;
using fast_lio::core::SensorFrontendTestSnapshot;
using fast_lio::core::kMaxRawImuIntervalSeconds;

// Stops the build-contract test with a precise diagnostic.
void require(bool condition, const std::string& message) {
  if (!condition) {
    throw std::runtime_error(message);
  }
}

// Requires two seconds-valued doubles to match within fixture precision.
void requireNear(
    double actual, double expected, const std::string& message) {
  require(std::abs(actual - expected) <= 1e-12, message);
}

// Returns one fully valid configuration while retaining frontend defaults.
SensorFrontendConfig makeValidConfig() {
  return SensorFrontendConfig{{false, 4, 0.01, 3}};
}

// Detects an accidental third state in the frontend measurement protocol.
template <typename Status, typename = void>
struct HasFaultEnumerator : std::false_type {};

// Specializes when a public kFault enumerator is available.
template <typename Status>
struct HasFaultEnumerator<
    Status,
    std::void_t<decltype(Status::kFault)>> : std::true_type {};

// Returns one finite source-clock IMU value with recognizable payload fields.
ImuSample makeImu(double raw_timestamp_seconds) {
  return ImuSample{
      raw_timestamp_seconds, {1.0, 2.0, 3.0}, {4.0, 5.0, 6.0}};
}

// Returns one valid raw frame whose output is deterministic under filtering.
Mid360Frame makeFrame(double timestamp_seconds) {
  Mid360Frame frame{timestamp_seconds, {}};
  frame.points.push_back(Mid360Point{99, 99, 99, 0, 0, 0, 0});
  frame.points.push_back(Mid360Point{1, 0, 0, 10, 0, 0, 1000000});
  frame.points.push_back(Mid360Point{2, 0, 0, 20, 0, 0, 2000000});
  frame.points.push_back(Mid360Point{3, 0, 0, 30, 0, 0, 3000000});
  return frame;
}

// Requires a successful push without an epoch transition.
void requireAccepted(
    const PushResult& result, std::uint64_t expected_epoch,
    const std::string& description) {
  require(result.status == PushStatus::kAccepted, description + " rejected");
  require(result.epoch_id == expected_epoch, description + " changed epoch");
  require(
      !result.reset_reason.has_value(),
      description + " reported an unexpected reset");
}

// Verifies the integrity of every fixed sensor-frontend fixture.
void verifyFixtureHashes() {
  const std::string command =
      std::string(FAST_LIO_SHA256SUM_EXECUTABLE) +
      " --check SHA256SUMS";
  require(
      std::system(command.c_str()) == 0,
      "sensor frontend fixture SHA-256 check failed");
}

// Verifies that construction rejects one invalid configuration.
void requireInvalidConfig(
    SensorFrontendConfig config,
    const std::string& description) {
  try {
    SensorFrontend frontend(std::move(config));
  } catch (const std::invalid_argument&) {
    return;
  }
  throw std::runtime_error("configuration was accepted: " + description);
}

// Verifies the public signatures and exclusive object ownership.
void verifyPublicContract() {
  static_assert(std::is_same_v<
      decltype(&SensorFrontend::pushLidar),
      PushResult (SensorFrontend::*)(Mid360Frame&&)>);
  static_assert(std::is_same_v<
      decltype(&SensorFrontend::pushImu),
      PushResult (SensorFrontend::*)(ImuSample)>);
  static_assert(std::is_same_v<
      decltype(&SensorFrontend::tryGetMeasurement),
      MeasurementResult (SensorFrontend::*)()>);
  static_assert(std::is_same_v<
      decltype(&SensorFrontend::state),
      FrontendState (SensorFrontend::*)() const noexcept>);
  static_assert(!std::is_copy_constructible_v<SensorFrontend>);
  static_assert(!std::is_copy_assignable_v<SensorFrontend>);
  static_assert(!HasFaultEnumerator<MeasurementStatus>::value);
}

// Verifies the confirmed time and capacity defaults.
void verifyDefaultPolicy() {
  static_assert(kMaxRawImuIntervalSeconds == 0.020001);
  const SensorFrontendConfig config = makeValidConfig();
  require(!config.self_sync_enabled, "self synchronization must default off");
  require(
      config.fixed_lidar_to_imu_offset_seconds == 0.0,
      "fixed time offset default changed");
  require(
      config.max_lidar_frames_including_pending == 20,
      "LiDAR frame capacity default changed");
  require(
      config.max_points_per_frame == 80000,
      "per-frame point capacity default changed");
  require(
      config.max_points_including_pending == 400000,
      "total point capacity default changed");
  require(
      config.max_imu_samples == 1000,
      "IMU capacity default changed");
}

// Verifies construction, destruction, and every confirmed invalid input.
void verifyConstructionContract() {
  SensorFrontend valid(makeValidConfig());

  SensorFrontendConfig invalid_preprocessing = makeValidConfig();
  invalid_preprocessing.preprocessing.scan_lines = 0;
  requireInvalidConfig(
      std::move(invalid_preprocessing), "invalid preprocessing");

  SensorFrontendConfig invalid_offset = makeValidConfig();
  invalid_offset.fixed_lidar_to_imu_offset_seconds =
      std::numeric_limits<double>::infinity();
  requireInvalidConfig(std::move(invalid_offset), "non-finite offset");

  SensorFrontendConfig invalid_capacity = makeValidConfig();
  invalid_capacity.max_lidar_frames_including_pending = 0;
  requireInvalidConfig(std::move(invalid_capacity), "zero LiDAR frames");

  invalid_capacity = makeValidConfig();
  invalid_capacity.max_points_per_frame = 0;
  requireInvalidConfig(std::move(invalid_capacity), "zero frame points");

  invalid_capacity = makeValidConfig();
  invalid_capacity.max_points_including_pending = 0;
  requireInvalidConfig(std::move(invalid_capacity), "zero total points");

  invalid_capacity = makeValidConfig();
  invalid_capacity.max_imu_samples = 0;
  requireInvalidConfig(std::move(invalid_capacity), "zero IMU samples");
}

// Verifies raw LiDAR ownership and exactly-once delayed preprocessing.
void verifyDelayedPreprocessing() {
  SensorFrontendConfig config = makeValidConfig();
  config.preprocessing.point_filter_num = 1;
  SensorFrontend frontend(config);

  Mid360Frame frame = makeFrame(10.0);
  requireAccepted(frontend.pushLidar(std::move(frame)), 0, "LiDAR push");
  require(frame.points.empty(), "pushLidar did not move the raw frame");

  SensorFrontendTestSnapshot snapshot =
      SensorFrontendTestAccess::snapshot(frontend);
  require(snapshot.queued_lidar_frames == 1, "raw LiDAR was not queued");
  require(
      snapshot.queued_lidar_source_points == 4,
      "queued raw point count changed");
  require(!snapshot.has_pending_lidar, "pushLidar preprocessed the frame");
  require(snapshot.preprocessing_calls == 0, "pushLidar called preprocessing");

  MeasurementResult first = frontend.tryGetMeasurement();
  require(
      first.status == MeasurementStatus::kNotReady &&
          !first.measurement.has_value() &&
          !first.preprocessing_duration_seconds.has_value(),
      "promotion without IMU reported a measurement");
  snapshot = SensorFrontendTestAccess::snapshot(frontend);
  require(snapshot.queued_lidar_frames == 0, "promoted raw frame stayed queued");
  require(
      snapshot.queued_lidar_source_points == 0,
      "promoted raw point storage was retained");
  require(snapshot.has_pending_lidar, "preprocessed frame is not pending");
  require(
      snapshot.pending_source_points == 4,
      "pending source-point count was not retained");
  require(
      snapshot.pending_output_points == 3,
      "pending preprocessed output changed");
  require(snapshot.preprocessing_calls == 1, "frame was not preprocessed once");

  MeasurementResult retry = frontend.tryGetMeasurement();
  require(
      retry.status == MeasurementStatus::kNotReady &&
          !retry.measurement.has_value() &&
          !retry.preprocessing_duration_seconds.has_value(),
      "pending retry without IMU reported a measurement");
  snapshot = SensorFrontendTestAccess::snapshot(frontend);
  require(
      snapshot.preprocessing_calls == 1,
      "not-ready retry preprocessed the same frame again");
}

// Verifies the narrow legacy >10 s warning without duplicating ROS state.
void verifyUnsynchronizedTimeWarning() {
  SensorFrontend queued_frontend(makeValidConfig());
  requireAccepted(
      queued_frontend.pushImu(makeImu(0.0)), 0, "warning queued IMU");
  require(
      !queued_frontend.pushLidar(makeFrame(1.0))
           .sensor_time_difference_warning.has_value(),
      "first LiDAR produced a warning without an earlier LiDAR");
  require(
      !queued_frontend.pushLidar(makeFrame(10.0))
           .sensor_time_difference_warning.has_value(),
      "exact ten-second difference produced a warning");
  const PushResult queued_warning =
      queued_frontend.pushLidar(makeFrame(10.000000001));
  require(
      queued_warning.sensor_time_difference_warning.has_value(),
      "greater-than-ten-second queued LiDAR warning was missing");
  requireNear(
      queued_warning.sensor_time_difference_warning
          ->lidar_raw_time_seconds,
      10.000000001,
      "warning LiDAR time changed");
  requireNear(
      queued_warning.sensor_time_difference_warning
          ->latest_corrected_imu_time_seconds,
      0.0,
      "warning corrected IMU time changed");

  SensorFrontend pending_frontend(makeValidConfig());
  requireAccepted(
      pending_frontend.pushImu(makeImu(0.0)), 0, "warning pending IMU");
  requireAccepted(
      pending_frontend.pushLidar(makeFrame(1.0)), 0,
      "warning pending LiDAR");
  require(
      pending_frontend.tryGetMeasurement().status ==
          MeasurementStatus::kNotReady,
      "warning LiDAR did not become pending");
  require(
      pending_frontend.pushLidar(makeFrame(10.000000001))
          .sensor_time_difference_warning.has_value(),
      "pending LiDAR was not counted by the warning");

  SensorFrontendConfig self_sync_config = makeValidConfig();
  self_sync_config.self_sync_enabled = true;
  SensorFrontend self_sync_frontend(self_sync_config);
  requireAccepted(
      self_sync_frontend.pushImu(makeImu(0.0)), 0,
      "warning self-sync IMU");
  requireAccepted(
      self_sync_frontend.pushLidar(makeFrame(1.0)), 0,
      "warning self-sync first LiDAR");
  const PushResult self_sync_transition =
      self_sync_frontend.pushLidar(makeFrame(10.000000001));
  require(
      self_sync_transition.reset_reason ==
          ResetReason::kSelfSyncEstablished &&
          !self_sync_transition.sensor_time_difference_warning.has_value(),
      "self-sync transition also produced the disabled-mode warning");

  SensorFrontend rollback_frontend(makeValidConfig());
  requireAccepted(
      rollback_frontend.pushImu(makeImu(0.0)), 0,
      "warning rollback IMU");
  requireAccepted(
      rollback_frontend.pushLidar(makeFrame(20.0)), 0,
      "warning rollback first LiDAR");
  const PushResult rollback =
      rollback_frontend.pushLidar(makeFrame(15.0));
  require(
      rollback.reset_reason == ResetReason::kLidarRawTimeRollback &&
          !rollback.sensor_time_difference_warning.has_value(),
      "warning took priority over LiDAR rollback");
}

// Verifies fixed-offset correction without changing the raw IMU payload.
void verifyFixedOffsetTime() {
  SensorFrontendConfig config = makeValidConfig();
  config.fixed_lidar_to_imu_offset_seconds = 0.005;
  SensorFrontend frontend(config);

  requireAccepted(frontend.pushImu(makeImu(20.01)), 0, "fixed-mode IMU");
  const SensorFrontendTestSnapshot snapshot =
      SensorFrontendTestAccess::snapshot(frontend);
  require(snapshot.newest_imu.has_value(), "fixed-mode IMU was not queued");
  const GroupedImuSample& grouped = *snapshot.newest_imu;
  requireNear(
      grouped.sample.raw_timestamp_seconds, 20.01,
      "fixed mode rewrote the raw IMU timestamp");
  requireNear(
      grouped.corrected_timestamp_seconds, 20.005,
      "fixed-mode corrected timestamp changed");
  require(
      grouped.sample.specific_force_g[2] == 3.0 &&
          grouped.sample.angular_velocity_rad_per_second[2] == 6.0,
      "fixed mode changed the IMU payload");
  require(
      !snapshot.auto_offset_seconds.has_value(),
      "fixed mode established an automatic offset");
  requireAccepted(
      frontend.pushLidar(makeFrame(200.0)), 0,
      "self-sync-disabled LiDAR");
  require(
      !SensorFrontendTestAccess::snapshot(frontend)
           .auto_offset_seconds.has_value(),
      "self-sync-disabled mode established an automatic offset");
  requireAccepted(
      frontend.pushImu(makeImu(20.02)), 0,
      "self-sync-disabled follow-up IMU");
  const SensorFrontendTestSnapshot follow_up =
      SensorFrontendTestAccess::snapshot(frontend);
  require(follow_up.newest_imu.has_value(), "fixed follow-up IMU was lost");
  requireNear(
      follow_up.newest_imu->corrected_timestamp_seconds, 20.015,
      "fixed mode changed correction after a large LiDAR time difference");
}

// Verifies the strict self-sync threshold, atomic F, and auto-time formula.
void verifyPositiveSelfSynchronization() {
  SensorFrontendConfig config = makeValidConfig();
  config.self_sync_enabled = true;
  config.fixed_lidar_to_imu_offset_seconds = 0.25;
  config.preprocessing.point_filter_num = 1;
  SensorFrontend frontend(config);

  requireAccepted(frontend.pushImu(makeImu(100.25)), 0, "pre-sync IMU");
  SensorFrontendTestSnapshot snapshot =
      SensorFrontendTestAccess::snapshot(frontend);
  require(snapshot.newest_imu.has_value(), "pre-sync IMU was not queued");
  requireNear(
      snapshot.newest_imu->corrected_timestamp_seconds, 100.0,
      "enabled pre-sync mode did not use the fixed offset");
  requireAccepted(
      frontend.pushLidar(makeFrame(101.0)), 0,
      "exact-one-second LiDAR");
  frontend.tryGetMeasurement();
  requireAccepted(
      frontend.pushLidar(makeFrame(101.0)), 0,
      "queued exact-one-second LiDAR");

  const double trigger_time = 101.000000001;
  const PushResult transition =
      frontend.pushLidar(makeFrame(trigger_time));
  require(
      transition.status == PushStatus::kAccepted &&
          transition.epoch_id == 1 &&
          transition.reset_reason == ResetReason::kSelfSyncEstablished,
      "greater-than-one-second LiDAR did not establish self-sync once");

  snapshot = SensorFrontendTestAccess::snapshot(frontend);
  require(
      snapshot.queued_lidar_frames == 1 && !snapshot.has_pending_lidar,
      "self-sync F did not retain only the trigger LiDAR");
  require(
      snapshot.queued_imu_samples == 0,
      "self-sync F retained old corrected IMU values");
  require(
      snapshot.preprocessing_calls == 1,
      "self-sync F changed the test preprocessing history");
  require(
      !snapshot.last_raw_imu_time_seconds.has_value() &&
          !snapshot.latest_corrected_imu_time_seconds.has_value(),
      "self-sync F retained old IMU time history");
  require(
      snapshot.auto_offset_seconds.has_value(),
      "self-sync F did not retain the automatic offset");
  requireNear(
      *snapshot.auto_offset_seconds, 1.100000001,
      "self-sync auto offset formula changed");
  require(
      snapshot.newest_lidar_raw_time_seconds.has_value(),
      "self-sync trigger LiDAR is missing");
  requireNear(
      *snapshot.newest_lidar_raw_time_seconds, trigger_time,
      "self-sync trigger LiDAR was not the new-epoch first frame");
  const FrontendState state = frontend.state();
  require(
      state.epoch_id == 1 &&
          state.counters.evicted_lidar_frames == 0 &&
          state.counters.rejected_lidar_frames == 0 &&
          state.counters.rejected_imu_samples == 0,
      "self-sync F did not preserve the public state contract");

  requireAccepted(frontend.pushImu(makeImu(100.01)), 1, "post-sync IMU");
  snapshot = SensorFrontendTestAccess::snapshot(frontend);
  require(snapshot.newest_imu.has_value(), "post-sync IMU was not queued");
  requireNear(
      snapshot.newest_imu->sample.raw_timestamp_seconds, 100.01,
      "automatic mode rewrote the raw IMU timestamp");
  requireNear(
      snapshot.newest_imu->corrected_timestamp_seconds, 101.110000001,
      "automatic offset did not replace the fixed offset");

  requireAccepted(
      frontend.pushLidar(makeFrame(1000.0)), 1,
      "post-establishment LiDAR");
}

// Verifies that a negative automatic offset is retained and applied directly.
void verifyNegativeSelfSynchronization() {
  SensorFrontendConfig config = makeValidConfig();
  config.self_sync_enabled = true;
  config.fixed_lidar_to_imu_offset_seconds = 0.25;
  SensorFrontend frontend(config);

  requireAccepted(frontend.pushImu(makeImu(200.25)), 0, "negative pre-sync IMU");
  const PushResult transition = frontend.pushLidar(makeFrame(190.0));
  require(
      transition.status == PushStatus::kAccepted &&
          transition.reset_reason == ResetReason::kSelfSyncEstablished &&
          transition.epoch_id == 1,
      "negative automatic offset did not establish self-sync");

  SensorFrontendTestSnapshot snapshot =
      SensorFrontendTestAccess::snapshot(frontend);
  require(
      snapshot.auto_offset_seconds.has_value(),
      "negative automatic offset was not retained");
  requireNear(
      *snapshot.auto_offset_seconds, -9.9,
      "negative automatic offset formula changed");
  requireAccepted(frontend.pushImu(makeImu(200.01)), 1, "negative post-sync IMU");
  snapshot = SensorFrontendTestAccess::snapshot(frontend);
  require(snapshot.newest_imu.has_value(), "negative post-sync IMU was lost");
  requireNear(
      snapshot.newest_imu->corrected_timestamp_seconds, 190.11,
      "negative automatic offset was not applied");
}

}  // namespace

// Runs the frontend build, time-state, grouping, and fixture contracts.
int main() {
  try {
    verifyPublicContract();
    verifyFixtureHashes();
    verifyDefaultPolicy();
    verifyConstructionContract();
    verifyDelayedPreprocessing();
    verifyUnsynchronizedTimeWarning();
    verifyFixedOffsetTime();
    verifyPositiveSelfSynchronization();
    verifyNegativeSelfSynchronization();
    fast_lio::core::test::runSensorFrontendGroupingTests();
    fast_lio::core::test::runSensorFrontendFixtureTests();
    fast_lio::core::test::runSensorFrontendValidationTests();
    fast_lio::core::test::runSensorFrontendCapacityTests();
    fast_lio::core::test::runSensorFrontendEpochTests();
    fast_lio::core::test::runSensorFrontendResetTests();
    fast_lio::core::test::runSensorFrontendLongRunTests();
    verifySensorFrontendRuntimeAccessContract();
    std::cout << "sensor frontend task-3.4 contract passed\n";
    return 0;
  } catch (const std::exception& error) {
    std::cerr << "sensor frontend task-3.4 contract failed: "
              << error.what() << '\n';
    return 1;
  }
}
