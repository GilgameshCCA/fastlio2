#include "sensor_frontend_grouping_test.hpp"

#include "fast_lio/core/sensor_frontend.hpp"
#include "sensor_frontend_test_access.hpp"

#include <cmath>
#include <cstdint>
#include <initializer_list>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace fast_lio {
namespace core {
namespace test {
namespace {

// Stops one grouping check with a precise diagnostic.
void require(bool condition, const std::string& message) {
  if (!condition) {
    throw std::runtime_error(message);
  }
}

// Requires two seconds-valued doubles to match fixture precision.
void requireNear(
    double actual, double expected, const std::string& message) {
  require(std::abs(actual - expected) <= 1e-12, message);
}

// Returns a valid frontend config with every source point retained.
SensorFrontendConfig makeConfig(
    bool self_sync_enabled = false,
    double fixed_offset_seconds = 0.0) {
  SensorFrontendConfig config{{false, 4, 0.01, 1}};
  config.self_sync_enabled = self_sync_enabled;
  config.fixed_lidar_to_imu_offset_seconds = fixed_offset_seconds;
  return config;
}

// Returns a valid raw frame whose selected points have the requested offsets.
Mid360Frame makeTimedFrame(
    double timestamp_seconds,
    std::initializer_list<std::uint32_t> offsets_milliseconds,
    std::uint8_t marker = 10) {
  Mid360Frame frame{timestamp_seconds, {}};
  frame.points.push_back(Mid360Point{99, 99, 99, 0, 0, 0, 0});
  std::uint32_t index = 0;
  for (const std::uint32_t offset : offsets_milliseconds) {
    frame.points.push_back(Mid360Point{
        static_cast<float>(index + 1), 0, 0,
        static_cast<std::uint8_t>(marker + index), 0, 0,
        offset * 1000000U});
    ++index;
  }
  return frame;
}

// Returns one recognizable raw IMU value for order/ownership assertions.
ImuSample makeImu(double raw_timestamp_seconds, double identity) {
  return ImuSample{
      raw_timestamp_seconds, {identity, 2.0, 3.0}, {4.0, 5.0, 6.0}};
}

// Requires a successful push in the expected frontend epoch.
void requireAccepted(
    const PushResult& result,
    std::uint64_t expected_epoch,
    const std::string& description) {
  require(result.status == PushStatus::kAccepted, description + " rejected");
  require(result.epoch_id == expected_epoch, description + " changed epoch");
  require(
      !result.reset_reason.has_value(),
      description + " reported an unexpected reset");
}

// Moves one ready measurement out of the public acquisition result.
MeasurementGroup takeReady(
    SensorFrontend& frontend, const std::string& description) {
  MeasurementResult result = frontend.tryGetMeasurement();
  require(
      result.status == MeasurementStatus::kReady,
      description + " was not ready");
  require(result.measurement.has_value(), description + " has no group");
  require(
      result.measurement->lidar != nullptr,
      description + " has no exclusive cloud");
  require(
      result.preprocessing_duration_seconds.has_value() &&
          std::isfinite(*result.preprocessing_duration_seconds) &&
          *result.preprocessing_duration_seconds >= 0.0,
      description + " has no valid preprocessing duration");
  return std::move(*result.measurement);
}

// Requires a not-ready result with no stale measurement storage.
void requireNotReady(
    SensorFrontend& frontend, const std::string& description) {
  MeasurementResult result = frontend.tryGetMeasurement();
  require(
      result.status == MeasurementStatus::kNotReady,
      description + " did not remain not-ready");
  require(
      !result.measurement.has_value(),
      description + " exposed stale measurement storage");
}

// Pushes one frame and IMU cutoff, then checks the resulting scan interval.
MeasurementGroup runReadyFrame(
    SensorFrontend& frontend,
    Mid360Frame frame,
    const std::vector<ImuSample>& imu_samples,
    double expected_begin,
    double expected_end,
    std::size_t expected_point_count,
    const std::string& description) {
  requireAccepted(
      frontend.pushLidar(std::move(frame)), 0, description + " LiDAR");
  for (const ImuSample& imu : imu_samples) {
    requireAccepted(frontend.pushImu(imu), 0, description + " IMU");
  }
  MeasurementGroup group = takeReady(frontend, description);
  require(group.epoch_id == 0, description + " group epoch changed");
  requireNear(
      group.lidar_begin_time_seconds, expected_begin,
      description + " begin time changed");
  requireNear(
      group.lidar_end_time_seconds, expected_end,
      description + " end time changed");
  require(
      group.lidar->size() == expected_point_count,
      description + " point count changed");
  return group;
}

// Locks the three legacy scan-end branches and cumulative mean update.
void verifyScanEndBranches() {
  SensorFrontend frontend(makeConfig());

  runReadyFrame(
      frontend, makeTimedFrame(10.0, {1, 20}),
      {makeImu(10.02, 1)}, 10.0, 10.02, 2,
      "measured scan");
  runReadyFrame(
      frontend, makeTimedFrame(10.02, {5}),
      {makeImu(10.04, 2)}, 10.02, 10.04, 1,
      "single-point mean fallback");
  runReadyFrame(
      frontend, makeTimedFrame(10.04, {1, 5}),
      {makeImu(10.06, 3)}, 10.04, 10.06, 2,
      "short-scan mean fallback");
  runReadyFrame(
      frontend, makeTimedFrame(10.06, {1, 40}),
      {makeImu(10.08, 4), makeImu(10.10, 5)},
      10.06, 10.10, 2, "mean update scan");
  runReadyFrame(
      frontend, makeTimedFrame(10.10, {5}),
      {makeImu(10.12, 6), makeImu(10.13, 7)},
      10.10, 10.13, 1, "updated-mean fallback");
  runReadyFrame(
      frontend, makeTimedFrame(10.13, {}),
      {makeImu(10.15, 8), makeImu(10.16, 9)},
      10.13, 10.16, 0, "empty-cloud mean fallback");

  SensorFrontend half_mean_frontend(makeConfig());
  runReadyFrame(
      half_mean_frontend, makeTimedFrame(12.0, {1, 20}),
      {makeImu(12.02, 10)}, 12.0, 12.02, 2,
      "half-mean baseline");
  runReadyFrame(
      half_mean_frontend, makeTimedFrame(12.02, {1, 10}),
      {makeImu(12.03, 11)}, 12.02, 12.03, 2,
      "exact half-mean measured scan");
  runReadyFrame(
      half_mean_frontend, makeTimedFrame(12.03, {5}),
      {makeImu(12.045, 12)}, 12.03, 12.045, 1,
      "exact half-mean average update");
}

// Verifies not-ready retains pending/early IMU and ready leaves future IMU.
void verifyNotReadyAndFutureRetention() {
  SensorFrontend frontend(makeConfig());
  requireAccepted(
      frontend.pushLidar(makeTimedFrame(30.0, {1, 20})), 0,
      "not-ready LiDAR");
  requireAccepted(
      frontend.pushImu(makeImu(30.01, 1)), 0,
      "not-ready early IMU");

  requireNotReady(frontend, "early cutoff");
  SensorFrontendTestSnapshot snapshot =
      SensorFrontendTestAccess::snapshot(frontend);
  require(snapshot.has_pending_lidar, "not-ready consumed pending LiDAR");
  require(
      snapshot.queued_imu_samples == 1,
      "not-ready consumed the early IMU");
  require(
      snapshot.preprocessing_calls == 1,
      "not-ready preprocessing count changed");

  requireNotReady(frontend, "unchanged retry");
  snapshot = SensorFrontendTestAccess::snapshot(frontend);
  require(
      snapshot.queued_imu_samples == 1 &&
          snapshot.preprocessing_calls == 1,
      "unchanged retry consumed or reprocessed input");

  requireAccepted(
      frontend.pushImu(makeImu(30.020001, 2)), 0,
      "future cutoff IMU");
  MeasurementGroup group = takeReady(frontend, "future retention");
  require(group.imu_samples.size() == 1, "future IMU entered current group");
  require(
      group.imu_samples[0].sample.linear_acceleration[0] == 1,
      "early IMU identity changed");

  snapshot = SensorFrontendTestAccess::snapshot(frontend);
  require(!snapshot.has_pending_lidar, "ready retained pending LiDAR");
  require(snapshot.queued_imu_samples == 1, "ready lost future IMU");
  require(
      snapshot.newest_imu.has_value() &&
          snapshot.newest_imu->sample.linear_acceleration[0] == 2,
      "wrong IMU remained for the next group");
}

// Verifies an exact-end IMU belongs to the current group in both contexts.
void verifyEqualEndOwnership() {
  SensorFrontend exact_frontend(makeConfig());
  requireAccepted(
      exact_frontend.pushLidar(makeTimedFrame(31.0, {1, 20})), 0,
      "exact-only LiDAR");
  requireAccepted(
      exact_frontend.pushImu(makeImu(31.02, 10)), 0,
      "exact-only IMU");
  MeasurementGroup exact = takeReady(exact_frontend, "exact-only group");
  require(exact.imu_samples.size() == 1, "queue-front equal IMU was omitted");
  requireNear(
      exact.imu_samples[0].corrected_timestamp_seconds, 31.02,
      "queue-front equal IMU time changed");
  requireAccepted(
      exact_frontend.pushLidar(makeTimedFrame(31.0, {1, 20})), 0,
      "empty-queue LiDAR");
  requireNotReady(
      exact_frontend,
      "historical latest IMU without a queued value");
  const SensorFrontendTestSnapshot empty_queue_snapshot =
      SensorFrontendTestAccess::snapshot(exact_frontend);
  require(
      empty_queue_snapshot.has_pending_lidar &&
          empty_queue_snapshot.queued_imu_samples == 0,
      "historical latest IMU produced or consumed a group");

  SensorFrontend earlier_frontend(makeConfig());
  requireAccepted(
      earlier_frontend.pushLidar(makeTimedFrame(32.0, {1, 20})), 0,
      "earlier-plus-equal LiDAR");
  requireAccepted(
      earlier_frontend.pushImu(makeImu(32.01, 11)), 0,
      "earlier IMU");
  requireAccepted(
      earlier_frontend.pushImu(makeImu(32.02, 12)), 0,
      "equal IMU");
  MeasurementGroup earlier =
      takeReady(earlier_frontend, "earlier-plus-equal group");
  require(
      earlier.imu_samples.size() == 2,
      "earlier-plus-equal group did not contain both IMUs");
  require(
      earlier.imu_samples[0].sample.linear_acceleration[0] == 11 &&
          earlier.imu_samples[1].sample.linear_acceleration[0] == 12,
      "equal-end grouping changed IMU order");
}

// Verifies a future-only cutoff can transfer an empty group after epoch reset.
void verifyFutureOnlyGroupAndScanHistoryReset() {
  SensorFrontend frontend(makeConfig(true));
  requireAccepted(
      frontend.pushLidar(makeTimedFrame(40.0, {1, 40})), 0,
      "pre-reset measured LiDAR");
  requireAccepted(
      frontend.pushImu(makeImu(40.04, 1)), 0,
      "pre-reset cutoff IMU");
  MeasurementGroup before_reset =
      takeReady(frontend, "pre-reset measured group");
  requireNear(
      before_reset.lidar_end_time_seconds, 40.04,
      "pre-reset measured end changed");

  const PushResult transition =
      frontend.pushLidar(makeTimedFrame(50.0, {5}));
  require(
      transition.status == PushStatus::kAccepted &&
          transition.epoch_id == 1 &&
          transition.reset_reason == ResetReason::kSelfSyncEstablished,
      "scan-history reset did not establish self-sync");
  requireAccepted(
      frontend.pushImu(makeImu(40.04, 2)), 1,
      "future-only new-epoch IMU");

  MeasurementGroup after_reset =
      takeReady(frontend, "future-only new-epoch group");
  require(after_reset.epoch_id == 1, "future-only group epoch changed");
  requireNear(
      after_reset.lidar_begin_time_seconds, 50.0,
      "future-only group begin changed");
  requireNear(
      after_reset.lidar_end_time_seconds, 50.0,
      "self-sync did not clear the scan-duration mean");
  require(
      after_reset.imu_samples.empty(),
      "future-only IMU incorrectly entered the current group");

  const SensorFrontendTestSnapshot snapshot =
      SensorFrontendTestAccess::snapshot(frontend);
  require(
      !snapshot.has_pending_lidar && snapshot.queued_imu_samples == 1,
      "future-only ready group lost its retained IMU");
}

// Verifies two already-queued LiDAR frames leave in order, one per attempt.
void verifyQueuedLidarSingleConsumption() {
  SensorFrontend frontend(makeConfig());
  const double first_end = 70.0 + 0.02;
  const double second_end = 70.02 + 0.02;
  requireAccepted(
      frontend.pushLidar(makeTimedFrame(70.0, {1, 20}, 60)), 0,
      "queued first LiDAR");
  requireAccepted(
      frontend.pushLidar(makeTimedFrame(70.02, {1, 20}, 80)), 0,
      "queued second LiDAR");
  requireAccepted(frontend.pushImu(makeImu(70.01, 1)), 0, "queued IMU one");
  requireAccepted(frontend.pushImu(makeImu(first_end, 2)), 0, "queued IMU two");
  requireAccepted(frontend.pushImu(makeImu(70.03, 3)), 0, "queued IMU three");
  requireAccepted(frontend.pushImu(makeImu(second_end, 4)), 0, "queued IMU four");

  MeasurementGroup first = takeReady(frontend, "queued first group");
  require(
      first.lidar->front().intensity == 60 &&
          first.imu_samples.size() == 2,
      "first queued group changed or consumed the next frame");
  SensorFrontendTestSnapshot snapshot =
      SensorFrontendTestAccess::snapshot(frontend);
  require(
      snapshot.queued_lidar_frames == 1 &&
          !snapshot.has_pending_lidar &&
          snapshot.queued_imu_samples == 2,
      "first attempt did not consume exactly one queued frame");

  MeasurementGroup second = takeReady(frontend, "queued second group");
  require(
      second.lidar->front().intensity == 80 &&
          second.imu_samples.size() == 2,
      "second queued group was duplicated or omitted");
  require(
      first.lidar.get() != second.lidar.get(),
      "queued groups shared exclusive cloud storage");
  requireNotReady(frontend, "exhausted queued groups");
  snapshot = SensorFrontendTestAccess::snapshot(frontend);
  require(
      snapshot.queued_lidar_frames == 0 &&
          !snapshot.has_pending_lidar &&
          snapshot.queued_imu_samples == 0,
      "queued grouping left duplicated input");
}

// Locks the first two fixed-offset legacy groups without duplication.
void verifyFixedOffsetGoldenGroups() {
  SensorFrontend frontend(makeConfig(false, 0.005));
  requireAccepted(
      frontend.pushLidar(makeTimedFrame(20.0, {2, 7, 13, 20}, 20)), 0,
      "fixed frame zero");
  requireAccepted(frontend.pushImu(makeImu(20.01, 0)), 0, "fixed IMU zero");
  requireAccepted(frontend.pushImu(makeImu(20.02, 1)), 0, "fixed IMU one");
  requireAccepted(frontend.pushImu(makeImu(20.03, 2)), 0, "fixed IMU two");
  MeasurementGroup first = takeReady(frontend, "fixed group zero");
  require(first.imu_samples.size() == 2, "fixed first IMU count changed");
  requireNear(
      first.imu_samples[0].corrected_timestamp_seconds, 20.005,
      "fixed first corrected time changed");
  requireNear(
      first.imu_samples[1].corrected_timestamp_seconds, 20.015,
      "fixed second corrected time changed");
  const auto* const first_cloud = first.lidar.get();

  requireAccepted(
      frontend.pushLidar(
          makeTimedFrame(20.02, {2, 7, 13, 20}, 40)),
      0, "fixed frame one");
  requireAccepted(frontend.pushImu(makeImu(20.04, 3)), 0, "fixed IMU three");
  requireAccepted(frontend.pushImu(makeImu(20.05, 4)), 0, "fixed IMU four");
  MeasurementGroup second = takeReady(frontend, "fixed group one");
  require(second.imu_samples.size() == 2, "fixed second IMU count changed");
  require(
      second.imu_samples[0].sample.linear_acceleration[0] == 2 &&
          second.imu_samples[1].sample.linear_acceleration[0] == 3,
      "fixed groups duplicated or omitted an IMU");
  requireNear(
      second.imu_samples[0].corrected_timestamp_seconds, 20.025,
      "retained future IMU time changed");
  requireNear(
      second.imu_samples[1].corrected_timestamp_seconds, 20.035,
      "second-frame IMU time changed");
  require(
      second.lidar.get() != first_cloud,
      "ready groups shared exclusive cloud storage");
  require(
      first.lidar->front().intensity == 20 &&
          second.lidar->front().intensity == 40,
      "ready groups duplicated or replaced a LiDAR frame");

  const SensorFrontendTestSnapshot snapshot =
      SensorFrontendTestAccess::snapshot(frontend);
  require(snapshot.queued_imu_samples == 1, "fixed groups lost future IMU");
  require(
      snapshot.newest_imu.has_value() &&
          snapshot.newest_imu->sample.linear_acceleration[0] == 4,
      "fixed groups retained the wrong future IMU");
}

// Verifies grouping uses the established automatic corrected-time domain.
void verifyAutomaticOffsetGoldenGroup() {
  SensorFrontend frontend(makeConfig(true, 0.25));
  requireAccepted(
      frontend.pushImu(makeImu(100.25, 0)), 0,
      "automatic pre-sync IMU");
  const PushResult transition =
      frontend.pushLidar(makeTimedFrame(105.0, {1, 20}));
  require(
      transition.status == PushStatus::kAccepted &&
          transition.epoch_id == 1 &&
          transition.reset_reason == ResetReason::kSelfSyncEstablished,
      "automatic group did not establish self-sync");
  requireAccepted(
      frontend.pushImu(makeImu(99.91, 1)), 1,
      "automatic IMU one");
  requireAccepted(
      frontend.pushImu(makeImu(99.92, 2)), 1,
      "automatic IMU two");

  MeasurementGroup group = takeReady(frontend, "automatic group");
  require(group.epoch_id == 1, "automatic group epoch changed");
  require(group.imu_samples.size() == 2, "automatic group IMU count changed");
  requireNear(
      group.imu_samples[0].corrected_timestamp_seconds, 105.01,
      "automatic first corrected time changed");
  requireNear(
      group.imu_samples[1].corrected_timestamp_seconds, 105.02,
      "automatic equal-end corrected time changed");
  requireNear(
      group.imu_samples[0].sample.raw_timestamp_seconds, 99.91,
      "automatic grouping rewrote raw IMU time");
}

}  // namespace

// Runs each independent task-3.2 grouping scenario.
void runSensorFrontendGroupingTests() {
  verifyScanEndBranches();
  verifyNotReadyAndFutureRetention();
  verifyEqualEndOwnership();
  verifyFutureOnlyGroupAndScanHistoryReset();
  verifyQueuedLidarSingleConsumption();
  verifyFixedOffsetGoldenGroups();
  verifyAutomaticOffsetGoldenGroup();
}

}  // namespace test
}  // namespace core
}  // namespace fast_lio
