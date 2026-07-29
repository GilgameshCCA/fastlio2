#include "sensor_frontend_epoch_test.hpp"

#include "fast_lio/core/sensor_frontend.hpp"
#include "sensor_frontend_test_access.hpp"

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <stdexcept>
#include <string>
#include <utility>

namespace fast_lio {
namespace core {
namespace test {
namespace {

// Stops one epoch check with a precise diagnostic.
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

// Returns a valid frontend configuration with deterministic preprocessing.
SensorFrontendConfig makeConfig() {
  return SensorFrontendConfig{{false, 4, 0.01, 1}};
}

// Returns a two-point frame with one recognizable selected output point.
Mid360Frame makeFrame(
    double timestamp_seconds,
    std::uint8_t marker,
    std::uint32_t offset_milliseconds = 0) {
  return Mid360Frame{
      timestamp_seconds,
      {
          Mid360Point{99, 99, 99, 0, 0, 0, 0},
          Mid360Point{
              1, 0, 0, marker, 0, 0,
              offset_milliseconds * 1000000U},
      }};
}

// Returns a frame with two selected points and a non-zero measured duration.
Mid360Frame makeMeasuredFrame(
    double timestamp_seconds,
    std::uint8_t marker,
    std::uint32_t final_offset_milliseconds) {
  return Mid360Frame{
      timestamp_seconds,
      {
          Mid360Point{99, 99, 99, 0, 0, 0, 0},
          Mid360Point{1, 0, 0, marker, 0, 0, 1000000U},
          Mid360Point{
              2, 0, 0, marker, 0, 0,
              final_offset_milliseconds * 1000000U},
      }};
}

// Returns a frame with an exact source point count for capacity priority.
Mid360Frame makeSizedFrame(
    double timestamp_seconds, std::size_t point_count) {
  Mid360Frame frame{timestamp_seconds, {}};
  frame.points.resize(
      point_count, Mid360Point{1, 0, 0, 10, 0, 0, 0});
  return frame;
}

// Returns one finite IMU sample with a recognizable identity field.
ImuSample makeImu(double raw_timestamp_seconds, double identity = 1.0) {
  return ImuSample{
      raw_timestamp_seconds, {identity, 2.0, 3.0}, {4.0, 5.0, 6.0}};
}

// Requires an ordinary accepted push in the expected epoch.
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

// Requires one accepted F transition with the exact one-shot reason.
void requireTransition(
    const PushResult& result,
    std::uint64_t expected_epoch,
    ResetReason expected_reason,
    const std::string& description) {
  require(result.status == PushStatus::kAccepted, description + " rejected");
  require(result.epoch_id == expected_epoch, description + " wrong epoch");
  require(
      result.reset_reason == expected_reason,
      description + " reported the wrong reset reason");
}

// Moves one ready measurement out of the public result.
MeasurementGroup takeReady(
    SensorFrontend& frontend, const std::string& description) {
  MeasurementResult result = frontend.tryGetMeasurement();
  require(
      result.status == MeasurementStatus::kReady,
      description + " was not ready");
  require(result.measurement.has_value(), description + " has no group");
  require(
      result.measurement->lidar != nullptr,
      description + " has no cloud");
  return std::move(*result.measurement);
}

// Verifies a LiDAR rollback atomically clears old grouping/time state.
void verifyLidarRollbackEpoch() {
  SensorFrontendConfig config = makeConfig();
  config.max_lidar_frames_including_pending = 1;
  SensorFrontend frontend(config);

  requireAccepted(
      frontend.pushLidar(makeMeasuredFrame(10.0, 10, 20)),
      0, "pre-rollback measured frame");
  requireAccepted(
      frontend.pushImu(makeImu(10.02)),
      0, "pre-rollback cutoff");
  MeasurementGroup measured =
      takeReady(frontend, "pre-rollback measured group");
  requireNear(
      measured.lidar_end_time_seconds, 10.02,
      "pre-rollback scan history was not established");

  requireAccepted(
      frontend.pushLidar(makeFrame(10.04, 20)),
      0, "pre-rollback queued frame");
  const PushResult eviction =
      frontend.pushLidar(makeFrame(10.04, 30));
  require(
      eviction.status == PushStatus::kAcceptedWithLidarEviction &&
          eviction.counters.evicted_lidar_frames == 1,
      "pre-rollback eviction did not establish a cumulative counter");

  const PushResult rollback =
      frontend.pushLidar(makeFrame(9.0, 40, 5));
  requireTransition(
      rollback, 1, ResetReason::kLidarRawTimeRollback,
      "LiDAR rollback");
  require(
      rollback.counters.evicted_lidar_frames == 1,
      "LiDAR rollback did not preserve cumulative counters");

  SensorFrontendTestSnapshot snapshot =
      SensorFrontendTestAccess::snapshot(frontend);
  require(
      snapshot.queued_lidar_frames == 1 &&
          snapshot.queued_lidar_source_points == 2 &&
          snapshot.queued_imu_samples == 0 &&
          !snapshot.has_pending_lidar,
      "LiDAR rollback did not retain only its trigger frame");
  require(
      snapshot.last_raw_lidar_time_seconds == 9.0 &&
          !snapshot.last_raw_imu_time_seconds.has_value() &&
          !snapshot.latest_corrected_imu_time_seconds.has_value() &&
          !snapshot.auto_offset_seconds.has_value(),
      "LiDAR rollback retained old time-domain state");

  requireAccepted(
      frontend.pushImu(makeImu(9.0)),
      1, "post-rollback cutoff");
  MeasurementGroup group = takeReady(frontend, "post-rollback group");
  require(
      group.epoch_id == 1 &&
          group.lidar->size() == 1 &&
          group.lidar->front().intensity == 40,
      "post-rollback group mixed old-epoch LiDAR");
  requireNear(
      group.lidar_end_time_seconds, 9.0,
      "LiDAR rollback did not clear scan-duration history");

  requireTransition(
      frontend.pushLidar(makeFrame(8.0, 50)),
      2, ResetReason::kLidarRawTimeRollback,
      "second LiDAR rollback");
  requireAccepted(
      frontend.pushImu(makeImu(8.0, 8.0)),
      2, "second-epoch cutoff");
  const PushResult replacement =
      frontend.pushLidar(makeFrame(8.0, 60));
  require(
      replacement.status == PushStatus::kAcceptedWithLidarEviction &&
          replacement.epoch_id == 2,
      "second-epoch capacity replacement failed");
  MeasurementGroup after_anchor_reset =
      takeReady(frontend, "group after anchor reset");
  require(
      after_anchor_reset.lidar->front().intensity == 60 &&
          after_anchor_reset.imu_samples.size() == 1 &&
          after_anchor_reset.imu_samples[0]
                  .sample.linear_acceleration[0] == 8.0,
      "an old-epoch trimming anchor removed new-epoch IMU");
}

// Verifies equal raw time and the exact closed IMU-gap boundary are legal.
void verifyRawImuClosedBoundaries() {
  SensorFrontend equal_frontend(makeConfig());
  requireAccepted(
      equal_frontend.pushImu(makeImu(0.0, 1.0)),
      0, "first equal-time IMU");
  requireAccepted(
      equal_frontend.pushImu(makeImu(0.0, 2.0)),
      0, "second equal-time IMU");
  require(
      SensorFrontendTestAccess::snapshot(equal_frontend)
              .queued_imu_samples == 2,
      "equal raw IMU times were not retained in one epoch");

  SensorFrontend exact_gap_frontend(makeConfig());
  requireAccepted(
      exact_gap_frontend.pushImu(makeImu(0.0)),
      0, "exact-gap first IMU");
  requireAccepted(
      exact_gap_frontend.pushImu(
          makeImu(kMaxRawImuIntervalSeconds)),
      0, "exact-gap boundary IMU");
  require(
      SensorFrontendTestAccess::snapshot(exact_gap_frontend)
              .queued_imu_samples == 2,
      "the inclusive IMU-gap boundary started an epoch");
}

// Verifies rollback/gap precede a simultaneously full IMU queue.
void verifyImuTimeTransitionPriority() {
  SensorFrontendConfig config = makeConfig();
  config.fixed_lidar_to_imu_offset_seconds = 0.25;
  config.max_imu_samples = 1;

  SensorFrontend rollback_frontend(config);
  requireAccepted(
      rollback_frontend.pushImu(makeImu(1.0)),
      0, "rollback-priority first IMU");
  const PushResult rollback =
      rollback_frontend.pushImu(makeImu(0.5, 2.0));
  requireTransition(
      rollback, 1, ResetReason::kImuRawTimeRollback,
      "full-queue IMU rollback");
  SensorFrontendTestSnapshot snapshot =
      SensorFrontendTestAccess::snapshot(rollback_frontend);
  require(
      snapshot.queued_imu_samples == 1 &&
          snapshot.newest_imu.has_value() &&
          snapshot.newest_imu->sample.linear_acceleration[0] == 2.0,
      "IMU rollback did not retain only its trigger");
  requireNear(
      snapshot.newest_imu->corrected_timestamp_seconds, 0.25,
      "IMU rollback trigger did not use the fixed offset");

  SensorFrontend gap_frontend(config);
  requireAccepted(
      gap_frontend.pushImu(makeImu(0.0)),
      0, "gap-priority first IMU");
  const double over_gap = std::nextafter(
      kMaxRawImuIntervalSeconds,
      std::numeric_limits<double>::infinity());
  const PushResult gap =
      gap_frontend.pushImu(makeImu(over_gap, 3.0));
  requireTransition(
      gap, 1, ResetReason::kImuRawTimeGap,
      "full-queue IMU gap");
  snapshot = SensorFrontendTestAccess::snapshot(gap_frontend);
  require(
      snapshot.queued_imu_samples == 1 &&
          snapshot.newest_imu.has_value() &&
          snapshot.newest_imu->sample.linear_acceleration[0] == 3.0,
      "IMU gap did not retain only its trigger");
  requireNear(
      snapshot.newest_imu->corrected_timestamp_seconds,
      over_gap - 0.25,
      "IMU gap trigger did not use the fixed offset");
}

// Verifies the first insertion beyond IMU capacity atomically starts an epoch.
void verifyImuCapacityEpochIsolation() {
  SensorFrontendConfig config = makeConfig();
  config.fixed_lidar_to_imu_offset_seconds = 0.25;
  config.max_lidar_frames_including_pending = 1;
  config.max_imu_samples = 3;
  SensorFrontend frontend(config);

  Mid360Frame rejected = makeSizedFrame(50.0, 80001);
  const PushResult rejection =
      frontend.pushLidar(std::move(rejected));
  require(
      rejection.status == PushStatus::kRejected &&
          rejection.counters.rejected_lidar_frames == 1,
      "pre-capacity rejection counter was not established");
  requireAccepted(
      frontend.pushLidar(makeMeasuredFrame(50.0, 5, 20)),
      0, "pre-capacity measured frame");
  requireAccepted(
      frontend.pushImu(makeImu(50.27, 0.0)),
      0, "pre-capacity measured cutoff");
  MeasurementGroup measured =
      takeReady(frontend, "pre-capacity measured group");
  requireNear(
      measured.lidar_end_time_seconds, 50.02,
      "pre-capacity scan history or anchor was not established");

  requireAccepted(
      frontend.pushLidar(makeMeasuredFrame(50.1, 10, 20)),
      0, "old-epoch pending frame");
  require(
      frontend.tryGetMeasurement().status == MeasurementStatus::kNotReady,
      "old-epoch frame did not become pending");
  requireAccepted(
      frontend.pushImu(makeImu(50.27, 1.0)),
      0, "capacity IMU one");
  requireAccepted(
      frontend.pushImu(makeImu(50.27, 2.0)),
      0, "capacity IMU two");
  requireAccepted(
      frontend.pushImu(makeImu(50.27, 3.0)),
      0, "capacity IMU three");

  const PushResult transition =
      frontend.pushImu(makeImu(50.27, 4.0));
  requireTransition(
      transition, 1, ResetReason::kImuCapacity,
      "fourth IMU capacity trigger");
  require(
      transition.counters.rejected_lidar_frames == 1,
      "IMU capacity F did not preserve cumulative counters");

  SensorFrontendTestSnapshot snapshot =
      SensorFrontendTestAccess::snapshot(frontend);
  require(
      snapshot.queued_lidar_frames == 0 &&
          snapshot.queued_lidar_source_points == 0 &&
          !snapshot.has_pending_lidar &&
          snapshot.queued_imu_samples == 1 &&
          snapshot.newest_imu.has_value() &&
          snapshot.newest_imu->sample.linear_acceleration[0] == 4.0,
      "IMU capacity F did not retain only its trigger sample");
  require(
      !snapshot.last_raw_lidar_time_seconds.has_value() &&
          snapshot.last_raw_imu_time_seconds == 50.27 &&
          !snapshot.auto_offset_seconds.has_value(),
      "IMU capacity F retained old time state");
  requireNear(
      snapshot.newest_imu->corrected_timestamp_seconds, 50.02,
      "IMU capacity trigger did not use fixed correction");

  require(
      frontend.tryGetMeasurement().status == MeasurementStatus::kNotReady,
      "old-epoch LiDAR survived the IMU capacity F");
  requireAccepted(
      frontend.pushLidar(makeFrame(50.02, 30)),
      1, "new-epoch first frame");
  const PushResult replacement =
      frontend.pushLidar(makeFrame(50.02, 40));
  require(
      replacement.status == PushStatus::kAcceptedWithLidarEviction &&
          replacement.epoch_id == 1 &&
          replacement.counters.rejected_lidar_frames == 1,
      "new-epoch capacity replacement lost cumulative state");
  MeasurementGroup group = takeReady(frontend, "new-epoch isolated group");
  require(
      group.epoch_id == 1 &&
          group.lidar->front().intensity == 40 &&
          group.imu_samples.size() == 1 &&
          group.imu_samples[0].sample.linear_acceleration[0] == 4.0,
      "IMU capacity epoch mixed old and new input");
  requireNear(
      group.lidar_end_time_seconds, 50.02,
      "IMU capacity F did not clear scan history or trimming anchor");

  requireAccepted(
      frontend.pushImu(makeImu(50.27, 5.0)),
      1, "post-capacity equal-time IMU");
}

// Verifies intrinsic rejection, rollback, self-sync, then dynamic capacity order.
void verifyLidarEventPriority() {
  SensorFrontendConfig rollback_config = makeConfig();
  rollback_config.max_points_per_frame = 4;
  rollback_config.max_points_including_pending = 2;
  SensorFrontend rollback_frontend(rollback_config);
  requireAccepted(
      rollback_frontend.pushLidar(makeSizedFrame(10.0, 2)),
      0, "priority seed LiDAR");
  const PushResult impossible =
      rollback_frontend.pushLidar(makeSizedFrame(9.0, 3));
  require(
      impossible.status == PushStatus::kRejected &&
          impossible.epoch_id == 0 &&
          !impossible.reset_reason.has_value(),
      "intrinsically oversize rollback trigger was not rejected first");
  requireTransition(
      rollback_frontend.pushLidar(makeSizedFrame(9.0, 2)),
      1, ResetReason::kLidarRawTimeRollback,
      "valid rollback after rejection");
  require(
      rollback_frontend.state().counters.rejected_lidar_frames == 1,
      "rollback did not preserve the earlier rejection counter");

  SensorFrontendConfig self_sync_config = makeConfig();
  self_sync_config.self_sync_enabled = true;
  self_sync_config.max_lidar_frames_including_pending = 1;
  SensorFrontend self_sync_frontend(self_sync_config);
  requireAccepted(
      self_sync_frontend.pushLidar(makeFrame(0.0, 10)),
      0, "self-sync priority queued LiDAR");
  requireAccepted(
      self_sync_frontend.pushImu(makeImu(10.0)),
      0, "self-sync priority IMU");
  const PushResult self_sync =
      self_sync_frontend.pushLidar(makeFrame(20.0, 20));
  requireTransition(
      self_sync, 1, ResetReason::kSelfSyncEstablished,
      "self-sync before dynamic capacity");
  require(
      self_sync.counters.evicted_lidar_frames == 0,
      "self-sync establishment was misreported as capacity eviction");

  SensorFrontend rollback_over_sync(self_sync_config);
  requireAccepted(
      rollback_over_sync.pushLidar(makeFrame(100.0, 10)),
      0, "rollback-over-sync seed LiDAR");
  requireAccepted(
      rollback_over_sync.pushImu(makeImu(200.0)),
      0, "rollback-over-sync seed IMU");
  const PushResult rollback =
      rollback_over_sync.pushLidar(makeFrame(99.0, 20));
  requireTransition(
      rollback, 1, ResetReason::kLidarRawTimeRollback,
      "rollback before self-sync");
  require(
      !SensorFrontendTestAccess::snapshot(rollback_over_sync)
           .auto_offset_seconds.has_value(),
      "LiDAR rollback incorrectly established self-sync");
}

}  // namespace

// Runs each independent task-3.3 raw-time and epoch scenario.
void runSensorFrontendEpochTests() {
  verifyLidarRollbackEpoch();
  verifyRawImuClosedBoundaries();
  verifyImuTimeTransitionPriority();
  verifyImuCapacityEpochIsolation();
  verifyLidarEventPriority();
}

}  // namespace test
}  // namespace core
}  // namespace fast_lio
