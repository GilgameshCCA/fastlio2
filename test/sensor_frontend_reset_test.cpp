#include "sensor_frontend_reset_test.hpp"

#include "fast_lio/core/sensor_frontend.hpp"
#include "sensor_frontend_test_access.hpp"

#include <cmath>
#include <cstdint>
#include <limits>
#include <stdexcept>
#include <string>
#include <utility>

namespace fast_lio {
namespace core {
namespace test {
namespace {

// Stops one reset check with a precise diagnostic.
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

// Returns one selected output point with a recognizable marker.
Mid360Frame makeFrame(
    double timestamp_seconds, std::uint8_t marker) {
  return Mid360Frame{
      timestamp_seconds,
      {
          Mid360Point{99, 99, 99, 0, 0, 0, 0},
          Mid360Point{1, 0, 0, marker, 0, 0, 0},
      }};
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

// Verifies an IMU rollback clears the automatic correction domain.
void verifyAutomaticDomainRollbackReset() {
  SensorFrontendConfig config = makeConfig();
  config.self_sync_enabled = true;
  config.fixed_lidar_to_imu_offset_seconds = 0.25;
  SensorFrontend frontend(config);

  requireAccepted(frontend.pushImu(makeImu(100.25)), 0, "pre-sync IMU");
  requireTransition(
      frontend.pushLidar(makeFrame(105.0, 10)),
      1, ResetReason::kSelfSyncEstablished,
      "self-sync establishment");
  requireAccepted(
      frontend.pushImu(makeImu(99.9, 1.0)),
      1, "automatic-domain IMU");
  requireTransition(
      frontend.pushImu(makeImu(99.8, 2.0)),
      2, ResetReason::kImuRawTimeRollback,
      "automatic-domain rollback");

  const SensorFrontendTestSnapshot snapshot =
      SensorFrontendTestAccess::snapshot(frontend);
  require(
      !snapshot.auto_offset_seconds.has_value() &&
          snapshot.queued_lidar_frames == 0 &&
          snapshot.queued_imu_samples == 1 &&
          snapshot.newest_imu.has_value(),
      "IMU rollback retained the automatic domain or old input");
  requireNear(
      snapshot.newest_imu->corrected_timestamp_seconds, 99.55,
      "IMU rollback did not return to fixed correction");
}

// Verifies LiDAR rollback clears auto and preserves cumulative IMU rejection.
void verifyAutomaticDomainLidarRollbackReset() {
  SensorFrontendConfig config = makeConfig();
  config.self_sync_enabled = true;
  config.fixed_lidar_to_imu_offset_seconds = 0.25;
  SensorFrontend frontend(config);

  requireAccepted(
      frontend.pushImu(makeImu(100.25)),
      0, "LiDAR rollback pre-sync IMU");
  requireTransition(
      frontend.pushLidar(makeFrame(105.0, 10)),
      1, ResetReason::kSelfSyncEstablished,
      "LiDAR rollback self-sync establishment");

  ImuSample invalid = makeImu(99.9, 7.0);
  invalid.angular_velocity_rad_per_second[0] =
      std::numeric_limits<double>::infinity();
  const PushResult rejection = frontend.pushImu(invalid);
  require(
      rejection.status == PushStatus::kRejected &&
          rejection.epoch_id == 1 &&
          !rejection.reset_reason.has_value() &&
          rejection.counters.evicted_lidar_frames == 0 &&
          rejection.counters.rejected_lidar_frames == 0 &&
          rejection.counters.rejected_imu_samples == 1,
      "pre-rollback invalid IMU did not establish cumulative rejection");
  requireAccepted(
      frontend.pushImu(makeImu(99.9, 1.0)),
      1, "LiDAR rollback automatic-domain IMU");
  SensorFrontendTestSnapshot snapshot =
      SensorFrontendTestAccess::snapshot(frontend);
  require(
      snapshot.auto_offset_seconds.has_value() &&
          snapshot.newest_imu.has_value(),
      "IMU rejection cleared the established automatic domain");
  requireNear(
      *snapshot.auto_offset_seconds, 5.1,
      "IMU rejection changed the established automatic offset");
  requireNear(
      snapshot.newest_imu->corrected_timestamp_seconds, 105.0,
      "IMU rejection changed subsequent automatic correction");

  const PushResult rollback =
      frontend.pushLidar(makeFrame(104.0, 20));
  requireTransition(
      rollback, 2, ResetReason::kLidarRawTimeRollback,
      "automatic-domain LiDAR rollback");
  require(
      rollback.counters.evicted_lidar_frames == 0 &&
          rollback.counters.rejected_lidar_frames == 0 &&
          rollback.counters.rejected_imu_samples == 1,
      "LiDAR rollback did not preserve cumulative IMU rejection");

  snapshot = SensorFrontendTestAccess::snapshot(frontend);
  require(
      !snapshot.auto_offset_seconds.has_value() &&
          snapshot.queued_lidar_frames == 1 &&
          snapshot.queued_imu_samples == 0,
      "LiDAR rollback retained the automatic domain or old input");

  requireAccepted(
      frontend.pushImu(makeImu(104.25, 2.0)),
      2, "post-LiDAR-rollback fixed-domain IMU");
  snapshot = SensorFrontendTestAccess::snapshot(frontend);
  require(
      snapshot.newest_imu.has_value(),
      "post-LiDAR-rollback IMU was not retained");
  requireNear(
      snapshot.newest_imu->corrected_timestamp_seconds, 104.0,
      "LiDAR rollback did not return to fixed correction");

  MeasurementGroup group =
      takeReady(frontend, "post-LiDAR-rollback group");
  require(
      group.epoch_id == 2 &&
          group.lidar->front().intensity == 20 &&
          group.imu_samples.size() == 1 &&
          group.imu_samples[0].sample.specific_force_g[0] == 2.0,
      "LiDAR rollback mixed the old automatic epoch into its group");
  const FrontendState state = frontend.state();
  require(
      state.counters.evicted_lidar_frames == 0 &&
          state.counters.rejected_lidar_frames == 0 &&
          state.counters.rejected_imu_samples == 1,
      "public state lost cumulative IMU rejection after LiDAR rollback");
}

// Verifies an IMU gap clears auto, pending, and the old trimming anchor.
void verifyAutomaticDomainGapReset() {
  SensorFrontendConfig config = makeConfig();
  config.self_sync_enabled = true;
  config.fixed_lidar_to_imu_offset_seconds = 0.25;
  config.max_lidar_frames_including_pending = 1;
  SensorFrontend frontend(config);

  requireAccepted(
      frontend.pushImu(makeImu(100.25)),
      0, "gap reset pre-sync IMU");
  requireTransition(
      frontend.pushLidar(makeFrame(105.0, 10)),
      1, ResetReason::kSelfSyncEstablished,
      "gap reset self-sync establishment");
  requireAccepted(
      frontend.pushImu(makeImu(99.9, 1.0)),
      1, "gap reset anchor cutoff");
  takeReady(frontend, "gap reset anchor group");
  requireAccepted(
      frontend.pushLidar(makeFrame(105.02, 20)),
      1, "gap reset pending frame");
  requireAccepted(
      frontend.pushImu(makeImu(99.91, 2.0)),
      1, "gap reset early IMU");
  require(
      frontend.tryGetMeasurement().status == MeasurementStatus::kNotReady,
      "gap reset frame did not become pending");

  const double trigger_raw_time = 99.91 + 0.020002;
  requireTransition(
      frontend.pushImu(makeImu(trigger_raw_time, 3.0)),
      2, ResetReason::kImuRawTimeGap,
      "automatic-domain IMU gap");
  SensorFrontendTestSnapshot snapshot =
      SensorFrontendTestAccess::snapshot(frontend);
  require(
      !snapshot.auto_offset_seconds.has_value() &&
          !snapshot.has_pending_lidar &&
          snapshot.queued_lidar_frames == 0 &&
          snapshot.queued_imu_samples == 1 &&
          snapshot.newest_imu.has_value(),
      "IMU gap F retained automatic-domain or pending state");
  const double fixed_corrected_time = trigger_raw_time - 0.25;
  requireNear(
      snapshot.newest_imu->corrected_timestamp_seconds,
      fixed_corrected_time,
      "IMU gap trigger did not return to fixed correction");

  requireAccepted(
      frontend.pushLidar(makeFrame(fixed_corrected_time, 30)),
      2, "post-gap first frame");
  const PushResult replacement =
      frontend.pushLidar(makeFrame(fixed_corrected_time, 40));
  require(
      replacement.status == PushStatus::kAcceptedWithLidarEviction &&
          replacement.epoch_id == 2,
      "post-gap replacement did not exercise capacity trimming");
  MeasurementGroup group = takeReady(frontend, "post-gap isolated group");
  require(
      group.lidar->front().intensity == 40 &&
          group.imu_samples.size() == 1 &&
          group.imu_samples[0].sample.specific_force_g[0] == 3.0,
      "IMU gap F retained an old anchor or crossed epoch input");
}

// Verifies IMU capacity clears an established automatic time domain.
void verifyAutomaticDomainCapacityReset() {
  SensorFrontendConfig config = makeConfig();
  config.self_sync_enabled = true;
  config.fixed_lidar_to_imu_offset_seconds = 0.25;
  config.max_imu_samples = 1;
  SensorFrontend frontend(config);

  requireAccepted(
      frontend.pushImu(makeImu(200.25)),
      0, "capacity reset pre-sync IMU");
  requireTransition(
      frontend.pushLidar(makeFrame(205.0, 50)),
      1, ResetReason::kSelfSyncEstablished,
      "capacity reset self-sync establishment");
  requireAccepted(
      frontend.pushImu(makeImu(199.9, 4.0)),
      1, "capacity reset automatic IMU");
  requireTransition(
      frontend.pushImu(makeImu(199.9, 5.0)),
      2, ResetReason::kImuCapacity,
      "automatic-domain IMU capacity");

  const SensorFrontendTestSnapshot snapshot =
      SensorFrontendTestAccess::snapshot(frontend);
  require(
      !snapshot.auto_offset_seconds.has_value() &&
          snapshot.queued_lidar_frames == 0 &&
          !snapshot.has_pending_lidar &&
          snapshot.queued_imu_samples == 1 &&
          snapshot.newest_imu.has_value() &&
          snapshot.newest_imu->sample.specific_force_g[0] == 5.0,
      "IMU capacity F retained automatic-domain or old input state");
  requireNear(
      snapshot.newest_imu->corrected_timestamp_seconds, 199.65,
      "IMU capacity trigger did not return to fixed correction");
}

}  // namespace

// Runs each independent task-3.3 automatic-domain reset scenario.
void runSensorFrontendResetTests() {
  verifyAutomaticDomainRollbackReset();
  verifyAutomaticDomainLidarRollbackReset();
  verifyAutomaticDomainGapReset();
  verifyAutomaticDomainCapacityReset();
}

}  // namespace test
}  // namespace core
}  // namespace fast_lio
