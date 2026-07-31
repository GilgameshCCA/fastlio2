#include "sensor_frontend_runtime_access_test.hpp"

#include "fast_lio/core/sensor_frontend.hpp"
#include "sensor_frontend_runtime_access.hpp"
#include "sensor_frontend_test_access.hpp"

#include <stdexcept>
#include <string>

namespace {

using namespace fast_lio::core;

// Stops one internal-protocol test with a precise diagnostic.
void requireRuntimeAccess(bool condition, const std::string& message) {
  if (!condition) {
    throw std::runtime_error(message);
  }
}

// Returns a minimal valid frontend configuration for protocol tests.
SensorFrontendConfig makeRuntimeAccessConfig() {
  SensorFrontendConfig config{};
  config.preprocessing = {false, 4, 0.0, 1};
  config.max_lidar_frames_including_pending = 1;
  config.max_points_per_frame = 8;
  config.max_points_including_pending = 8;
  config.max_imu_samples = 8;
  return config;
}

// Returns one finite frame whose processed scan duration is zero.
Mid360Frame makeRuntimeAccessFrame(double timestamp_seconds) {
  return Mid360Frame{
      timestamp_seconds,
      {{1.0F, 0.0F, 0.0F, 1, 0x10, 0, 0}}};
}

// Returns one finite native-unit IMU value.
ImuSample makeRuntimeAccessImu(double timestamp_seconds) {
  return ImuSample{
      timestamp_seconds,
      {0.0, 0.0, 1.0},
      {0.0, 0.0, 0.0}};
}

// Verifies an extracted raw frame remains counted by capacity.
void verifyInFlightCapacityReservation() {
  SensorFrontend frontend(makeRuntimeAccessConfig());
  requireRuntimeAccess(
      frontend.pushLidar(makeRuntimeAccessFrame(1.0)).status ==
          PushStatus::kAccepted,
      "initial raw frame was rejected");
  auto task = SensorFrontendRuntimeAccess::prepare(frontend);
  requireRuntimeAccess(task.has_value(), "raw frame was not prepared");

  const auto snapshot = SensorFrontendTestAccess::snapshot(frontend);
  requireRuntimeAccess(
      snapshot.queued_lidar_frames == 0 &&
          snapshot.has_in_flight_lidar &&
          snapshot.in_flight_source_points == 1,
      "prepared raw frame lost its in-flight reservation");
  requireRuntimeAccess(
      frontend.pushLidar(makeRuntimeAccessFrame(2.0)).status ==
          PushStatus::kRejected,
      "capacity ignored the in-flight raw frame");
}

// Verifies an epoch change invalidates one processed candidate exactly once.
void verifyStaleCandidateDiscard() {
  SensorFrontend frontend(makeRuntimeAccessConfig());
  requireRuntimeAccess(
      frontend.pushLidar(makeRuntimeAccessFrame(1.0)).status ==
          PushStatus::kAccepted,
      "candidate source frame was rejected");
  auto task = SensorFrontendRuntimeAccess::prepare(frontend);
  requireRuntimeAccess(task.has_value(), "candidate was not prepared");
  auto result =
      SensorFrontendRuntimeAccess::preprocess(
          frontend, std::move(*task));

  const PushResult rollback =
      frontend.pushLidar(makeRuntimeAccessFrame(0.0));
  requireRuntimeAccess(
      rollback.reset_reason ==
          ResetReason::kLidarRawTimeRollback,
      "rollback did not invalidate the extraction epoch");
  requireRuntimeAccess(
      SensorFrontendRuntimeAccess::commit(
          frontend, std::move(result)) ==
          FrontendPreprocessingCommitStatus::kDiscarded,
      "stale preprocessing candidate was committed");

  auto trigger_task = SensorFrontendRuntimeAccess::prepare(frontend);
  requireRuntimeAccess(
      trigger_task.has_value(),
      "rollback trigger was not retained");
  auto trigger_result =
      SensorFrontendRuntimeAccess::preprocess(
          frontend, std::move(*trigger_task));
  requireRuntimeAccess(
      SensorFrontendRuntimeAccess::commit(
          frontend, std::move(trigger_result)) ==
          FrontendPreprocessingCommitStatus::kCommitted,
      "current-epoch candidate did not commit");
  requireRuntimeAccess(
      frontend.pushImu(makeRuntimeAccessImu(0.0)).status ==
          PushStatus::kAccepted,
      "grouping IMU was rejected");
  MeasurementResult ready =
      SensorFrontendRuntimeAccess::tryGetReadyMeasurement(frontend);
  requireRuntimeAccess(
      ready.status == MeasurementStatus::kReady &&
          ready.measurement.has_value() &&
          ready.measurement->epoch_id == rollback.epoch_id,
      "committed candidate did not form the current-epoch group");
}

}  // namespace

// Verifies the source-tree-only prepare/preprocess/commit protocol.
void verifySensorFrontendRuntimeAccessContract() {
  verifyInFlightCapacityReservation();
  verifyStaleCandidateDiscard();
}
