#include "sensor_frontend_capacity_test.hpp"

#include "fast_lio/core/sensor_frontend.hpp"
#include "sensor_frontend_test_access.hpp"

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <stdexcept>
#include <string>
#include <utility>

namespace fast_lio {
namespace core {
namespace test {
namespace {

// Stops one capacity check with a precise diagnostic.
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

// Returns a source frame with an exact point count and recognizable output.
Mid360Frame makeFrame(
    double timestamp_seconds,
    std::size_t point_count,
    std::uint8_t marker,
    std::uint32_t final_offset_milliseconds = 0) {
  Mid360Frame frame{timestamp_seconds, {}};
  frame.points.reserve(point_count);
  for (std::size_t index = 0; index < point_count; ++index) {
    if (index == 0) {
      frame.points.push_back(Mid360Point{99, 99, 99, 0, 0, 0, 0});
      continue;
    }
    const std::uint32_t offset =
        index + 1 == point_count
        ? final_offset_milliseconds * 1000000U
        : 0U;
    frame.points.push_back(Mid360Point{
        static_cast<float>(index), 0, 0,
        marker, 0, 0, offset});
  }
  return frame;
}

// Returns one finite IMU sample whose first acceleration field is identifiable.
ImuSample makeImu(double raw_timestamp_seconds, double identity) {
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

// Requires one LiDAR push that retained the trigger after an eviction.
void requireEviction(
    const PushResult& result,
    std::uint64_t expected_epoch,
    std::uint64_t expected_eviction_count,
    const std::string& description) {
  require(
      result.status == PushStatus::kAcceptedWithLidarEviction,
      description + " did not report an eviction");
  require(result.epoch_id == expected_epoch, description + " changed epoch");
  require(
      !result.reset_reason.has_value(),
      description + " reported a reset");
  require(
      result.counters.evicted_lidar_frames == expected_eviction_count,
      description + " reported the wrong cumulative eviction count");
  require(
      result.counters.rejected_imu_samples == 0,
      description + " changed the IMU rejection counter");
}

// Requires a LiDAR rejection that preserves the current epoch.
void requireLidarRejected(
    const PushResult& result,
    std::uint64_t expected_epoch,
    std::uint64_t expected_rejection_count,
    const std::string& description) {
  require(
      result.status == PushStatus::kRejected,
      description + " was not rejected");
  require(result.epoch_id == expected_epoch, description + " changed epoch");
  require(
      !result.reset_reason.has_value(),
      description + " reported a reset");
  require(
      result.counters.rejected_lidar_frames == expected_rejection_count,
      description + " reported the wrong cumulative rejection count");
  require(
      result.counters.evicted_lidar_frames == 0 &&
          result.counters.rejected_imu_samples == 0,
      description + " changed an unrelated counter");
}

// Moves one ready group out of the frontend and verifies exclusive ownership.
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

// Verifies each default maximum accepts its exact inclusive boundary.
void verifyDefaultInclusiveLimits() {
  SensorFrontend frame_frontend(makeConfig());
  for (std::size_t index = 0; index < 20; ++index) {
    requireAccepted(
        frame_frontend.pushLidar(
            makeFrame(0.0, 0, static_cast<std::uint8_t>(index))),
        0, "default frame boundary");
  }
  SensorFrontendTestSnapshot snapshot =
      SensorFrontendTestAccess::snapshot(frame_frontend);
  require(
      snapshot.queued_lidar_frames == 20,
      "default frame boundary did not retain 20 frames");
  requireEviction(
      frame_frontend.pushLidar(makeFrame(0.0, 0, 20)),
      0, 1, "default frame overflow");
  snapshot = SensorFrontendTestAccess::snapshot(frame_frontend);
  require(
      snapshot.queued_lidar_frames == 20,
      "frame eviction did not restore the inclusive limit");

  SensorFrontend per_frame_frontend(makeConfig());
  requireAccepted(
      per_frame_frontend.pushLidar(makeFrame(1.0, 80000, 30)),
      0, "exact per-frame point boundary");
  snapshot = SensorFrontendTestAccess::snapshot(per_frame_frontend);
  require(
      snapshot.queued_lidar_source_points == 80000,
      "exact per-frame point boundary changed");
  requireLidarRejected(
      per_frame_frontend.pushLidar(makeFrame(1.0, 80001, 31)),
      0, 1, "per-frame point overflow");
  snapshot = SensorFrontendTestAccess::snapshot(per_frame_frontend);
  require(
      snapshot.queued_lidar_frames == 1 &&
          snapshot.queued_lidar_source_points == 80000,
      "per-frame rejection changed accepted LiDAR storage");

  SensorFrontend total_points_frontend(makeConfig());
  for (std::size_t index = 0; index < 5; ++index) {
    requireAccepted(
        total_points_frontend.pushLidar(makeFrame(
            2.0, 80000, static_cast<std::uint8_t>(40 + index))),
        0, "exact total-point boundary");
  }
  snapshot = SensorFrontendTestAccess::snapshot(total_points_frontend);
  require(
      snapshot.queued_lidar_frames == 5 &&
          snapshot.queued_lidar_source_points == 400000,
      "exact total-point boundary changed");
  requireEviction(
      total_points_frontend.pushLidar(makeFrame(2.0, 1, 50)),
      0, 1, "total-point overflow");
  snapshot = SensorFrontendTestAccess::snapshot(total_points_frontend);
  require(
      snapshot.queued_lidar_source_points == 320001,
      "total-point eviction removed the wrong complete frame");

  SensorFrontend imu_frontend(makeConfig());
  for (std::size_t index = 0; index < 1000; ++index) {
    requireAccepted(
        imu_frontend.pushImu(makeImu(3.0, static_cast<double>(index))),
        0, "exact IMU boundary");
  }
  snapshot = SensorFrontendTestAccess::snapshot(imu_frontend);
  require(
      snapshot.queued_imu_samples == 1000,
      "exact IMU boundary did not retain 1000 samples");
  const PushResult overflow =
      imu_frontend.pushImu(makeImu(3.0, 1000.0));
  require(
      overflow.status == PushStatus::kAccepted &&
          overflow.epoch_id == 1 &&
          overflow.reset_reason == ResetReason::kImuCapacity,
      "the 1001st valid IMU did not start a capacity epoch");
  snapshot = SensorFrontendTestAccess::snapshot(imu_frontend);
  require(
      snapshot.queued_imu_samples == 1 &&
          snapshot.newest_imu.has_value() &&
          snapshot.newest_imu->sample.linear_acceleration[0] == 1000.0,
      "the IMU capacity trigger was not the new-epoch first sample");
}

// Verifies pending counts toward both limits and is never evicted.
void verifyPendingCapacityAndAtomicRejection() {
  SensorFrontendConfig config = makeConfig();
  config.max_lidar_frames_including_pending = 2;
  config.max_points_per_frame = 6;
  config.max_points_including_pending = 8;
  SensorFrontend frontend(config);

  requireAccepted(
      frontend.pushLidar(makeFrame(10.0, 6, 60, 20)),
      0, "pending source frame");
  MeasurementResult pending = frontend.tryGetMeasurement();
  require(
      pending.status == MeasurementStatus::kNotReady,
      "source frame did not become pending");
  requireAccepted(
      frontend.pushLidar(makeFrame(10.02, 2, 70)),
      0, "exact pending-inclusive capacity");

  SensorFrontendTestSnapshot snapshot =
      SensorFrontendTestAccess::snapshot(frontend);
  require(
      snapshot.has_pending_lidar &&
          snapshot.pending_source_points == 6 &&
          snapshot.queued_lidar_frames == 1 &&
          snapshot.queued_lidar_source_points == 2,
      "pending was not counted at the exact frame/point limits");

  requireLidarRejected(
      frontend.pushLidar(makeFrame(10.03, 3, 80)),
      0, 1, "unsatisfied pending-inclusive capacity");
  snapshot = SensorFrontendTestAccess::snapshot(frontend);
  require(
      snapshot.has_pending_lidar &&
          snapshot.pending_source_points == 6 &&
          snapshot.queued_lidar_frames == 1 &&
          snapshot.queued_lidar_source_points == 2 &&
          snapshot.newest_lidar_raw_time_seconds == 10.02,
      "unsatisfied capacity rejection evicted accepted input");

  const PushResult replacement =
      frontend.pushLidar(makeFrame(10.04, 2, 90));
  requireEviction(
      replacement, 0, 1, "pending-preserving replacement");
  require(
      replacement.counters.rejected_lidar_frames == 1,
      "pending replacement cleared the earlier rejection counter");
  snapshot = SensorFrontendTestAccess::snapshot(frontend);
  require(
      snapshot.has_pending_lidar &&
          snapshot.pending_source_points == 6 &&
          snapshot.queued_lidar_frames == 1 &&
          snapshot.queued_lidar_source_points == 2 &&
          snapshot.newest_lidar_raw_time_seconds == 10.04,
      "legal replacement changed pending or retained the evicted frame");

  requireAccepted(
      frontend.pushImu(makeImu(10.02, 1.0)),
      0, "pending cutoff IMU");
  MeasurementGroup group = takeReady(frontend, "preserved pending group");
  require(
      group.lidar->size() == 5 &&
          group.lidar->front().intensity == 60,
      "capacity handling replaced the pending cloud");
  requireNear(
      group.lidar_end_time_seconds, 10.02,
      "capacity handling changed the pending scan end");
}

// Verifies frame-limit eviction removes complete oldest queued frames in order.
void verifyCompleteOldestFrameEviction() {
  SensorFrontendConfig config = makeConfig();
  config.max_lidar_frames_including_pending = 3;
  config.max_points_per_frame = 2;
  config.max_points_including_pending = 6;
  SensorFrontend frontend(config);

  requireAccepted(
      frontend.pushLidar(makeFrame(20.00, 2, 10)),
      0, "eviction frame A");
  requireAccepted(
      frontend.pushLidar(makeFrame(20.01, 2, 20)),
      0, "eviction frame B");
  requireAccepted(
      frontend.pushLidar(makeFrame(20.02, 2, 30)),
      0, "eviction frame C");
  requireAccepted(
      frontend.pushImu(makeImu(20.00, 0.0)),
      0, "no-anchor IMU zero");
  requireAccepted(
      frontend.pushImu(makeImu(20.01, 1.0)),
      0, "frame B cutoff");
  requireAccepted(
      frontend.pushImu(makeImu(20.02, 2.0)),
      0, "frame C cutoff");
  requireAccepted(
      frontend.pushImu(makeImu(20.03, 3.0)),
      0, "frame D cutoff");
  requireEviction(
      frontend.pushLidar(makeFrame(20.03, 2, 40)),
      0, 1, "eviction frame D");
  require(
      SensorFrontendTestAccess::snapshot(frontend)
              .queued_imu_samples == 4,
      "eviction without a removed-group anchor trimmed IMU");

  MeasurementGroup first = takeReady(frontend, "retained frame B");
  MeasurementGroup second = takeReady(frontend, "retained frame C");
  MeasurementGroup third = takeReady(frontend, "retained frame D");
  require(
      first.lidar->front().intensity == 20 &&
          second.lidar->front().intensity == 30 &&
          third.lidar->front().intensity == 40,
      "eviction did not remove exactly the oldest complete frame");
  require(
      first.imu_samples.size() == 2 &&
          second.imu_samples.size() == 1 &&
          third.imu_samples.size() == 1,
      "eviction changed retained-frame IMU ownership");
  require(
      first.imu_samples[0].sample.linear_acceleration[0] == 0.0 &&
          first.imu_samples[1].sample.linear_acceleration[0] == 1.0,
      "eviction without an anchor removed the oldest IMU");
}

// Verifies point capacity can evict more than one complete oldest frame.
void verifyMultiplePointCapacityEvictions() {
  SensorFrontendConfig config = makeConfig();
  config.max_lidar_frames_including_pending = 4;
  config.max_points_per_frame = 4;
  config.max_points_including_pending = 8;
  SensorFrontend frontend(config);

  requireAccepted(
      frontend.pushLidar(makeFrame(25.00, 2, 10)),
      0, "multi-eviction frame A");
  requireAccepted(
      frontend.pushLidar(makeFrame(25.01, 2, 20)),
      0, "multi-eviction frame B");
  requireAccepted(
      frontend.pushLidar(makeFrame(25.02, 4, 30)),
      0, "multi-eviction frame C");
  requireEviction(
      frontend.pushLidar(makeFrame(25.03, 4, 40)),
      0, 2, "multi-eviction frame D");

  SensorFrontendTestSnapshot snapshot =
      SensorFrontendTestAccess::snapshot(frontend);
  require(
      snapshot.queued_lidar_frames == 2 &&
          snapshot.queued_lidar_source_points == 8,
      "multi-frame eviction did not restore the point boundary");
  requireAccepted(
      frontend.pushImu(makeImu(25.02, 1.0)),
      0, "multi-eviction frame C cutoff");
  requireAccepted(
      frontend.pushImu(makeImu(25.03, 2.0)),
      0, "multi-eviction frame D cutoff");
  MeasurementGroup first =
      takeReady(frontend, "multi-eviction retained frame C");
  MeasurementGroup second =
      takeReady(frontend, "multi-eviction retained frame D");
  require(
      first.lidar->front().intensity == 30 &&
          second.lidar->front().intensity == 40,
      "multi-frame eviction removed or retained the wrong frame prefix");
}

// Verifies eviction trims only IMU values at the last removed-group anchor.
void verifyEvictionImuTrimmingAnchor() {
  SensorFrontendConfig config = makeConfig();
  config.max_lidar_frames_including_pending = 3;
  config.max_points_per_frame = 2;
  config.max_points_including_pending = 6;
  SensorFrontend frontend(config);

  requireAccepted(
      frontend.pushLidar(makeFrame(30.0, 2, 10)),
      0, "anchor frame");
  requireAccepted(
      frontend.pushImu(makeImu(30.0, 0.0)),
      0, "anchor cutoff");
  MeasurementGroup anchor = takeReady(frontend, "anchor group");
  requireNear(
      anchor.lidar_end_time_seconds, 30.0,
      "anchor group end changed");

  requireAccepted(
      frontend.pushImu(makeImu(30.0, 1.0)),
      0, "obsolete equal-anchor IMU");
  requireAccepted(
      frontend.pushImu(makeImu(30.005, 2.0)),
      0, "next-frame retained IMU one");
  requireAccepted(
      frontend.pushImu(makeImu(30.01, 3.0)),
      0, "next-frame retained IMU two");
  requireLidarRejected(
      frontend.pushLidar(makeFrame(30.015, 3, 15)),
      0, 1, "pre-eviction oversize rejection");
  require(
      SensorFrontendTestAccess::snapshot(frontend)
              .queued_imu_samples == 3,
      "LiDAR rejection trimmed IMU before a committed eviction");

  requireAccepted(
      frontend.pushLidar(makeFrame(30.02, 2, 20)),
      0, "next pending frame");
  MeasurementResult pending = frontend.tryGetMeasurement();
  require(
      pending.status == MeasurementStatus::kNotReady,
      "next frame did not remain pending");
  requireAccepted(
      frontend.pushLidar(makeFrame(30.03, 2, 30)),
      0, "oldest queued frame");
  requireAccepted(
      frontend.pushLidar(makeFrame(30.04, 2, 40)),
      0, "next retained queued frame");
  const PushResult anchor_eviction =
      frontend.pushLidar(makeFrame(30.05, 2, 50));
  requireEviction(
      anchor_eviction, 0, 1, "anchor-based eviction");
  require(
      anchor_eviction.counters.rejected_lidar_frames == 1,
      "anchor-based eviction cleared the rejection counter");

  SensorFrontendTestSnapshot snapshot =
      SensorFrontendTestAccess::snapshot(frontend);
  require(
      snapshot.queued_imu_samples == 2 &&
          snapshot.oldest_imu.has_value(),
      "eviction did not trim exactly the obsolete IMU prefix");
  requireNear(
      snapshot.oldest_imu->corrected_timestamp_seconds, 30.005,
      "eviction trimmed beyond the last removed-group anchor");

  requireAccepted(
      frontend.pushImu(makeImu(30.02, 4.0)),
      0, "next pending cutoff");
  MeasurementGroup next = takeReady(frontend, "next pending group");
  require(
      next.lidar->front().intensity == 20 &&
          next.imu_samples.size() == 3,
      "eviction lost IMU values required by the next pending frame");
  require(
      next.imu_samples[0].sample.linear_acceleration[0] == 2.0 &&
          next.imu_samples[1].sample.linear_acceleration[0] == 3.0 &&
          next.imu_samples[2].sample.linear_acceleration[0] == 4.0,
      "next pending frame received the wrong retained IMU prefix");

  requireAccepted(
      frontend.pushImu(makeImu(30.02, 7.0)),
      0, "late latest-anchor IMU");
  requireAccepted(
      frontend.pushImu(makeImu(30.04, 5.0)),
      0, "latest-anchor future IMU one");
  requireAccepted(
      frontend.pushImu(makeImu(30.05, 6.0)),
      0, "latest-anchor future IMU two");
  requireAccepted(
      frontend.pushLidar(makeFrame(30.06, 2, 60)),
      0, "latest-anchor queued frame");
  const PushResult latest_anchor_eviction =
      frontend.pushLidar(makeFrame(30.07, 2, 70));
  requireEviction(
      latest_anchor_eviction, 0, 2,
      "latest-anchor eviction");
  require(
      latest_anchor_eviction.counters.rejected_lidar_frames == 1,
      "latest-anchor eviction cleared the rejection counter");

  snapshot = SensorFrontendTestAccess::snapshot(frontend);
  require(
      snapshot.queued_imu_samples == 2 &&
          snapshot.oldest_imu.has_value(),
      "latest anchor did not replace the first trimming anchor");
  requireNear(
      snapshot.oldest_imu->corrected_timestamp_seconds, 30.04,
      "latest anchor trimmed a future IMU or retained an equal one");
  requireAccepted(
      frontend.pushImu(makeImu(30.06, 8.0)),
      0, "latest-anchor retained cutoff one");
  requireAccepted(
      frontend.pushImu(makeImu(30.07, 9.0)),
      0, "latest-anchor retained cutoff two");

  MeasurementGroup retained_one =
      takeReady(frontend, "latest-anchor retained frame one");
  MeasurementGroup retained_two =
      takeReady(frontend, "latest-anchor retained frame two");
  MeasurementGroup retained_three =
      takeReady(frontend, "latest-anchor retained frame three");
  require(
      retained_one.lidar->front().intensity == 50 &&
          retained_two.lidar->front().intensity == 60 &&
          retained_three.lidar->front().intensity == 70,
      "latest-anchor eviction retained or removed the wrong frame");
  require(
      retained_one.imu_samples.size() == 2 &&
          retained_two.imu_samples.size() == 1 &&
          retained_three.imu_samples.size() == 1,
      "latest-anchor eviction changed future IMU ownership");
}

}  // namespace

// Runs each independent task-3.3 capacity scenario.
void runSensorFrontendCapacityTests() {
  verifyDefaultInclusiveLimits();
  verifyPendingCapacityAndAtomicRejection();
  verifyCompleteOldestFrameEviction();
  verifyMultiplePointCapacityEvictions();
  verifyEvictionImuTrimmingAnchor();
}

}  // namespace test
}  // namespace core
}  // namespace fast_lio
