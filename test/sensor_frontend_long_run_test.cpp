#include "sensor_frontend_long_run_test.hpp"

#include "fast_lio/core/sensor_frontend.hpp"
#include "sensor_frontend_test_access.hpp"

#include <cstddef>
#include <cstdint>
#include <stdexcept>
#include <string>
#include <utility>

namespace fast_lio {
namespace core {
namespace test {
namespace {

constexpr std::size_t kMaximumLidarFrames = 20;
constexpr std::size_t kMaximumPointsPerFrame = 80000;
constexpr std::size_t kMaximumTotalPoints = 400000;
constexpr std::size_t kMaximumImuSamples = 1000;
constexpr std::size_t kLongRunFrameCount = 10000;
constexpr std::size_t kConfiguredScanLines = 4;

// Stops one long-run storage check with a precise diagnostic.
void require(bool condition, const std::string& message) {
  if (!condition) {
    throw std::runtime_error(message);
  }
}

// Returns the default D2 capacities with the most expensive feature path.
SensorFrontendConfig makeConfig() {
  return SensorFrontendConfig{{
      true, static_cast<int>(kConfiguredScanLines), 0.0, 1}};
}

// Returns one maximum legal feature frame on the requested scan line.
Mid360Frame makeMaximumFeatureFrame(
    double timestamp_seconds, std::uint8_t scan_line) {
  Mid360Frame frame{timestamp_seconds, {}};
  frame.points.reserve(kMaximumPointsPerFrame);
  for (std::size_t index = 0; index < kMaximumPointsPerFrame; ++index) {
    frame.points.push_back(Mid360Point{
        5.0F + 0.001F * static_cast<float>(index),
        0.01F * static_cast<float>(index % 17),
        0.001F * static_cast<float>(index % 7),
        static_cast<std::uint8_t>(index % 255),
        0,
        scan_line,
        0});
  }
  return frame;
}

// Returns one small legal feature frame on the requested scan line.
Mid360Frame makeOrdinaryFrame(
    double timestamp_seconds, std::uint8_t scan_line = 0) {
  Mid360Frame frame{timestamp_seconds, {}};
  frame.points.reserve(8);
  for (std::size_t index = 0; index < 8; ++index) {
    frame.points.push_back(Mid360Point{
        5.0F + 0.1F * static_cast<float>(index),
        0.01F * static_cast<float>(index),
        0.001F * static_cast<float>(index),
        static_cast<std::uint8_t>(index),
        0,
        scan_line,
        0});
  }
  return frame;
}

// Returns an empty but legal frame used only to reach the frame-count limit.
Mid360Frame makeEmptyFrame(double timestamp_seconds) {
  return Mid360Frame{timestamp_seconds, {}};
}

// Returns one finite IMU value whose identity survives value storage.
ImuSample makeImu(double raw_timestamp_seconds, double identity) {
  return ImuSample{
      raw_timestamp_seconds,
      {identity, identity + 0.25, identity + 0.5},
      {-identity, -identity - 0.25, -identity - 0.5}};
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

// Requires all reusable vector/PCL capacities to match the warm snapshot.
void requireSameReusableCapacities(
    const Mid360PreprocessorStorageSnapshot& actual,
    const Mid360PreprocessorStorageSnapshot& warm) {
  require(
      actual.full_capacity == warm.full_capacity,
      "full-point capacity changed after warm-up");
  require(
      actual.scan_outer_capacity == warm.scan_outer_capacity,
      "scan outer capacity changed after warm-up");
  require(
      actual.type_outer_capacity == warm.type_outer_capacity,
      "type outer capacity changed after warm-up");
  require(
      actual.scan_capacities == warm.scan_capacities,
      "per-scan PCL capacity changed after warm-up");
  require(
      actual.type_capacities == warm.type_capacities,
      "per-scan type capacity changed after warm-up");
}

// Requires a maximum feature frame to have saturated every configured line.
void requireEveryScanLineFullyWarmed(
    const Mid360PreprocessorStorageSnapshot& snapshot) {
  require(
      snapshot.scan_capacities.size() == kConfiguredScanLines &&
          snapshot.type_capacities.size() == kConfiguredScanLines,
      "warm-up did not observe every configured scan line");
  for (std::size_t line = 0; line < kConfiguredScanLines; ++line) {
    require(
        snapshot.scan_capacities[line] >=
                kMaximumPointsPerFrame - 1 &&
            snapshot.type_capacities[line] >=
                kMaximumPointsPerFrame - 1,
        "maximum feature frame did not saturate one scan line");
  }
}

// Requires all frontend and preprocessing logical sizes to stay within D2.
void requireLogicalSizesBounded(
    const SensorFrontendStorageSnapshot& snapshot) {
  require(
      snapshot.lidar_frames_including_pending <= kMaximumLidarFrames,
      "LiDAR frame logical size exceeded D2");
  require(
      snapshot.lidar_source_points_including_pending <= kMaximumTotalPoints,
      "LiDAR source-point logical size exceeded D2");
  require(
      snapshot.imu_samples <= kMaximumImuSamples,
      "IMU logical size exceeded D2");
  require(
      snapshot.pending_lidar_frames <= 1,
      "pending LiDAR logical size exceeded one frame");
  require(
      snapshot.pending_source_points <= kMaximumPointsPerFrame &&
          snapshot.pending_output_points <= kMaximumPointsPerFrame,
      "pending point logical size exceeded one legal frame");

  require(
      snapshot.lidar_frames_high_water_mark <= kMaximumLidarFrames &&
          snapshot.lidar_source_points_high_water_mark <=
              kMaximumTotalPoints &&
          snapshot.imu_samples_high_water_mark <= kMaximumImuSamples,
      "frontend high-water mark exceeded D2");
  require(
      snapshot.pending_lidar_frames_high_water_mark <= 1 &&
          snapshot.pending_source_points_high_water_mark <=
              kMaximumPointsPerFrame &&
          snapshot.pending_output_points_high_water_mark <=
              kMaximumPointsPerFrame,
      "pending high-water mark exceeded D2");

  const Mid360PreprocessorStorageSnapshot& preprocessing =
      snapshot.preprocessing;
  require(
      preprocessing.full_size <= kMaximumPointsPerFrame,
      "preprocessor full-point logical size exceeded D2");
  require(
      preprocessing.scan_outer_size == kConfiguredScanLines &&
          preprocessing.type_outer_size == kConfiguredScanLines,
      "preprocessor scan-line storage changed shape");
  std::size_t scan_points = 0;
  for (const std::size_t size : preprocessing.scan_sizes) {
    scan_points += size;
  }
  std::size_t type_points = 0;
  for (const std::size_t size : preprocessing.type_sizes) {
    type_points += size;
  }
  require(
      scan_points <= kMaximumPointsPerFrame &&
          type_points <= kMaximumPointsPerFrame,
      "preprocessor per-line logical size exceeded D2");
}

// Requires every logical high-water mark to remain at its warm value.
void requireSameHighWaterMarks(
    const SensorFrontendStorageSnapshot& actual,
    const SensorFrontendStorageSnapshot& warm) {
  require(
      actual.lidar_frames_high_water_mark ==
              warm.lidar_frames_high_water_mark &&
          actual.lidar_source_points_high_water_mark ==
              warm.lidar_source_points_high_water_mark &&
          actual.imu_samples_high_water_mark ==
              warm.imu_samples_high_water_mark &&
          actual.pending_lidar_frames_high_water_mark ==
              warm.pending_lidar_frames_high_water_mark &&
          actual.pending_source_points_high_water_mark ==
              warm.pending_source_points_high_water_mark &&
          actual.pending_output_points_high_water_mark ==
              warm.pending_output_points_high_water_mark,
      "a logical high-water mark increased after warm-up");
}

// Verifies the maximum warm-up and the following 10000 ordinary frames.
void verifyWarmCapacityStabilityAndImuValues() {
  SensorFrontend frontend(makeConfig());

  for (std::size_t line = 0; line < kConfiguredScanLines; ++line) {
    const double timestamp_seconds =
        -0.04 + 0.01 * static_cast<double>(line);
    requireAccepted(
        frontend.pushLidar(makeMaximumFeatureFrame(
            timestamp_seconds, static_cast<std::uint8_t>(line))),
        0, "per-line feature-path warm-up");
    require(
        frontend.tryGetMeasurement().status ==
            MeasurementStatus::kNotReady,
        "per-line feature frame was not promoted to pending");
    requireLogicalSizesBounded(
        SensorFrontendTestAccess::storageSnapshot(frontend));
    requireAccepted(
        frontend.pushImu(makeImu(
            timestamp_seconds, -100.0 - static_cast<double>(line))),
        0, "per-line feature-path IMU");
    takeReady(frontend, "per-line feature-path group");
  }

  for (std::size_t index = 0; index < 5; ++index) {
    requireAccepted(
        frontend.pushLidar(makeMaximumFeatureFrame(
            0.0, static_cast<std::uint8_t>(
                     index % kConfiguredScanLines))),
        0, "maximum total-point warm-up");
  }
  require(
      frontend.tryGetMeasurement().status == MeasurementStatus::kNotReady,
      "maximum feature frame was not promoted to pending");
  requireLogicalSizesBounded(
      SensorFrontendTestAccess::storageSnapshot(frontend));

  for (std::size_t index = 0; index < kMaximumImuSamples; ++index) {
    requireAccepted(
        frontend.pushImu(makeImu(0.0, static_cast<double>(index))),
        0, "maximum IMU-group warm-up");
  }
  requireLogicalSizesBounded(
      SensorFrontendTestAccess::storageSnapshot(frontend));
  const MeasurementGroup maximum_group =
      takeReady(frontend, "maximum IMU group");
  require(
      maximum_group.imu_samples.size() == kMaximumImuSamples,
      "maximum IMU group did not retain 1000 values");
  for (std::size_t index = 0; index < kMaximumImuSamples; ++index) {
    const GroupedImuSample& grouped = maximum_group.imu_samples[index];
    const double identity = static_cast<double>(index);
    require(
        grouped.sample.raw_timestamp_seconds == 0.0 &&
            grouped.corrected_timestamp_seconds == 0.0 &&
            grouped.sample.specific_force_g[0] == identity &&
            grouped.sample.specific_force_g[2] == identity + 0.5 &&
            grouped.sample.angular_velocity_rad_per_second[0] == -identity &&
            grouped.sample.angular_velocity_rad_per_second[2] == -identity - 0.5,
        "maximum IMU group did not preserve value payloads");
  }

  for (std::size_t index = 0; index < 16; ++index) {
    requireAccepted(
        frontend.pushLidar(makeEmptyFrame(0.0)),
        0, "maximum LiDAR-frame warm-up");
  }
  requireLogicalSizesBounded(
      SensorFrontendTestAccess::storageSnapshot(frontend));

  const PushResult rollback =
      frontend.pushLidar(makeOrdinaryFrame(-0.001));
  require(
      rollback.status == PushStatus::kAccepted &&
          rollback.epoch_id == 1 &&
          rollback.reset_reason == ResetReason::kLidarRawTimeRollback,
      "warm-up rollback did not clear the maximum retained queue");
  require(
      frontend.tryGetMeasurement().status == MeasurementStatus::kNotReady,
      "warm-up cleanup frame was not pending");
  requireAccepted(
      frontend.pushImu(makeImu(-0.001, -1.0)),
      1, "warm-up cleanup IMU");
  takeReady(frontend, "warm-up cleanup group");

  const SensorFrontendStorageSnapshot warm =
      SensorFrontendTestAccess::storageSnapshot(frontend);
  requireLogicalSizesBounded(warm);
  requireEveryScanLineFullyWarmed(warm.preprocessing);
  require(
      warm.lidar_frames_including_pending == 0 &&
          warm.lidar_source_points_including_pending == 0 &&
          warm.imu_samples == 0 &&
          warm.pending_lidar_frames == 0,
      "warm-up cleanup retained frontend input");
  require(
      warm.lidar_frames_high_water_mark == kMaximumLidarFrames &&
          warm.lidar_source_points_high_water_mark ==
              kMaximumTotalPoints &&
          warm.imu_samples_high_water_mark == kMaximumImuSamples &&
          warm.pending_lidar_frames_high_water_mark == 1 &&
          warm.pending_source_points_high_water_mark ==
              kMaximumPointsPerFrame,
      "warm-up did not reach every confirmed maximum");
  const std::uint64_t warm_preprocessing_calls =
      SensorFrontendTestAccess::snapshot(frontend).preprocessing_calls;

  for (std::size_t index = 0; index < kLongRunFrameCount; ++index) {
    const double timestamp_seconds =
        static_cast<double>(index) * 0.01;
    requireAccepted(
        frontend.pushLidar(makeOrdinaryFrame(
            timestamp_seconds,
            static_cast<std::uint8_t>(
                index % kConfiguredScanLines))),
        1, "ordinary long-run LiDAR");
    require(
        frontend.tryGetMeasurement().status ==
            MeasurementStatus::kNotReady,
        "ordinary long-run frame was not pending");
    const double identity = 10000.0 + static_cast<double>(index);
    requireAccepted(
        frontend.pushImu(makeImu(timestamp_seconds, identity)),
        1, "ordinary long-run IMU");
    const MeasurementGroup group =
        takeReady(frontend, "ordinary long-run group");
    require(
        group.imu_samples.size() == 1 &&
            group.imu_samples.front().sample.specific_force_g[0] ==
                identity &&
            group.imu_samples.front().sample.angular_velocity_rad_per_second[2] ==
                -identity - 0.5,
        "ordinary long-run group changed its IMU value");

    const SensorFrontendStorageSnapshot snapshot =
        SensorFrontendTestAccess::storageSnapshot(frontend);
    requireLogicalSizesBounded(snapshot);
    require(
        snapshot.lidar_frames_including_pending == 0 &&
            snapshot.lidar_source_points_including_pending == 0 &&
            snapshot.imu_samples == 0 &&
            snapshot.pending_lidar_frames == 0 &&
            snapshot.pending_source_points == 0 &&
            snapshot.pending_output_points == 0,
        "ordinary long-run group left retained frontend input");
    require(
        SensorFrontendTestAccess::snapshot(frontend)
                .preprocessing_calls ==
            warm_preprocessing_calls + index + 1,
        "ordinary long-run frame was not preprocessed exactly once");
    requireSameReusableCapacities(
        snapshot.preprocessing, warm.preprocessing);
    requireSameHighWaterMarks(snapshot, warm);
  }
}

}  // namespace

// Runs the complete task-3.4 frontend long-run storage contract.
void runSensorFrontendLongRunTests() {
  verifyWarmCapacityStabilityAndImuValues();
}

}  // namespace test
}  // namespace core
}  // namespace fast_lio
