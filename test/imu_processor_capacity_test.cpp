#include "imu_processor_capacity_test.hpp"

#include "fast_lio/core/sensor_frontend.hpp"
#include "imu_processor_storage_test_access.hpp"
#include "imu_processor_test_support.hpp"

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <utility>
#include <vector>

namespace {

using fast_lio::core::GroupedImuSample;
using fast_lio::core::ImuFilter;
using fast_lio::core::ImuPoint;
using fast_lio::core::ImuPointCloud;
using fast_lio::core::ImuProcessor;
using fast_lio::core::ImuProcessorStorageSnapshot;
using fast_lio::core::ImuProcessorStorageTestAccess;
using fast_lio::core::ImuProcessStatus;
using fast_lio::core::MeasurementGroup;
using fast_lio::core::SensorFrontendConfig;
using fast_lio::test_support::initializeFilter;
using fast_lio::test_support::makeGroup;
using fast_lio::test_support::makeImu;
using fast_lio::test_support::require;
using fast_lio::test_support::requireOutputSentinel;
using fast_lio::test_support::requireProcessorSnapshotsEqual;
using fast_lio::test_support::requireResult;
using fast_lio::test_support::setOutputSentinel;
using fast_lio::test_support::snapshotProcessor;

constexpr int kInitializationGroups = 10;
constexpr int kLongRunGroups = 10000;
constexpr std::size_t kOrdinaryPointCount = 8;
constexpr double kWarmBeginTimeSeconds = 0.1;
constexpr double kWarmEndTimeSeconds = 0.12;
constexpr double kOrdinaryDurationSeconds = 0.002;

// Populates one finite cloud whose point offsets span the complete frame.
void populateCloud(
    ImuPointCloud& cloud,
    std::size_t point_count,
    double duration_milliseconds) {
  cloud.points.resize(point_count);
  for (std::size_t index = 0; index < point_count; ++index) {
    ImuPoint& point = cloud.points[index];
    point.x = 1.0F + static_cast<float>(index % 31) * 0.001F;
    point.y = -0.25F;
    point.z = 0.5F;
    point.intensity = static_cast<float>(index % 255);
    point.normal_x = 0.1F;
    point.normal_y = -0.2F;
    point.normal_z = 0.3F;
    point.curvature = static_cast<float>(
        duration_milliseconds *
        static_cast<double>(index + 1) /
        static_cast<double>(point_count));
  }
  cloud.header.seq = 44;
  cloud.header.stamp = 440044;
  cloud.header.frame_id = "imu_capacity";
  cloud.width = static_cast<std::uint32_t>(point_count);
  cloud.height = 1;
  cloud.is_dense = true;
  cloud.sensor_origin_ = Eigen::Vector4f(0.0F, 0.0F, 0.0F, 1.0F);
  cloud.sensor_orientation_ = Eigen::Quaternionf::Identity();
}

// Drives one processor through the ten stationary initialization groups.
void prepareForCapacityRun(
    ImuProcessor& processor,
    ImuFilter& filter,
    ImuPointCloud& output) {
  initializeFilter(filter);
  setOutputSentinel(output);
  for (int index = 1; index <= kInitializationGroups; ++index) {
    const double end_time = 0.01 * index;
    const MeasurementGroup group = makeGroup(
        end_time - 0.01,
        end_time,
        {makeImu(end_time, {0.0, 0.0, -9.81})});
    requireResult(
        processor.process(group, filter, output),
        ImuProcessStatus::kInitializing,
        std::nullopt,
        "capacity preparation",
        index == kInitializationGroups);
    requireOutputSentinel(
        output, "capacity preparation changed output");
  }
}

// Builds the maximum transferred group with every IMU interval integrated.
MeasurementGroup makeMaximumWarmupGroup(
    const SensorFrontendConfig& limits) {
  std::vector<GroupedImuSample> imu_samples;
  imu_samples.reserve(limits.max_imu_samples);
  const double duration =
      kWarmEndTimeSeconds - kWarmBeginTimeSeconds;
  for (std::size_t index = 0;
       index < limits.max_imu_samples;
       ++index) {
    double timestamp =
        kWarmBeginTimeSeconds +
        duration * static_cast<double>(index + 1) /
            static_cast<double>(limits.max_imu_samples);
    if (index + 1 == limits.max_imu_samples) {
      timestamp = kWarmEndTimeSeconds;
    }
    imu_samples.push_back(
        makeImu(timestamp, {0.0, 0.0, -9.81}));
  }

  MeasurementGroup group = makeGroup(
      kWarmBeginTimeSeconds,
      kWarmEndTimeSeconds,
      std::move(imu_samples));
  populateCloud(
      *group.lidar,
      limits.max_points_per_frame,
      duration * 1000.0);
  return group;
}

// Builds one small continuous group after the maximum warm-up frame.
MeasurementGroup makeOrdinaryGroup(int group_index) {
  const double begin_time =
      kWarmEndTimeSeconds +
      static_cast<double>(group_index) *
          kOrdinaryDurationSeconds;
  const double end_time =
      kWarmEndTimeSeconds +
      static_cast<double>(group_index + 1) *
          kOrdinaryDurationSeconds;
  MeasurementGroup group = makeGroup(
      begin_time,
      end_time,
      {makeImu(end_time, {0.0, 0.0, -9.81})});
  populateCloud(
      *group.lidar,
      kOrdinaryPointCount,
      kOrdinaryDurationSeconds * 1000.0);
  return group;
}

// Verifies the maximum-path snapshot and every subsequent ordinary group.
void verifyWarmupAndLongRun() {
  const SensorFrontendConfig limits{{false, 4, 0.01, 1}};
  require(
      limits.max_imu_samples == 1000 &&
          limits.max_points_per_frame == 80000,
      "capacity test no longer uses the confirmed frontend maxima");

  ImuProcessor processor;
  ImuFilter filter;
  ImuPointCloud output;
  prepareForCapacityRun(processor, filter, output);

  const MeasurementGroup warmup_group =
      makeMaximumWarmupGroup(limits);
  require(
      warmup_group.imu_samples.size() == limits.max_imu_samples &&
          warmup_group.lidar->points.size() ==
              limits.max_points_per_frame,
      "maximum warm-up input size");
  requireResult(
      processor.process(warmup_group, filter, output),
      ImuProcessStatus::kPropagatedToEnd,
      kWarmEndTimeSeconds,
      "maximum warm-up propagation");

  const ImuProcessorStorageSnapshot warm =
      ImuProcessorStorageTestAccess::snapshot(processor);
  require(
      warm.imu_pose_size == limits.max_imu_samples + 1 &&
          warm.imu_pose_capacity >= warm.imu_pose_size &&
          warm.output_point_size == limits.max_points_per_frame &&
          warm.output_point_capacity >= warm.output_point_size,
      "maximum warm-up storage coverage");

  const auto paused_state = snapshotProcessor(processor);
  MeasurementGroup paused_group = makeOrdinaryGroup(0);
  requireProcessorSnapshotsEqual(
      snapshotProcessor(processor),
      paused_state,
      "same-epoch pause changed processor state");

  std::size_t pose_size_high_water = warm.imu_pose_size;
  std::size_t output_size_high_water = warm.output_point_size;
  for (int index = 0; index < kLongRunGroups; ++index) {
    MeasurementGroup group =
        index == 0 ? std::move(paused_group) : makeOrdinaryGroup(index);
    const double expected_end =
        kWarmEndTimeSeconds +
        static_cast<double>(index + 1) *
            kOrdinaryDurationSeconds;
    requireResult(
        processor.process(group, filter, output),
        ImuProcessStatus::kPropagatedToEnd,
        expected_end,
        "ordinary long-run propagation");

    const ImuProcessorStorageSnapshot current =
        ImuProcessorStorageTestAccess::snapshot(processor);
    require(
        current.imu_pose_size == 2 &&
            current.output_point_size == kOrdinaryPointCount,
        "ordinary long-run logical size");
    require(
        current.imu_pose_capacity == warm.imu_pose_capacity &&
            current.output_point_capacity ==
                warm.output_point_capacity,
        "ordinary long-run capacity changed after warm-up");
    pose_size_high_water =
        std::max(pose_size_high_water, current.imu_pose_size);
    output_size_high_water =
        std::max(output_size_high_water, current.output_point_size);
  }

  require(
      pose_size_high_water == warm.imu_pose_size &&
          output_size_high_water == warm.output_point_size,
      "ordinary long-run logical high-water mark increased");
}

}  // namespace

// Verifies task-4.4 processor-owned retained-storage stability.
void verifyImuProcessorCapacityStability() {
  verifyWarmupAndLongRun();
}
