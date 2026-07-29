#include "imu_processor_test_support.hpp"

#include <cmath>

namespace fast_lio {
namespace test_support {
namespace {

// Compares finite values exactly and treats matching NaNs as unchanged.
bool scalarValuesEqual(double actual, double expected) {
  return actual == expected ||
      (std::isnan(actual) && std::isnan(expected));
}

// Compares every scalar in two same-size fixed records.
template <std::size_t Size>
bool arrayValuesEqual(
    const std::array<double, Size>& actual,
    const std::array<double, Size>& expected) {
  for (std::size_t index = 0; index < actual.size(); ++index) {
    if (!scalarValuesEqual(actual[index], expected[index])) {
      return false;
    }
  }
  return true;
}

// Compares equally shaped Eigen values, including matching NaNs.
template <typename ActualDerived, typename ExpectedDerived>
bool eigenValuesEqual(
    const Eigen::MatrixBase<ActualDerived>& actual,
    const Eigen::MatrixBase<ExpectedDerived>& expected) {
  if (actual.rows() != expected.rows() ||
      actual.cols() != expected.cols()) {
    return false;
  }
  for (int index = 0; index < actual.size(); ++index) {
    if (!scalarValuesEqual(
            actual.derived().coeff(index),
            expected.derived().coeff(index))) {
      return false;
    }
  }
  return true;
}

// Compares one optional retained IMU including raw and corrected values.
bool retainedImuValuesEqual(
    const std::optional<core::GroupedImuSample>& actual,
    const std::optional<core::GroupedImuSample>& expected) {
  if (actual.has_value() != expected.has_value()) {
    return false;
  }
  if (!actual.has_value()) {
    return true;
  }
  return scalarValuesEqual(
          actual->sample.raw_timestamp_seconds,
          expected->sample.raw_timestamp_seconds) &&
      arrayValuesEqual(
          actual->sample.linear_acceleration,
          expected->sample.linear_acceleration) &&
      arrayValuesEqual(
          actual->sample.angular_velocity,
          expected->sample.angular_velocity) &&
      scalarValuesEqual(
          actual->corrected_timestamp_seconds,
          expected->corrected_timestamp_seconds);
}

// Compares one optional scalar while preserving explicit validity.
bool optionalScalarValuesEqual(
    const std::optional<double>& actual,
    const std::optional<double>& expected) {
  return actual.has_value() == expected.has_value() &&
      (!actual.has_value() ||
       scalarValuesEqual(*actual, *expected));
}

// Compares every scalar in two retained propagation poses.
bool poseValuesEqual(
    const core::ImuPose& actual,
    const core::ImuPose& expected) {
  return scalarValuesEqual(
          actual.offset_time_seconds,
          expected.offset_time_seconds) &&
      arrayValuesEqual(actual.acceleration, expected.acceleration) &&
      arrayValuesEqual(
          actual.angular_velocity, expected.angular_velocity) &&
      arrayValuesEqual(actual.velocity, expected.velocity) &&
      arrayValuesEqual(actual.position, expected.position) &&
      arrayValuesEqual(
          actual.rotation_row_major,
          expected.rotation_row_major);
}

// Compares every semantic PCL point field without homogeneous padding.
bool pointValuesEqual(
    const core::ImuPoint& actual,
    const core::ImuPoint& expected) {
  for (int index = 0; index < 3; ++index) {
    if (!scalarValuesEqual(actual.data[index], expected.data[index]) ||
        !scalarValuesEqual(
            actual.data_n[index], expected.data_n[index])) {
      return false;
    }
  }
  return scalarValuesEqual(actual.intensity, expected.intensity) &&
      scalarValuesEqual(actual.curvature, expected.curvature);
}

// Compares complete point values and all PCL cloud metadata.
bool cloudValuesEqual(
    const core::ImuPointCloud& actual,
    const core::ImuPointCloud& expected) {
  if (actual.header.seq != expected.header.seq ||
      actual.header.stamp != expected.header.stamp ||
      actual.header.frame_id != expected.header.frame_id ||
      actual.width != expected.width ||
      actual.height != expected.height ||
      actual.is_dense != expected.is_dense ||
      actual.points.size() != expected.points.size() ||
      !eigenValuesEqual(
          actual.sensor_origin_, expected.sensor_origin_) ||
      !eigenValuesEqual(
          actual.sensor_orientation_.coeffs(),
          expected.sensor_orientation_.coeffs())) {
    return false;
  }
  for (std::size_t index = 0; index < actual.points.size(); ++index) {
    if (!pointValuesEqual(actual.points[index], expected.points[index])) {
      return false;
    }
  }
  return true;
}

}  // namespace

// Compares every field in two read-only initialization snapshots.
void requireInitializationSnapshotsEqual(
    const core::ImuProcessorInitializationSnapshot& actual,
    const core::ImuProcessorInitializationSnapshot& expected,
    const std::string& message) {
  require(
      eigenValuesEqual(
          actual.mean_acceleration, expected.mean_acceleration) &&
          eigenValuesEqual(
              actual.mean_angular_velocity,
              expected.mean_angular_velocity) &&
          eigenValuesEqual(
              actual.accelerometer_covariance,
              expected.accelerometer_covariance) &&
          eigenValuesEqual(
              actual.gyroscope_covariance,
              expected.gyroscope_covariance) &&
          eigenValuesEqual(
              actual.configured_accelerometer_covariance,
              expected.configured_accelerometer_covariance) &&
          eigenValuesEqual(
              actual.configured_gyroscope_covariance,
              expected.configured_gyroscope_covariance) &&
          eigenValuesEqual(
              actual.gyroscope_bias_covariance,
              expected.gyroscope_bias_covariance) &&
          eigenValuesEqual(
              actual.accelerometer_bias_covariance,
              expected.accelerometer_bias_covariance) &&
          eigenValuesEqual(
              actual.last_angular_velocity,
              expected.last_angular_velocity) &&
          eigenValuesEqual(
              actual.last_scaled_acceleration,
              expected.last_scaled_acceleration),
      message + " vectors");
  require(
      actual.sample_count == expected.sample_count &&
          actual.needs_initialization == expected.needs_initialization &&
          scalarValuesEqual(
              actual.first_lidar_time_seconds,
              expected.first_lidar_time_seconds) &&
          retainedImuValuesEqual(actual.last_imu, expected.last_imu) &&
          optionalScalarValuesEqual(
              actual.last_lidar_end_time_seconds,
              expected.last_lidar_end_time_seconds),
      message + " bookkeeping");
}

// Compares both planned reusable-buffer sizes and retained capacities.
void requireStorageSnapshotsEqual(
    const core::ImuProcessorStorageSnapshot& actual,
    const core::ImuProcessorStorageSnapshot& expected,
    const std::string& message) {
  require(
      actual.imu_pose_size == expected.imu_pose_size &&
          actual.imu_pose_capacity == expected.imu_pose_capacity &&
          actual.output_point_size == expected.output_point_size &&
          actual.output_point_capacity ==
              expected.output_point_capacity,
      message);
}

// Compares owned configuration, pose-cache, point fields, and PCL metadata.
void requireOwnedStateSnapshotsEqual(
    const core::ImuProcessorOwnedStateSnapshot& actual,
    const core::ImuProcessorOwnedStateSnapshot& expected,
    const std::string& message) {
  require(
      eigenValuesEqual(actual.process_noise, expected.process_noise) &&
          eigenValuesEqual(
              actual.lidar_rotation_wrt_imu,
              expected.lidar_rotation_wrt_imu) &&
          eigenValuesEqual(
              actual.lidar_translation_wrt_imu,
              expected.lidar_translation_wrt_imu),
      message + " configuration");
  require(
      actual.imu_poses.size() == expected.imu_poses.size(),
      message + " pose size");
  for (std::size_t index = 0; index < actual.imu_poses.size(); ++index) {
    require(
        poseValuesEqual(
            actual.imu_poses[index], expected.imu_poses[index]),
        message + " pose values");
  }
  require(
      cloudValuesEqual(actual.output_scratch, expected.output_scratch),
      message + " output scratch");
}

// Captures every processor field and retained reusable-buffer capacity.
CompleteImuProcessorSnapshot snapshotProcessor(
    const core::ImuProcessor& processor) {
  return {
      core::ImuProcessorInitializationTestAccess::snapshot(processor),
      core::ImuProcessorStorageTestAccess::snapshot(processor),
      core::ImuProcessorStorageTestAccess::ownedStateSnapshot(processor)};
}

// Compares every processor field and retained reusable-buffer capacity.
void requireProcessorSnapshotsEqual(
    const CompleteImuProcessorSnapshot& actual,
    const CompleteImuProcessorSnapshot& expected,
    const std::string& message) {
  requireInitializationSnapshotsEqual(
      actual.initialization,
      expected.initialization,
      message + " initialization");
  requireStorageSnapshotsEqual(
      actual.storage, expected.storage, message + " storage");
  requireOwnedStateSnapshotsEqual(
      actual.owned, expected.owned, message + " owned state");
}

}  // namespace test_support
}  // namespace fast_lio
